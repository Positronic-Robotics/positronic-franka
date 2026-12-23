// Checks how Robot in robot.hpp handles a control call stuck in libfranka, on the fake libfranka in
// tests/fake_franka. Needs Eigen and the vendored Ruckig, built as for test_trajectory_generator, and runs from the
// repository root, which holds tests/data:
//   g++ -std=c++20 -O2 -pthread -I tests/fake_franka -I src -I external/ruckig/include $(pkg-config --cflags eigen3)
//       tests/test_robot_control_link.cpp <ruckig objects> -o test_robot_control_link
//   ./test_robot_control_link

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <map>
#include <new>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/QR>

#include "control_thread_heap.hpp"
#include "fr3_with_gripper.hpp"
#include "pads_below_the_gripper.hpp"
#include "robot.hpp"

namespace {

using positronic_franka::GoalStatus;
using positronic_franka::InternalImpedance;
using positronic_franka::Robot;
using positronic_franka::Side;
using positronic_franka::SideKind;
using positronic_franka::SoftwareImpedance;
using positronic_franka::Vector7d;
using positronic_franka::WorkspaceBounds;
using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

// A control link timeout that no wait of a busy machine reaches, for a test that loses no link.
constexpr double TIMEOUT_S = 10.0;
// The control link timeout of a test that stalls the loop.
constexpr double STALL_TIMEOUT_S = 0.1;
constexpr milliseconds STALL_TIMEOUT{100};
constexpr milliseconds OUTER_LIMIT{3000};

franka::fake::Link& link() { return franka::fake::link(); }

Robot make_robot(double timeout_s = TIMEOUT_S) {
  link().reset();
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, InternalImpedance{}, timeout_s);
}

bool wait_until(const std::function<bool()>& done, milliseconds limit = OUTER_LIMIT) {
  const auto give_up = Clock::now() + limit;
  while (Clock::now() < give_up) {
    if (done()) return true;
    std::this_thread::sleep_for(milliseconds(5));
  }
  return done();
}

Vector7d current_q(Robot& robot) { return robot.state().q; }

Vector7d offset_on_joint_1(const Vector7d& q, double rad) {
  Vector7d target = q;
  target(0) += rad;
  return target;
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// The state can lag the goal by one tick, so wait for the arm to get there.
bool arm_comes_to(Robot& robot, const Vector7d& q) {
  return wait_until([&] { return (robot.state().q - q).cwiseAbs().maxCoeff() < 1e-9; });
}

void the_default_control_link_timeout_is_10_s() {
  check(positronic_franka::DEFAULT_CONTROL_LINK_TIMEOUT_S == 10.0, "the default timeout is 10 s");
}

void a_bad_control_link_timeout_is_refused() {
  for (const double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
    bool refused = false;
    try {
      Robot robot = make_robot(bad);
    } catch (const std::invalid_argument&) {
      refused = true;
    }
    check(refused, "a timeout of " + std::to_string(bad) + " is refused");
  }
}

void a_ticking_loop_reports_no_error_and_stops() {
  Robot robot = make_robot(1.0);
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 0.3));
  for (int i = 0; i < 10; ++i) {
    check(robot.state().error == 0, "a loop that ticks reports no error");
    std::this_thread::sleep_for(milliseconds(150));
  }
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the move is reached");
  robot.stop();
  check(link().control_returns() == 1, "the stop ended the control call");
}

void a_stalled_loop_reports_the_lost_link_and_aborts_the_move() {
  Robot robot = make_robot(STALL_TIMEOUT_S);
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.5));
  std::this_thread::sleep_for(milliseconds(50));
  link().pause();
  std::this_thread::sleep_for(3 * STALL_TIMEOUT);
  const auto st = robot.state();
  check(st.error == 1, "a stalled loop reports an error");
  check(contains(st.error_message, "no robot state for 0.1 s"), "the error names the lost link: " + st.error_message);
  const auto goal = robot.goal();
  check(goal.status == GoalStatus::ABORTED, "the move in flight is aborted");
  check(contains(goal.reason, "no robot state"), "the abort names the lost link: " + goal.reason);
  link().resume();
}

void a_stop_of_a_stalled_loop_raises_without_joining() {
  Robot robot = make_robot(STALL_TIMEOUT_S);
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.5));
  std::this_thread::sleep_for(milliseconds(50));
  link().pause();
  auto stopped = std::async(std::launch::async, [&] { robot.stop(); });
  const bool ended = stopped.wait_for(OUTER_LIMIT) == std::future_status::ready;
  // Free a stop that does not give up, so the suite ends and reports.
  link().resume();
  check(ended, "the stop returns while the loop stays stalled");
  bool raised = false;
  try {
    stopped.get();
  } catch (const std::runtime_error& e) {
    raised = contains(e.what(), "no robot state");
  }
  check(raised, "the stop raises and names the lost link");
}

// A stall seen through `read` ends the move; a loop that then resumes must brake, not drive on.
void check_a_resumed_loop_brakes(const std::function<void(Robot&)>& read) {
  Robot robot = make_robot(STALL_TIMEOUT_S);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(offset_on_joint_1(start, 1.5));
  std::this_thread::sleep_for(milliseconds(100));
  link().pause();
  std::this_thread::sleep_for(3 * STALL_TIMEOUT);
  read(robot);
  const double at_stall = link().state().q[0];
  link().resume();
  check(wait_until([&] { return link().control_returns() == 1; }), "the resumed loop ends its control call");
  const double travelled = link().state().q[0] - at_stall;
  check(travelled < 0.5, "the resumed loop braked, it moved " + std::to_string(travelled) + " rad more");
  check(robot.goal().status == GoalStatus::ABORTED, "the move stays aborted");
}

void a_loop_that_resumes_after_goal_reported_the_stall_brakes() {
  check_a_resumed_loop_brakes([](Robot& robot) {
    check(robot.goal().status == GoalStatus::ABORTED, "goal() reports the stall");
  });
}

void a_loop_that_resumes_after_state_reported_the_stall_brakes() {
  check_a_resumed_loop_brakes([](Robot& robot) { check(robot.state().error == 1, "state() reports the stall"); });
}

void a_longer_timeout_does_not_flag_a_shorter_stall() {
  Robot robot = make_robot(1.0);
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.5));
  std::this_thread::sleep_for(milliseconds(50));
  link().pause();
  std::this_thread::sleep_for(milliseconds(600));
  const auto st = robot.state();
  const GoalStatus status = robot.goal().status;
  link().resume();
  check(!contains(st.error_message, "link to the robot is lost"), "a 0.6 s stall is inside a 1 s timeout");
  check(status == GoalStatus::IN_FLIGHT, "the move is still in flight");
  robot.stop();
}

// The pause stands for libfranka waiting for the reason of a motion that the robot ended, as at a reflex.
void a_loop_with_no_state_after_a_tick_reports_an_error_and_keeps_the_move() {
  Robot robot = make_robot();
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.5));
  std::this_thread::sleep_for(milliseconds(50));
  link().pause();
  std::this_thread::sleep_for(2 * positronic_franka::STALE_STATE_AFTER);
  const auto st = robot.state();
  const GoalStatus status = robot.goal().status;
  link().resume();
  check(st.error == 1, "a state 200 ms old reports an error");
  check(contains(st.error_message, "no robot state for 0.1 s after a control tick"),
        "the error names the missing state: " + st.error_message);
  check(status == GoalStatus::IN_FLIGHT, "the move stays in flight until libfranka ends the loop");
  check(wait_until([&] { return robot.state().error == 0; }), "the error goes when the loop ticks again");
  robot.stop();
}

void a_loop_that_waits_for_its_first_tick_reports_no_error() {
  Robot robot = make_robot();
  link().pause();
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 0.3));
  std::this_thread::sleep_for(3 * positronic_franka::STALE_STATE_AFTER);
  const auto st = robot.state();
  link().resume();
  check(st.error == 0, "a loop that waits for its first state reports no error: " + st.error_message);
  robot.stop();
}

// Ruckig refuses a new plan from the end of this move to its own target.
void a_repeated_target_after_arrival_is_reached_again() {
  Robot robot = make_robot();
  const Vector7d target = (current_q(robot).array() + 0.693).matrix();
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the first move is reached");
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the repeated move ends");
  const auto goal = robot.goal();
  check(goal.status == GoalStatus::REACHED, "the repeated move is reached, not aborted: " + goal.reason);
  robot.stop();
}

// The robot stops a joint position motion that starts while the arm moves. A torque loop can end with the arm still
// moving. Its stop holds the arm until it is at rest, and the position loop then takes the target.
void after_the_torque_loop_the_position_loop_starts_only_with_the_arm_at_rest() {
  link().reset();
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, SoftwareImpedance{}, TIMEOUT_S);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the torque loop holds the arm");
  link().guide({0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0});
  std::thread comes_to_rest([] {
    std::this_thread::sleep_for(milliseconds(300));
    link().guide({});
  });
  robot.set_control_mode(InternalImpedance{});
  robot.set_target_joints(offset_on_joint_1(start, 0.05));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the position move ends");
  comes_to_rest.join();
  const auto goal = robot.goal();
  check(link().motion_start_reflexes() == 0, "the position loop started while the arm moved: " + goal.reason);
  check(goal.status == GoalStatus::REACHED, "the position move ends short: " + goal.reason);
  robot.stop();
}

// An arm at rest still reads a small speed. Below the rest tolerance, the stop of the torque loop ends at once and the
// position loop starts.
void an_arm_slower_than_the_rest_tolerance_gets_the_position_loop_at_once() {
  link().reset();
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, SoftwareImpedance{}, TIMEOUT_S);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the torque loop holds the arm");
  link().guide({0.0, 0.002, 0.0, 0.0, 0.0, 0.0, 0.0});
  const auto asked = Clock::now();
  robot.set_control_mode(InternalImpedance{});
  check(Clock::now() - asked < milliseconds(500), "the stop waits for an arm that is at rest");
  robot.set_target_joints(offset_on_joint_1(start, 0.05));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the position move ends");
  const auto goal = robot.goal();
  check(goal.status == GoalStatus::REACHED, "the position move ends short: " + goal.reason);
  robot.stop();
}

// The stop of the torque loop can read every joint below the rest tolerance on one tick while the arm still moves, for
// example at the turn of a swing. The arm then moves at 0.006 rad/s for 200 ms and comes to rest. The position move
// that follows takes its target, and the robot takes no reflex.
void a_position_move_is_taken_after_a_torque_stop_that_reads_the_arm_slow_for_one_tick() {
  link().reset();
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, SoftwareImpedance{}, 10.0);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the torque loop holds the arm");
  link().guide({0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0});
  link().tick_by_hand();
  std::thread switches([&] { robot.set_control_mode(InternalImpedance{}); });
  std::this_thread::sleep_for(milliseconds(100));
  link().tick(20);
  link().guide({0.0, 0.002, 0.0, 0.0, 0.0, 0.0, 0.0});
  link().tick(1);
  link().guide({0.0, 0.006, 0.0, 0.0, 0.0, 0.0, 0.0});
  link().tick_freely();
  std::thread comes_to_rest([] {
    std::this_thread::sleep_for(milliseconds(200));
    link().guide({});
  });
  switches.join();
  robot.set_target_joints(offset_on_joint_1(start, 0.05));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the position move ends");
  comes_to_rest.join();
  const auto goal = robot.goal();
  check(link().motion_start_reflexes() == 0, "the position loop started while the arm moved: " + goal.reason);
  check(goal.status == GoalStatus::REACHED, "the position move ends short: " + goal.reason);
  robot.stop();
}

// The torque loop ends with the arm at rest. The arm then moves at 0.006 rad/s for 200 ms, for example as the robot
// takes over the hold, and comes to rest. The position move that follows takes its target.
void a_position_move_is_taken_when_the_arm_moves_after_the_torque_loop_ended() {
  link().reset();
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, SoftwareImpedance{}, 10.0);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the torque loop holds the arm");
  robot.set_control_mode(InternalImpedance{});
  link().guide({0.0, 0.006, 0.0, 0.0, 0.0, 0.0, 0.0});
  std::thread comes_to_rest([] {
    std::this_thread::sleep_for(milliseconds(200));
    link().guide({});
  });
  robot.set_target_joints(offset_on_joint_1(start, 0.05));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the position move ends");
  comes_to_rest.join();
  const auto goal = robot.goal();
  check(link().motion_start_reflexes() == 0, "the position loop started while the arm moved: " + goal.reason);
  check(goal.status == GoalStatus::REACHED, "the position move ends short: " + goal.reason);
  robot.stop();
}

// A position move while the arm still moves, here by hand, starts no position loop: after the wait for rest the move
// aborts, says why and gives the speeds that it read, and the robot takes no reflex.
void a_position_move_while_the_arm_moves_aborts_with_no_reflex() {
  Robot robot = make_robot();
  link().guide({0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0});
  std::thread slows([] {
    std::this_thread::sleep_for(milliseconds(200));
    link().guide({0.0, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0});
  });
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 0.05));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the position move ends");
  slows.join();
  const auto goal = robot.goal();
  check(link().motion_start_reflexes() == 0, "the position loop started while the arm moved: " + goal.reason);
  check(goal.status == GoalStatus::ABORTED && contains(goal.reason, "at rest"),
        "the move does not say that the arm must be at rest: " + goal.reason);
  check(contains(goal.reason, "0.03") && contains(goal.reason, "0.02"),
        "the move does not give the speeds that it read during the wait: " + goal.reason);
  link().guide({});
}

// A read that fails while a position move waits for rest aborts the move with the failure: the arm can still move.
void a_read_that_fails_while_a_position_move_waits_for_rest_aborts_the_move() {
  Robot robot = make_robot();
  link().guide({0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0});
  const Vector7d target = offset_on_joint_1(current_q(robot), 0.05);
  link().fail_reads_after(3);
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the position move ends");
  const auto goal = robot.goal();
  check(link().motion_start_reflexes() == 0, "the position loop started after a failed read: " + goal.reason);
  check(goal.status == GoalStatus::ABORTED && contains(goal.reason, franka::fake::LOST_READ),
        "the move does not give the failed read: " + goal.reason);
  link().guide({});
}

// After a command that the robot missed, the next command steps the commanded speed, and the robot stops the arm with
// joint_motion_generator_velocity_discontinuity. libfranka's rate limiter keeps each command within the FR3 limits from
// the last command that the robot took.
void the_position_loop_runs_under_the_libfranka_rate_limiter() {
  Robot robot = make_robot();
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 0.05));
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the position move is reached");
  check(link().position_loop_limits_rate(), "the position loop runs without the rate limiter");
  robot.stop();
}

void a_state_read_carries_the_mode_of_the_arm() {
  Robot robot = make_robot();
  check(robot.state().robot_mode == franka::RobotMode::kIdle, "an arm at rest reads Idle");
  link().set_mode(franka::RobotMode::kReflex);
  check(robot.state().robot_mode == franka::RobotMode::kReflex, "an arm in a reflex reads Reflex");
}

void a_state_read_during_a_move_carries_the_mode_of_the_control_tick() {
  Robot robot = make_robot();
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.5));
  check(wait_until([&] { return robot.state().robot_mode == franka::RobotMode::kMove; }), "a moving arm reads Move");
  robot.stop();
  check(robot.state().robot_mode == franka::RobotMode::kIdle, "a stopped arm reads Idle");
}

void a_state_read_after_a_recovery_carries_the_mode_that_the_recovery_left() {
  Robot robot = make_robot();
  link().set_mode(franka::RobotMode::kReflex);
  robot.recover_from_errors();
  check(robot.state().robot_mode == franka::RobotMode::kIdle, "a recovered arm reads Idle");
}

// The text of libfranka's exception at a reflex during a move, as a rig logs it.
constexpr const char* REFLEX_DURING_A_MOVE =
    "libfranka: Move command aborted: motion aborted by reflex! [\"cartesian_reflex\", "
    "\"joint_motion_generator_velocity_discontinuity\", \"tau_J_range_violation\"]";

// What the Robot writes to std::cerr while this lives.
class CapturedErrors {
 public:
  CapturedErrors() : old_(std::cerr.rdbuf(text_.rdbuf())) {}
  ~CapturedErrors() { std::cerr.rdbuf(old_); }
  std::string text() const { return text_.str(); }

 private:
  std::ostringstream text_;
  std::streambuf* old_;
};

franka::Record a_record_tick(std::uint64_t ms, double rate) {
  franka::Record row;
  row.state.time = franka::Duration(ms);
  row.state.control_command_success_rate = rate;
  return row;
}

void the_record_summary_gives_the_span_the_last_joints_and_each_peak_with_its_joint_and_time() {
  check(positronic_franka::control_record_summary(std::vector<franka::Record>{}).empty(),
        "an empty record has a summary");
  std::vector<franka::Record> record = {a_record_tick(100, 1.0), a_record_tick(101, 0.97), a_record_tick(103, 0.0)};
  record[1].state.tau_J = {0, -70.0, 0, 20.0, 0, 0, 0};
  record[2].state.tau_J = {0, 50.0, 0, 0, 0, 0, 0};
  record[2].state.tau_ext_hat_filtered = {0, 0, 0, 0, 0, -4.5, 0};
  record[1].state.K_F_ext_hat_K = {3.0, 0, -4.0, 9.0, 0, 0};
  record[2].state.ddq_d = {523.0, 0, 0, 0, 0, 0, -10.0};
  record[2].state.q = {0.1, -0.2, 0.3, -1.5, 0.0, 1.5, 0.785};
  record[2].state.dq = {0.25, 0, 0, 0, 0, 0, -0.5};
  const std::string summary = positronic_franka::control_record_summary(record);
  const std::string expected =
      "3 ticks from 100 to 103 ms robot time, longest gap 2 ms, least command success rate 0.97; last tick q "
      "[0.100, -0.200, 0.300, -1.500, 0.000, 1.500, 0.785] rad, dq [0.250, 0.000, 0.000, 0.000, 0.000, 0.000, "
      "-0.500] rad/s; peak joint torque 70.0 Nm at joint 2, 101 ms; peak external joint torque 4.5 Nm at joint 6, "
      "103 ms; peak external force 5.0 N, 101 ms; peak commanded joint acceleration 523.0 rad/s^2 at joint 1, 103 ms";
  check(summary == expected, "the summary reads\n" + summary + "\nnot\n" + expected);
}

void only_a_control_exception_with_a_record_writes_a_record_line() {
  CapturedErrors captured;
  positronic_franka::print_control_thread_error("Joint", std::runtime_error("lost"));
  positronic_franka::print_control_thread_error("Joint", franka::ControlException("no record"));
  positronic_franka::print_control_thread_error("Torque", franka::ControlException("reflex", {a_record_tick(7, 1.0)}));
  const std::string expected =
      "Joint control thread error: lost\nJoint control thread error: no record\nTorque control thread error: "
      "reflex\nTorque control thread record: 1 ticks from 7 to 7 ms robot time, longest gap 0 ms; last tick q "
      "[0.000, -0.800, 0.000, -2.300, 0.000, 1.600, 0.800] rad, dq [0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000] "
      "rad/s; peak joint torque 0.0 Nm at joint 1, 7 ms; peak external joint torque 0.0 Nm at joint 1, 7 ms; peak "
      "external force 0.0 N, 7 ms; peak commanded joint acceleration 0.0 rad/s^2 at joint 1, 7 ms\n";
  check(captured.text() == expected, "the lines read\n" + captured.text() + "not\n" + expected);
}

// A reflex that ends the loop of `mode` during a move writes libfranka's error and the summary of the record that
// libfranka keeps of the last ticks. The move ends with libfranka's text.
void check_a_reflex_during_a_move_writes_its_record(const positronic_franka::ControlMode& mode,
                                                    const std::string& loop) {
  std::string errors;
  positronic_franka::Goal goal;
  std::uint64_t last_ms = 0;
  {
    CapturedErrors captured;
    link().reset();
    Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, 10.0);
    robot.set_target_joints(offset_on_joint_1(current_q(robot), 0.5));
    check(wait_until([&] { return robot.state().time > 0.0; }), "the " + loop + " loop does not tick");
    link().tick_by_hand();
    link().tick(5);
    link().load({0, 0, 0, -95.0, 0, 0, 0}, {0, 0, 0, 60.0, 0, 0, 0}, {30.0, -40.0, 0, 0, 0, 0});
    link().reflex_after(3, REFLEX_DURING_A_MOVE);
    link().tick(3);
    check(wait_until([&] { return robot.goal().status == GoalStatus::ABORTED; }),
          "the reflex does not abort the " + loop + " move");
    goal = robot.goal();
    last_ms = link().state().time.toMSec();
    link().tick_freely();
    errors = captured.text();
  }
  const std::string name = loop == "position" ? "Joint" : "Torque";
  check(goal.reason == REFLEX_DURING_A_MOVE, "the " + loop + " move ends with " + goal.reason);
  check(contains(errors, name + " control thread error: " + REFLEX_DURING_A_MOVE + "\n"),
        "the " + loop + " loop does not write libfranka's error:\n" + errors);
  const std::string record_line = name + " control thread record: ";
  check(contains(errors, record_line), "the " + loop + " loop writes no record:\n" + errors);
  const std::string record = errors.substr(errors.find(record_line));
  for (const std::string& part :
       {" to " + std::to_string(last_ms) + " ms robot time", std::string("least command success rate 1.00"),
        "peak joint torque 95.0 Nm at joint 4, " + std::to_string(last_ms - 2) + " ms",
        "peak external joint torque 60.0 Nm at joint 4, " + std::to_string(last_ms - 2) + " ms",
        "peak external force 50.0 N, " + std::to_string(last_ms - 2) + " ms"})
    check(contains(record, part), "the " + loop + " record does not say \"" + part + "\":\n" + record);
}

void a_reflex_during_a_position_move_writes_its_record() {
  check_a_reflex_during_a_move_writes_its_record(InternalImpedance{}, "position");
}

void a_reflex_during_a_torque_move_writes_its_record() {
  check_a_reflex_during_a_move_writes_its_record(SoftwareImpedance{}, "torque");
}

Robot make_bounded_robot(const std::optional<WorkspaceBounds>& bounds,
                         const positronic_franka::ControlMode& mode = InternalImpedance{}, bool clip_self = false,
                         double timeout_s = TIMEOUT_S) {
  link().reset();
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, timeout_s, bounds, clip_self, fr3_with_gripper());
}

WorkspaceBounds a_desk(double offset = 0.02) {
  return WorkspaceBounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), offset, 0.006, -0.005}});
}

// Unconfigured, the guard reports nothing and passes each target as it is.
void with_no_bounds_the_state_reports_no_guard_and_the_target_as_commanded() {
  Robot robot = make_robot();
  const auto before = robot.state();
  check(!robot.workspace_bounds() && !before.bounds_hash, "a new Robot has bounds");
  check(before.guard.bindings.empty() && before.guard.deepest.empty(), "a new Robot reports a guard");
  check(!before.committed_target, "a new Robot reports a committed target");
  const Vector7d target = offset_on_joint_1(current_q(robot), 0.3);
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the move is reached");
  check(arm_comes_to(robot, target), "the arm does not come to the target");
  const auto after = robot.state();
  check(after.committed_target && *after.committed_target == target, "the committed target is not the target");
  check(after.guard.bindings.empty() && !after.bounds_hash, "the guard reports a binding");
  robot.stop();
}

void bounds_given_at_the_start_are_in_force() {
  Robot robot = make_bounded_robot(a_desk());
  check(robot.state().bounds_hash == a_desk().hash(), "the state does not report the bounds of the start");
  check(robot.workspace_bounds() && robot.workspace_bounds()->hash() == a_desk().hash(), "the bounds are not kept");
}

void bounds_need_an_arm_model_with_bounded_parts() {
  bool refused = false;
  try {
    link().reset();
    Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, InternalImpedance{}, TIMEOUT_S, a_desk());
  } catch (const std::invalid_argument& e) {
    refused = contains(e.what(), "bounded parts");
  }
  check(refused, "bounds on the FR3 with no bounded part are taken");
  Robot robot = make_robot();
  refused = false;
  try {
    robot.set_workspace_bounds(a_desk());
  } catch (const std::invalid_argument&) {
    refused = true;
  }
  check(refused && !robot.workspace_bounds(), "set_workspace_bounds takes bounds on the FR3 with no bounded part");
}

void bounds_change_at_rest_and_go_with_none() {
  Robot robot = make_bounded_robot(std::nullopt);
  robot.set_workspace_bounds(a_desk());
  check(robot.state().bounds_hash == a_desk().hash(), "the bounds are not set before the first move");
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 0.3));
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the move is reached");
  check(wait_until([&] { return robot.state().dq.cwiseAbs().maxCoeff() == 0.0; }), "the arm comes to rest");
  robot.set_workspace_bounds(a_desk(0.03));
  check(robot.state().bounds_hash == a_desk(0.03).hash(), "the bounds are not set at rest in a running loop");
  robot.set_workspace_bounds(std::nullopt);
  check(!robot.state().bounds_hash && !robot.workspace_bounds(), "None does not remove the bounds");
  robot.stop();
}

void a_bounds_change_during_a_move_is_refused() {
  Robot robot = make_bounded_robot(std::nullopt);
  robot.set_workspace_bounds(a_desk());
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.0));
  bool raised = false;
  try {
    robot.set_workspace_bounds(std::nullopt);
  } catch (const std::runtime_error& e) {
    raised = contains(e.what(), "only at rest");
  }
  check(raised, "a change during a move is taken");
  check(robot.state().bounds_hash == a_desk().hash(), "a refused change changed the bounds");
  robot.stop();
}

// An FR3 posture with the shoulder back and the elbow folded: link 5 is 5.1 cm from link 2. The straight joint move
// to it from the fake's start passes 0.09 m at 87 % of the way.
Vector7d shoulder_back_elbow_folded() {
  Vector7d q;
  q << 0.98877418, -1.15661502, -0.96312511, -2.93868756, -0.990777671, 2.05664039, 1.14565432;
  return q;
}

double least_clearance(const Vector7d& q) {
  double least = std::numeric_limits<double>::infinity();
  for (const auto& pair : positronic_franka::self_collision_clearances(q)) least = std::min(least, pair.clearance);
  return least;
}

double least_clearance_on_the_move(const Vector7d& from, const Vector7d& to) {
  double least = least_clearance(from);
  for (int i = 1; i <= 1000; ++i) least = std::min(least, least_clearance(from + i / 1000.0 * (to - from)));
  return least;
}

Robot make_clipping_robot(const positronic_franka::ControlMode& mode = InternalImpedance{}) {
  link().reset();
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, TIMEOUT_S, std::nullopt,
               /*clip_joint_targets_self_collision=*/true);
}

// With no control loop, an arm that a hand moves is not at rest either.
void a_bounds_change_while_a_hand_moves_the_arm_is_refused() {
  Robot robot = make_bounded_robot(std::nullopt);
  link().guide({0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0});
  bool raised = false;
  try {
    robot.set_workspace_bounds(a_desk());
  } catch (const std::runtime_error& e) {
    raised = contains(e.what(), "only at rest");
  }
  check(raised, "a change while a hand moves the arm is taken");
  check(!robot.state().bounds_hash, "a refused change changed the bounds");
  link().guide({});
  robot.set_workspace_bounds(a_desk());
  check(robot.state().bounds_hash == a_desk().hash(), "a change at rest is refused");
}

// Unconfigured, a joint target is not checked for self-collision.
void with_no_clip_a_joint_target_into_the_arm_is_reached_as_commanded() {
  Robot robot = make_robot();
  const Vector7d target = shoulder_back_elbow_folded();
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the move ends");
  check(robot.goal().status == GoalStatus::REACHED, "the move is not reached");
  check(arm_comes_to(robot, target), "the arm does not come to the target");
  const auto st = robot.state();
  check(*st.committed_target == target, "the committed target is not the target");
  check(st.guard.bindings.empty(), "the guard reports a binding");
  robot.stop();
}

void the_clip_stops_a_joint_target_at_the_self_collision_floor_and_the_move_ends_bounded() {
  Robot robot = make_clipping_robot();
  const Vector7d start = current_q(robot), target = shoulder_back_elbow_folded();
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the move ends");
  const auto goal = robot.goal();
  check(goal.status == GoalStatus::BOUNDED, "the shortened move does not end BOUNDED: " + goal.reason);
  const auto st = robot.state();
  const Vector7d committed = *st.committed_target;
  const double part = (committed - start).norm() / (target - start).norm();
  check(part > 0.8 && part < 0.9, "the committed target is at " + std::to_string(part) + " of the move, not 0.87");
  check(least_clearance_on_the_move(start, committed) >= positronic_franka::IK_SELF_COLLISION_CLEARANCE -
                                                             positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
        "the committed move takes two links closer than the floor");
  check(arm_comes_to(robot, committed), "the arm does not come to the committed target");
  check(st.guard.bindings.size() == 1 && st.guard.bindings.at("self") == 1, "the binding is not counted at 'self'");
  robot.stop();
}

// A hand pushes the arm between the read that the clip starts from and the start of the torque loop. The loop checks
// the self pairs of the move again from its own reference, which ends at the committed target above the floor.
void under_software_impedance_a_move_from_a_reference_that_moved_since_the_clip_is_checked_again() {
  Robot robot = make_clipping_robot(SoftwareImpedance{});
  const Vector7d start = current_q(robot);
  link().drift_on_read({0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  robot.set_target_joints(shoulder_back_elbow_folded());
  link().drift_on_read({});
  std::vector<Vector7d> refs;
  check(wait_until([&] {
          const auto st = robot.state();
          refs.push_back(st.q_d);
          return st.q_d == *st.committed_target;
        }, milliseconds(60000)),
        "the reference does not come to the committed target");
  check(std::abs(robot.state().q(0) - start(0) - 0.1) < 1e-12, "the hand does not push the arm by two reads");
  for (std::size_t i = 1; i < refs.size(); ++i)
    check(least_clearance_on_the_move(refs[i - 1], refs[i]) >= positronic_franka::IK_SELF_COLLISION_CLEARANCE -
                                                                  positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
          "the reference takes two links closer than the floor");
  robot.stop();
}

void a_clear_joint_target_under_the_clip_is_reached() {
  Robot robot = make_clipping_robot();
  const Vector7d target = offset_on_joint_1(current_q(robot), 0.3);
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the move ends");
  check(robot.goal().status == GoalStatus::REACHED, "a clear move does not end REACHED");
  const auto st = robot.state();
  check(*st.committed_target == target && st.guard.bindings.empty(), "the clip changed a clear target");
  robot.stop();
}

// The torque loop's reference moves from where it is, so the clip starts there and the reference ends at the
// committed target.
void under_software_impedance_the_reference_stops_at_the_committed_target() {
  Robot robot = make_clipping_robot(SoftwareImpedance{});
  robot.set_target_joints(shoulder_back_elbow_folded());
  const Vector7d committed = *robot.state().committed_target;
  check(committed != shoulder_back_elbow_folded(), "the clip let the target through");
  check(wait_until([&] { return robot.state().q_d == committed; }),
        "the reference stops short of the committed target");
  robot.stop();
}

// A front wall 0.42 m ahead of the base. The pad point starts 0.32 m ahead of the base.
WorkspaceBounds a_front_wall() {
  return WorkspaceBounds({{"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.42, 0.0, -0.005}});
}

// From the fake's start, joints 2 and 4 lean the arm forward and take the pad point 0.48 m ahead of the base.
Vector7d leaning_forward(const Vector7d& start) {
  Vector7d q = start;
  q(1) += 0.8;
  q(3) += 0.4;
  return q;
}

// The least, over `poses`, of a part's distance past its clip floor at a side: its floor, or its distance at `from`
// when that is less.
double least_to_floor_at(const WorkspaceBounds& bounds, const Vector7d& from, const std::vector<Vector7d>& poses) {
  shared_kinematics::ArmModel model = fr3_with_gripper();
  model.self.pairs.clear();
  const shared_kinematics::Guard guard(model, bounds.sides());
  const auto at_from = guard.distances(from).planes;
  double least = std::numeric_limits<double>::infinity();
  for (const Vector7d& q : poses) {
    const auto rows = guard.distances(q).planes;
    for (std::size_t k = 0; k < rows.size(); ++k)
      least = std::min(least, rows[k].distance - std::min(rows[k].floor, at_from[k].distance));
  }
  return least;
}

// least_to_floor_at() over the move from `from` to 1000 points of the way to `to`.
double least_to_floor_on_the_move(const WorkspaceBounds& bounds, const Vector7d& from, const Vector7d& to) {
  std::vector<Vector7d> poses;
  for (int i = 0; i <= 1000; ++i) poses.push_back(from + i / 1000.0 * (to - from));
  return least_to_floor_at(bounds, from, poses);
}

void a_joint_target_past_a_side_stops_at_the_side_and_the_move_ends_bounded() {
  Robot robot = make_bounded_robot(a_front_wall());
  const Vector7d start = current_q(robot), target = leaning_forward(start);
  robot.set_target_joints(target);
  // Near the wall the plan slows in steps, so give it more time.
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)), "the move ends");
  const auto goal = robot.goal();
  check(goal.status == GoalStatus::BOUNDED, "the move to a target past the wall does not end BOUNDED: " + goal.reason);
  const auto st = robot.state();
  const Vector7d committed = *st.committed_target;
  check(committed != target, "the clip let the target through");
  check(least_to_floor_on_the_move(a_front_wall(), start, committed) >=
            -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
        "the committed move takes a part past its floor at the wall");
  check(least_to_floor_on_the_move(a_front_wall(), start, target) < -0.01, "the target is not past the wall");
  check(st.guard.bindings.size() == 1 && st.guard.bindings.at("front") == 1, "the binding is not counted at the wall");
  check(st.guard.slowed_ticks.count("front") && st.guard.slowed_ticks.at("front") > 0, "the plan does not slow");
  check(arm_comes_to(robot, committed), "the arm does not come to the committed target");
  const std::uint64_t slowed = robot.state().guard.slowed_ticks.at("front");
  const double t0 = robot.state().time;
  check(wait_until([&] { return robot.state().time > t0 + 0.2; }), "the loop does not tick at rest");
  check(robot.state().guard.slowed_ticks.at("front") == slowed, "the ticks at rest count as slowed");
  robot.stop();
}

// A move near a side ends at a low velocity scale. With the bounds removed, the next move plays at full speed.
void after_the_bounds_go_a_move_plays_at_full_speed() {
  Robot robot = make_bounded_robot(a_front_wall());
  const Vector7d start = current_q(robot);
  robot.set_target_joints(leaning_forward(start));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)),
        "the move near the wall does not end");
  check(robot.state().guard.slowed_ticks.count("front"), "the move near the wall does not slow");
  robot.set_workspace_bounds(std::nullopt);
  const double t0 = robot.state().time;
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)),
        "the move back does not end");
  check(robot.goal().status == GoalStatus::REACHED, "the move back does not end REACHED: " + robot.goal().reason);
  const double took = robot.state().time - t0;
  check(took < 1.0, "the move back takes " + std::to_string(took) + " s of loop time");
  robot.stop();
}

// After a move that slowed at the front wall, a new box starts its report clean: no tick counts at the old side.
void after_a_box_change_no_tick_counts_at_a_side_of_the_old_box() {
  Robot robot = make_bounded_robot(a_front_wall());
  const Vector7d start = current_q(robot);
  robot.set_target_joints(leaning_forward(start));
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)),
        "the move near the wall does not end");
  robot.set_workspace_bounds(a_desk(1.0));
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)),
        "the move back does not end");
  check(robot.state().guard.slowed_ticks.count("front") == 0, "the new report counts ticks at the old front wall");
  robot.stop();
}

// A caller that streams a new target at each tick toward the front wall still gets the velocity steps, and the arm
// stays inside the floors at each tick.
void a_target_at_each_tick_still_slows_near_a_side() {
  Robot robot = make_bounded_robot(a_front_wall(), InternalImpedance{}, false, 10.0);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the start does not end");
  const Vector7d far = leaning_forward(start);
  std::vector<Vector7d> visited;
  link().tick_by_hand();
  for (int i = 1; i <= 1500; ++i) {
    robot.set_target_joints(start + std::min(1.0, i / 300.0) * (far - start));
    link().tick(1);
    visited.push_back(robot.state().q);
  }
  const auto st = robot.state();
  link().tick_freely();
  check(st.guard.slowed_ticks.count("front") && st.guard.slowed_ticks.at("front") > 0,
        "the streamed plans do not slow at the wall");
  check(least_to_floor_at(a_front_wall(), start, visited) >= -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
        "the arm passes its floor at the wall at a tick");
  check(least_to_floor_on_the_move(a_front_wall(), start, far) < -0.01, "the streamed targets do not go past the wall");
  robot.stop();
}

// One joint target of a recorded stream, and when it came.
struct TimedTarget {
  int ms = 0;
  Vector7d q;
};

// The recorded teleop stream in tests/data, read from the repository root.
std::vector<TimedTarget> teleop_joint_targets() {
  const char* path = "tests/data/teleop_joint_targets.txt";
  std::ifstream in(path);
  check(in.good(), std::string("cannot read ") + path + " from the working directory");
  std::vector<TimedTarget> targets;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream row(line);
    TimedTarget target;
    row >> target.ms;
    for (int i = 0; i < 7; ++i) row >> target.q(i);
    check(!row.fail(), std::string("a bad line in ") + path);
    targets.push_back(target);
  }
  return targets;
}

// The FR3 with a gripper, its parts bounded by the box, and the gripper in the self pairs of the clip.
shared_kinematics::ArmModel fr3_with_gripper_bounded_and_in_the_self_pairs() {
  shared_kinematics::ArmModel model = fr3_with_gripper_self_pairs();
  for (const shared_kinematics::Body& body : fr3_with_gripper().bodies) model.bodies.push_back(body);
  return model;
}

// A machine that runs other work can make any tick slow, but not the same tick in each round.
constexpr int BUDGET_ROUNDS = 3;

// The least processor time of each tick, s, over rounds of `play`, which gives the times of the same ticks each time.
// It plays a new round only while a tick is over TICK_BUDGET in each round before, at most BUDGET_ROUNDS in all.
std::vector<double> least_tick_times(const std::function<std::vector<double>()>& play) {
  const double budget_s = std::chrono::duration<double>(positronic_franka::TICK_BUDGET).count();
  std::vector<double> least = play();
  for (int round = 1; round < BUDGET_ROUNDS; ++round) {
    if (std::none_of(least.begin(), least.end(), [&](double s) { return s > budget_s; })) break;
    const std::vector<double> took = play();
    check(took.size() == least.size(), "a round has " + std::to_string(took.size()) + " ticks, the first one " +
                                           std::to_string(least.size()));
    for (std::size_t i = 0; i < took.size(); ++i) least[i] = std::min(least[i], took[i]);
  }
  return least;
}

void check_each_tick_is_in_its_budget(const std::function<std::vector<double>()>& play) {
  const std::vector<double> least = least_tick_times(play);
  const double budget_s = std::chrono::duration<double>(positronic_franka::TICK_BUDGET).count();
  const auto slowest = std::max_element(least.begin(), least.end());
  check(slowest != least.end(), "no tick ran");
  std::cout << "  " << least.size() << " ticks; the slowest takes " << *slowest * 1e3 << " ms of the processor\n";
  check(*slowest <= budget_s, "tick " + std::to_string(slowest - least.begin()) + " of " +
                                  std::to_string(least.size()) + " takes at least " + std::to_string(*slowest * 1e3) +
                                  " ms in each of " + std::to_string(BUDGET_ROUNDS) + " rounds, more than " +
                                  std::to_string(budget_s * 1e3) + " ms");
}

void only_a_tick_that_is_slow_in_each_round_is_over_the_budget() {
  int round = 0;
  check_each_tick_is_in_its_budget([&] {
    std::vector<double> took(10, 1e-4);
    took[round++] = 1e-3;
    return took;
  });
  check(round == 2, "a slow tick at another place in each round gives " + std::to_string(round) + " rounds, not 2");
  std::string failure;
  try {
    check_each_tick_is_in_its_budget([] { return std::vector<double>{1e-4, 1e-3, 1e-4}; });
  } catch (const Failure& f) {
    failure = f.what;
  }
  check(contains(failure, "tick 1 of 3"), "a tick that is slow in each round passes: " + failure);
}

// A recorded teleop stream near a desk and a front wall, under the box and the self-collision clip, at the dynamics
// factor of the recording. Each tick of the position loop takes at most TICK_BUDGET of the processor, and the arm
// keeps each check of the guard at its floor at each tick.
void a_teleop_stream_under_the_box_and_the_clip_keeps_each_tick_in_its_budget() {
  const WorkspaceBounds bounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), -0.065, 0.0, -0.005},
                                {"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.90, 0.0, -0.005}});
  const shared_kinematics::ArmModel model = fr3_with_gripper_bounded_and_in_the_self_pairs();
  const std::vector<TimedTarget> targets = teleop_joint_targets();
  const std::shared_ptr<const shared_kinematics::Guard> guard =
      positronic_franka::make_arm_guards(model, bounds, true).target;
  const shared_kinematics::Distances at_start = guard->distances(targets.front().q);
  double least_to_floor = std::numeric_limits<double>::infinity();
  const auto look = [&] {
    const shared_kinematics::Distances rows = guard->distances(Eigen::Map<const Vector7d>(link().state().q.data()));
    for (std::size_t k = 0; k < rows.planes.size(); ++k)
      least_to_floor = std::min(
          least_to_floor, rows.planes[k].distance - std::min(rows.planes[k].floor, at_start.planes[k].distance));
    for (std::size_t k = 0; k < rows.pairs.size(); ++k) {
      const double floor = std::min(guard->self_pair_limit(static_cast<int>(k)), at_start.pairs[k].clearance);
      least_to_floor = std::min(least_to_floor, rows.pairs[k].clearance - floor);
    }
  };
  check_each_tick_is_in_its_budget([&] {
    link().reset();
    link().use_kinematics(franka::fake::Kinematics::kFr3);
    std::array<double, 7> start{};
    for (int i = 0; i < 7; ++i) start[i] = targets.front().q(i);
    link().place(start);
    Robot robot("fake", franka::RealtimeConfig::kIgnore, 0.2, InternalImpedance{}, TIMEOUT_S, bounds, true, model);
    // tick() lets no tick run before the control call starts.
    robot.set_target_joints(targets.front().q);
    check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the start does not end");
    link().tick_by_hand();
    link().time_callbacks();
    int tick = 0;
    for (std::size_t i = 1; i < targets.size(); ++i) {
      robot.set_target_joints(targets[i].q);
      for (; tick < targets[i].ms; ++tick, look()) link().tick(1);
    }
    for (int i = 0; i < 1000; ++i, look()) link().tick(1);
    const std::vector<double> took = link().callback_cpu_seconds();
    link().tick_freely();
    robot.stop();
    check(took.size() > 10000, "the stream plays " + std::to_string(took.size()) + " ticks");
    return took;
  });
  check(least_to_floor >= -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
        "the arm passes a floor by " + std::to_string(-least_to_floor) + " m at a tick");
}

// The recorded teleop stream under the box and the self-collision clip: after the first ticks of the loop, a tick of
// the position loop takes no heap memory. The clip of each target runs on the caller's thread, so the count leaves it
// out.
void a_teleop_stream_under_the_box_and_the_clip_allocates_nothing_after_the_first_tick() {
  const WorkspaceBounds bounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), -0.065, 0.0, -0.005},
                                {"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.90, 0.0, -0.005}});
  const std::vector<TimedTarget> targets = teleop_joint_targets();
  link().reset();
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  std::array<double, 7> start{};
  for (int i = 0; i < 7; ++i) start[i] = targets.front().q(i);
  link().place(start);
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 0.2, InternalImpedance{}, 10.0, bounds, true,
              fr3_with_gripper_bounded_and_in_the_self_pairs());
  robot.set_target_joints(targets.front().q);
  check(wait_until([&] { return robot.state().time > 0.0; }), "the position loop does not tick");
  link().tick_by_hand();
  const std::uint64_t before = heap_allocations.load();
  int tick = 0;
  for (std::size_t i = 1; i < targets.size(); ++i) {
    {
      const NotCounted caller;
      robot.set_target_joints(targets[i].q);
    }
    for (; tick < targets[i].ms; ++tick) link().tick(1);
  }
  const std::uint64_t made = heap_allocations.load() - before;
  link().tick_freely();
  robot.stop();
  check(tick > 9000, "the stream plays " + std::to_string(tick) + " ticks");
  check(made == 0, std::to_string(tick) + " ticks of the stream make " + std::to_string(made) + " allocations");
}

using Bindings = std::map<std::string, std::uint64_t>;

// A move toward `first`, then after `ticks` a move toward `second`, on the hand-ticked fake, with `bounds` and the
// self-collision clip when `clip_self`.
struct Retarget {
  std::optional<WorkspaceBounds> bounds;
  bool clip_self = false;
  Vector7d first, second;
  int ticks = 0;
};

// What the position loop did on a retarget.
struct RetargetRun {
  positronic_franka::Goal goal;
  positronic_franka::State state;
  Bindings first_bindings;  // the bindings before the second move
  // The committed target of the second move, as set_target_joints gave it.
  Vector7d second_committed;
  // The least, over the ticks, of a check of the guard above its floor: its floor, or its value at the start when
  // that is less.
  double least_to_floor = 0.0;
};

RetargetRun run_retarget(const Retarget& r) {
  Robot robot = make_bounded_robot(r.bounds, InternalImpedance{}, r.clip_self, 10.0);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the start does not end");
  const std::shared_ptr<const shared_kinematics::Guard> guard =
      positronic_franka::make_arm_guards(fr3_with_gripper(), r.bounds, r.clip_self).target;
  const shared_kinematics::Distances at_start = guard->distances(start);
  const double clearance = guard->model().self.clearance;
  RetargetRun run;
  run.least_to_floor = std::numeric_limits<double>::infinity();
  const auto look = [&] {
    const shared_kinematics::Distances rows = guard->distances(Eigen::Map<const Vector7d>(link().state().q.data()));
    for (std::size_t k = 0; k < rows.planes.size(); ++k)
      run.least_to_floor = std::min(
          run.least_to_floor, rows.planes[k].distance - std::min(rows.planes[k].floor, at_start.planes[k].distance));
    for (std::size_t k = 0; k < rows.pairs.size(); ++k)
      run.least_to_floor = std::min(run.least_to_floor,
                                    rows.pairs[k].clearance - std::min(clearance, at_start.pairs[k].clearance));
  };
  link().tick_by_hand();
  robot.set_target_joints(r.first);
  for (int i = 0; i < r.ticks; ++i, look()) link().tick(1);
  run.first_bindings = robot.state().guard.bindings;
  robot.set_target_joints(r.second);
  run.second_committed = *robot.state().committed_target;
  for (int i = 0; i < 20000 && robot.goal().status == GoalStatus::IN_FLIGHT; ++i, look()) link().tick(1);
  link().tick(200);
  look();
  run.goal = robot.goal();
  run.state = robot.state();
  link().tick_freely();
  robot.stop();
  return run;
}

// A retarget during a fast move gets a plan that leaves the clipped joint line and brings two links closer than the
// clearance. The position loop brakes, the move ends BOUNDED where the brake stops, and the links keep the clearance.
void a_retarget_whose_plan_brings_two_links_too_close_brakes_and_ends_bounded() {
  Vector7d first, second;
  first << 0.085685566353384424, -0.38185236011868895, -0.56080959107845052, -3.0, -0.014548021326547866,
      1.4355515400008243, 0.86063895399797863;
  second << 0.82167226687014905, -0.62046024570859526, -0.46798736401990615, -1.9897270822297473, 0.45099503027404242,
      0.63539928011235092, 1.334850696122557;
  const RetargetRun run = run_retarget({std::nullopt, true, first, second, 258});
  check(run.goal.status == GoalStatus::BOUNDED, "the retarget does not end BOUNDED: " + run.goal.reason);
  check(run.first_bindings == Bindings{{positronic_franka::SELF_COLLISION_KEY, 1}}, "the first move is not one binding");
  check(run.state.guard.bindings == Bindings{{positronic_franka::SELF_COLLISION_KEY, 2}},
        "the clip and the brake of the second move are not one binding");
  check(*run.state.committed_target != run.second_committed, "the committed target is not where the brake stops");
  check((run.state.q - *run.state.committed_target).cwiseAbs().maxCoeff() < 1e-9,
        "the arm does not rest at the committed target");
  check(run.least_to_floor >= -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
        "two links come closer than the clearance by " + std::to_string(-run.least_to_floor) + " m");
}

// A retarget during a fast move toward a side gets a plan that leaves the clipped joint line. Near the side the plan
// slows in steps, the arm stays inside the floors, and the move ends at its committed target.
void a_retarget_toward_a_side_slows_and_stays_inside() {
  Vector7d first, second;
  first << -0.11694428198491763, -0.9154997834015185, -0.22095288070423333, -1.6004954784656524, 0.45113354031275749,
      0.85759909738339068, 0.20763138048818564;
  second << 0.20149837562135275, -0.85729407229344545, -0.27732921278850781, -1.966872101455079, 0.093063154299875619,
      1.7234590173810194, 0.63548757751881602;
  const WorkspaceBounds side({{"cut", SideKind::kSurface,
                               Eigen::Vector3d(0.68650282745621583, -0.66391871528757074, 0.29652286148882828),
                               -0.2382481847426457, 0.0, -0.005}});
  const RetargetRun run = run_retarget({side, false, first, second, 122});
  check(run.goal.status != GoalStatus::IN_FLIGHT && run.goal.status != GoalStatus::ABORTED,
        "the retarget does not end: " + run.goal.reason);
  check(run.state.guard.slowed_ticks.count("cut") && run.state.guard.slowed_ticks.at("cut") > 0,
        "the plan does not slow at the side");
  // Ruckig ends each plan at its target within its own precision.
  check((run.state.q - *run.state.committed_target).cwiseAbs().maxCoeff() < 1e-6,
        "the arm does not rest at the committed target");
  check(run.least_to_floor >= -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
        "a part passes its floor by " + std::to_string(-run.least_to_floor) + " m");
}

// With bounds but no self-collision clip, a joint target is checked against the box alone.
void with_bounds_and_no_clip_a_joint_target_is_not_checked_for_self_collision() {
  Robot robot = make_bounded_robot(a_desk(1.0));
  const Vector7d target = shoulder_back_elbow_folded();
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the move ends");
  check(robot.goal().status == GoalStatus::REACHED, "the move into the arm does not end REACHED");
  check(*robot.state().committed_target == target && robot.state().guard.bindings.empty(),
        "the guard checked a self pair");
  robot.stop();
}

positronic_franka::ToolKinematics fake_fr3_flange(const Vector7d& q) {
  std::array<double, 7> joints;
  Eigen::Map<Vector7d>(joints.data()) = q;
  const auto flange = franka::fake::fr3_flange(joints);
  return {Eigen::Map<const Eigen::Matrix4d>(flange.pose.data()),
          Eigen::Map<const positronic_franka::SpatialJacobian>(flange.zero_jacobian.data())};
}

Vector7d flange_pose_at(const Vector7d& q) {
  const Eigen::Matrix4d T = fake_fr3_flange(q).pose;
  const Eigen::Quaterniond turn(Eigen::Matrix3d(T.topLeftCorner<3, 3>()));
  Vector7d pose;
  pose << T.topRightCorner<3, 1>(), turn.w(), turn.x(), turn.y(), turn.z();
  return pose;
}

// With no bounds, the IK of the Robot is the IK of the FR3 self pairs.
void with_no_bounds_the_ik_is_the_ik_of_the_fr3_self_pairs() {
  Robot robot = make_bounded_robot(std::nullopt);
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  const Vector7d start = current_q(robot);
  for (const Vector7d& q_target : {leaning_forward(start), shoulder_back_elbow_folded()}) {
    const Vector7d pose = flange_pose_at(q_target);
    const Vector7d ours = robot.inverse_kinematics_with_limits(pose, start, 1.0);
    check(ours == positronic_franka::solve_pose_ik(fake_fr3_flange, pose, start, 1.0).q, "the IK differs");
  }
}

// The IK pushes the parts away from the wall and stops the move at its floor.
void the_ik_keeps_the_parts_inside_the_wall_and_moves_toward_the_target() {
  Robot robot = make_bounded_robot(a_front_wall());
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  const Vector7d start = current_q(robot);
  const Vector7d pose = flange_pose_at(leaning_forward(start));
  const Vector7d q = robot.inverse_kinematics_with_limits(pose, start, 1.0);
  const double kept = least_to_floor_on_the_move(a_front_wall(), start, q);
  check(kept >= -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE, "the IK move takes a part past its floor");
  check(kept < 0.02, "the IK answer stays " + std::to_string(kept) + " m from the floor, not near it");
  const double before = (flange_pose_at(start).head<3>() - pose.head<3>()).norm();
  const double after = (flange_pose_at(q).head<3>() - pose.head<3>()).norm();
  check(after < before - 0.05, "the IK answer does not move the flange toward the target");
}

// The desk is at the arm base. The floor of the gripper body, a rigid part that ends level with the pad point, is 5 mm
// above it.
constexpr double GRIPPER_FLOOR = 0.005;
const double PLANE_PUSH_BAND = shared_kinematics::ReachParams{}.plane_push_band;

std::vector<Side> desk_at_the_base() {
  return {{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.0, 0.0, -GRIPPER_FLOOR}};
}

// The flange pose of a tool that points down 0.45 m ahead of the base, with the pad point `height` m above the desk and
// `ahead` m farther out.
Vector7d pose_over_the_desk(double height, double ahead = 0.0) {
  Vector7d straight_down;
  straight_down << 0.0, -0.3, 0.0, -2.2, 0.0, 1.9, 0.785;
  Vector7d pose = flange_pose_at(straight_down);
  pose.head<3>() << 0.45 + ahead, 0.0, height + 0.155;
  return pose;
}

// Commands the flange pose as a live command, and gives the status that the move settles with.
GoalStatus move_to_pose(Robot& robot, const Vector7d& pose) {
  const positronic_franka::PoseIkAnswer answer = robot.solve_pose(pose);
  robot.set_target_joints(answer.q, positronic_franka::DEFAULT_MOVE_DEADLINE_S, answer.held_by);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)),
        "the move to a pose does not end");
  return robot.goal().status;
}

// Puts the arm on the FR3 kinematics, and the pad point 5 cm above the desk.
void go_over_the_desk(Robot& robot) {
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  for (int i = 0; i < 5; ++i) move_to_pose(robot, pose_over_the_desk(0.05));
  check((flange_pose_at(robot.state().q) - pose_over_the_desk(0.05)).head<3>().norm() < 1e-3, "the arm is not there");
}

// The IK keeps the gripper above its floor, so the guard passes the answer whole.
void each_pose_that_the_ik_holds_at_a_side_counts_one_binding_there_and_ends_bounded() {
  Robot robot = make_bounded_robot(WorkspaceBounds(desk_at_the_base()), InternalImpedance{}, false, 10.0);
  go_over_the_desk(robot);
  const Vector7d above = pose_over_the_desk(0.05), below = pose_over_the_desk(-0.05);
  const auto bindings = [&] { return robot.state().guard.bindings; };
  check(bindings().empty(), "a pose above the desk counts a binding");
  for (std::uint64_t n = 1; n <= 20; ++n) {
    check(move_to_pose(robot, below) == GoalStatus::BOUNDED, "a held move does not end BOUNDED");
    check(bindings() == Bindings{{"desk", n}}, "a pose below the desk is not one binding at the desk");
  }
  check(move_to_pose(robot, above) == GoalStatus::REACHED, "the move up does not end REACHED");
  check(bindings() == Bindings{{"desk", 20}}, "a pose above the desk counts a binding");
  robot.stop();
}

// The clip stops the joint target at the side that held_by names.
void a_target_that_the_ik_and_the_clip_hold_at_one_side_counts_one_binding() {
  Robot robot = make_bounded_robot(a_front_wall());
  const Vector7d target = leaning_forward(current_q(robot));
  robot.set_target_joints(target, 10.0, {"front"});
  const auto st = robot.state();
  check(*st.committed_target != target, "the clip does not cut the target");
  check(st.guard.bindings == Bindings{{"front", 1}}, "one target is not one binding");
  robot.stop();
}

// Each call is a target: with the joints of the last one, with other joints, and with no tick of the loop between.
void each_target_of_a_stream_faster_than_the_loop_counts_its_own_binding() {
  Robot robot = make_bounded_robot(a_front_wall());
  const Vector7d start = current_q(robot), past_the_wall = leaning_forward(start);
  robot.set_target_joints(start);
  link().tick_by_hand();
  const auto bindings = [&] { return robot.state().guard.bindings; };
  for (std::uint64_t n = 1; n <= 5; ++n) {
    robot.set_target_joints(past_the_wall);
    check(bindings() == Bindings{{"front", n}}, "an equal target is not a new target");
  }
  robot.set_target_joints(start);
  robot.set_target_joints(start, positronic_franka::DEFAULT_MOVE_DEADLINE_S, {"front"});
  check(bindings() == Bindings{{"front", 6}}, "a target with the joints of the last one takes its count");
  link().tick(50);
  check(bindings() == Bindings{{"front", 6}}, "the ticks of one target count again");
  link().tick_freely();
  robot.stop();
}

void a_target_sent_again_after_a_stop_and_a_recovery_counts_again() {
  Robot robot = make_bounded_robot(a_front_wall());
  const Vector7d past_the_wall = leaning_forward(current_q(robot));
  const auto bindings = [&] { return robot.state().guard.bindings; };
  robot.set_target_joints(past_the_wall);
  robot.stop();
  check(robot.recover_from_errors(), "the recovery fails");
  check(bindings() == Bindings{{"front", 1}}, "a stop or a recovery changes the count");
  robot.set_target_joints(past_the_wall);
  check(bindings() == Bindings{{"front", 2}}, "the target after a recovery is not a new target");
  robot.stop();
}

// The arm stops short of a pose out of its reach, far from the desk.
void a_pose_out_of_reach_that_no_side_limits_counts_no_binding() {
  Robot robot = make_bounded_robot(WorkspaceBounds(desk_at_the_base()), InternalImpedance{}, false, 10.0);
  go_over_the_desk(robot);
  const Vector7d far = pose_over_the_desk(0.3, 0.8);
  for (int i = 0; i < 10; ++i)
    check(move_to_pose(robot, far) == GoalStatus::REACHED, "a pose out of reach does not end REACHED");
  check((flange_pose_at(robot.state().q) - far).head<3>().norm() > 0.05, "the far pose is in reach");
  check(robot.state().guard.bindings.empty(), "a pose that no side limits counts a binding");
  robot.stop();
}

// The IK pushes the gripper up inside a band above its floor. A push of less than 1 mm is no hold.
void only_a_side_that_keeps_the_tool_more_than_1_mm_short_holds_the_ik() {
  Robot robot = make_bounded_robot(WorkspaceBounds(desk_at_the_base()), InternalImpedance{}, false, 10.0);
  go_over_the_desk(robot);
  const double band = GRIPPER_FLOOR + PLANE_PUSH_BAND;
  const auto held_by = [&](double height) { return robot.solve_pose(pose_over_the_desk(height)).held_by; };
  check(held_by(band - 0.0005).empty(), "a pose 0.5 mm inside the band is held");
  check(held_by(band - 0.002) == std::set<std::string>{"desk"}, "a pose 2 mm inside the band is not held");
  robot.stop();
}

// The gripper is 0.5 mm inside the band of the wall ahead. Of a pose below the desk, only the desk keeps the tool.
void a_side_that_a_part_is_near_does_not_hold_a_pose_that_another_side_limits() {
  std::vector<Side> sides = desk_at_the_base();
  const double gripper_radius = 0.045, wall_band = GRIPPER_FLOOR + PLANE_PUSH_BAND;
  sides.push_back({"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.45 + gripper_radius + wall_band - 0.0005,
                   0.0, -GRIPPER_FLOOR});
  Robot robot = make_bounded_robot(WorkspaceBounds(sides), InternalImpedance{}, false, 10.0);
  go_over_the_desk(robot);
  using Sides = std::set<std::string>;
  check(robot.solve_pose(pose_over_the_desk(-0.05)).held_by == Sides{"desk"}, "not only the desk holds the pose");
  check(robot.solve_pose(pose_over_the_desk(0.05, 0.05)).held_by == Sides{"front"}, "not only the wall holds the pose");
  check(robot.solve_pose(pose_over_the_desk(-0.05, 0.05)).held_by == Sides{"desk", "front"},
        "the desk and the wall do not both hold a pose past both");
  robot.stop();
}

constexpr double MARGIN = 0.05;

Vector7d joints(double q1, double q2, double q3, double q4, double q5, double q6, double q7) {
  Vector7d q;
  q << q1, q2, q3, q4, q5, q6, q7;
  return q;
}

double lowest(int joint) { return positronic_franka::FR3_JOINT_LOWER_LIMITS[static_cast<std::size_t>(joint)]; }

// An arm that stands at `start` over a desk, with a joint limit margin for its slides.
Robot make_robot_with_a_margin(const Vector7d& start, double margin = MARGIN) {
  link().reset();
  std::array<double, 7> q{};
  Eigen::Map<Vector7d>(q.data()) = start;
  link().place(q);
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, InternalImpedance{}, TIMEOUT_S, a_desk(), true,
               fr3_with_gripper(), std::nullopt, positronic_franka::MAX_REFERENCE_SHARE, margin);
}

GoalStatus end_of_move(Robot& robot, const Vector7d& target) {
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(60000)), "the move ends");
  return robot.goal().status;
}

// A move into the desk whose slide takes joint 4 to its lower limit. Its ends keep MARGIN to each limit.
Vector7d over_the_desk(double joint_4) { return joints(-0.249, 0.649, -0.430, joint_4, 0.741, 2.013, 2.382); }
Vector7d into_the_desk() { return joints(0.096, 0.064, -0.342, -2.682, 1.603, 2.224, 2.707); }

void a_slide_along_the_desk_keeps_the_joint_limit_margin() {
  for (const double margin : {0.0, MARGIN}) {
    Robot robot = make_robot_with_a_margin(over_the_desk(-2.992), margin);
    check(end_of_move(robot, into_the_desk()) == GoalStatus::BOUNDED, "the move into the desk does not end BOUNDED");
    const auto st = robot.state();
    check(st.guard.bindings == Bindings{{"desk", 1}}, "the slide is not one binding at the desk");
    const double joint_4 = (*st.committed_target)(3);
    if (margin > 0.0)
      check(joint_4 == lowest(3) + margin, "the slide takes joint 4 to " + std::to_string(joint_4) + " rad");
    else
      check(joint_4 < lowest(3) + MARGIN - 0.02, "with no margin the slide keeps joint 4 away from its limit");
    robot.stop();
  }
}

void a_target_that_meets_no_side_is_not_cut_at_the_joint_limit_margin() {
  const Vector7d at_the_margin = joints(0.3, -0.5, 0.0, lowest(3) + MARGIN, 0.0, 2.5, 0.8);
  Vector7d past = at_the_margin, inside = at_the_margin;
  past(3) = lowest(3) + 0.02;
  inside(3) = lowest(3) + 0.3;
  Robot robot = make_robot_with_a_margin(past);
  // The hold of an arm that a hand left past the margin, the way out, the margin itself, and past it again.
  for (const Vector7d& target : {past, inside, at_the_margin, past}) {
    check(end_of_move(robot, target) == GoalStatus::REACHED, "a move that meets no side does not end REACHED");
    check(*robot.state().committed_target == target, "the guard cuts a target at the joint limit margin");
  }
  check(robot.state().guard.bindings.empty(), "a target past the joint limit margin counts a binding");
  robot.stop();
}

void a_slide_that_starts_past_the_joint_limit_margin_goes_no_farther_past_it() {
  const Vector7d start = over_the_desk(lowest(3) + 0.03);
  Robot robot = make_robot_with_a_margin(start);
  check(end_of_move(robot, into_the_desk()) == GoalStatus::BOUNDED, "the move into the desk does not end BOUNDED");
  check((*robot.state().committed_target)(3) == start(3), "the slide takes joint 4 farther past the margin");
  robot.stop();
}

void a_name_that_is_no_side_of_the_bounds_is_refused_and_starts_no_move() {
  Robot robot = make_bounded_robot(a_desk());
  bool refused = false;
  try {
    robot.set_target_joints(current_q(robot), 1.0, {"ceiling"});
  } catch (const std::invalid_argument&) {
    refused = true;
  }
  check(refused && robot.goal().status == GoalStatus::NONE, "a hold at a side that the bounds do not have is taken");
}

// The pose folds the arm onto itself, inside its joint limits. The box holds nothing, so the move ends REACHED.
void each_pose_that_the_ik_holds_to_keep_the_links_apart_counts_one_binding_at_self() {
  Robot robot = make_robot();
  go_over_the_desk(robot);
  check(robot.state().guard.bindings.empty(), "a pose over the desk counts a binding");
  Vector7d folded = pose_over_the_desk(0.05);
  folded.head<3>() << 0.05, 0.0, 0.10;
  // The first solve runs out of its steps on the way to the fold, so it names no hold.
  move_to_pose(robot, folded);
  check(robot.state().guard.bindings.empty(), "a solve still on its way counts a binding");
  for (int i = 0; i < 20; ++i) {
    const GoalStatus status = move_to_pose(robot, folded);
    check(status != GoalStatus::BOUNDED, "a held move ends BOUNDED");
    check(status == GoalStatus::REACHED, "a held move ends short: " + robot.goal().reason);
  }
  check((flange_pose_at(robot.state().q) - folded).head<3>().norm() > 0.02, "the arm reaches the folded pose");
  check(robot.state().guard.bindings == Bindings{{positronic_franka::SELF_COLLISION_KEY, 20}},
        "20 held poses are not 20 bindings at self");
  robot.stop();
}

// The torque loop slows the reference near the wall, keeps it inside the floors, and brings it close to the committed
// target, where the clip stopped it.
void the_torque_loop_slows_the_reference_near_a_side_and_brings_it_to_the_committed_target() {
  Robot robot = make_bounded_robot(a_front_wall(), SoftwareImpedance{});
  const Vector7d start = current_q(robot);
  robot.set_target_joints(leaning_forward(start));
  const Vector7d committed = *robot.state().committed_target;
  // Near the floor the scale lets the reference close in at 2/s of its distance, so give it 4 s of loop time.
  std::vector<Vector7d> refs;
  check(wait_until([&] {
          refs.push_back(robot.state().q_d);
          return robot.state().time >= 4.0;
        }, milliseconds(60000)),
        "the loop does not tick for 4 s");
  const auto st = robot.state();
  const double gap = (st.q_d - committed).cwiseAbs().maxCoeff();
  check(gap < 1e-3, "the reference is " + std::to_string(gap) + " rad from the committed target after 4 s");
  check(st.guard.slowed_ticks.count("front") && st.guard.slowed_ticks.at("front") > 0,
        "the speed scale did not slow the reference at the wall");
  for (const Vector7d& ref : refs)
    check(least_to_floor_on_the_move(a_front_wall(), start, ref) >=
              -positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
          "the reference passes a floor at the wall");
  robot.stop();
}

// At a slow joint cap near the wall, the reference that takes the committed target keeps to the cap at every tick.
void near_a_side_the_torque_loop_reference_keeps_to_its_joint_cap() {
  constexpr double kCap = 0.01;
  std::array<double, 7> slow;
  slow.fill(kCap);
  link().reset();
  const Vector7d at_start = Eigen::Map<const Vector7d>(link().state().q.data());
  // A front wall where the part nearest to its floor at the start is 4 mm from it.
  const auto wall_at = [](double x) {
    return WorkspaceBounds({{"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), x, 0.0, -0.005}});
  };
  shared_kinematics::ArmModel model = fr3_with_gripper();
  model.self.pairs.clear();
  double least = std::numeric_limits<double>::infinity();
  for (const auto& row : shared_kinematics::Guard(model, wall_at(1.0).sides()).distances(at_start).planes)
    least = std::min(least, row.distance - row.floor);
  const WorkspaceBounds wall = wall_at(1.0 - least + 0.004);
  Robot robot = make_bounded_robot(wall, SoftwareImpedance(positronic_franka::DEFAULT_MAX_SPRING_TORQUE_RATE, slow));
  const Vector7d start = current_q(robot);
  Vector7d target = start;
  target(1) += 0.04;
  target(3) += 0.02;
  robot.set_target_joints(target);
  const Vector7d committed = *robot.state().committed_target;
  check(committed != target, "the wall does not stop the move");
  check((committed - start).cwiseAbs().maxCoeff() < 0.04, "the committed target is too far for the slow cap");
  std::vector<std::pair<double, Vector7d>> refs;
  const bool arrived = wait_until([&] {
    const auto st = robot.state();
    refs.emplace_back(st.time, st.q_d);
    return st.q_d == committed;
  }, milliseconds(90000));
  check(arrived, "the reference is " + std::to_string((refs.back().second - committed).cwiseAbs().maxCoeff()) +
                     " rad from the committed target after " + std::to_string(refs.back().first) + " s");
  for (std::size_t i = 1; i < refs.size(); ++i) {
    const double ticks = std::round((refs[i].first - refs[i - 1].first) * 1000.0);
    const double step = (refs[i].second - refs[i - 1].second).cwiseAbs().maxCoeff();
    check(step <= kCap * ticks * 1e-3 + 1e-12,
          "the reference moves " + std::to_string(step) + " rad in " + std::to_string(ticks) + " ticks");
  }
  robot.stop();
}

// Unconfigured, the torque loop moves the reference at its joint cap and slows nothing.
void with_no_bounds_the_torque_loop_moves_the_reference_at_its_joint_cap() {
  Robot robot = make_bounded_robot(std::nullopt, SoftwareImpedance{});
  const Vector7d start = current_q(robot);
  robot.set_target_joints(offset_on_joint_1(start, 1.0));
  check(wait_until([&] { return robot.state().time >= 0.2; }), "the loop ticks for 200 ms");
  const auto st = robot.state();
  const double speed = (st.q_d(0) - start(0)) / st.time;
  check(std::abs(speed - positronic_franka::DEFAULT_MAX_REFERENCE_SPEED[0]) < 0.01,
        "joint 1 moves at " + std::to_string(speed) + " rad/s, not its 1.5 rad/s cap");
  check(st.guard.slowed_ticks.empty() && st.guard.deepest.empty(), "the loop reports a guard");
  robot.stop();
}

// With no bounds, a tick of the loop of `mode` takes no heap memory, so it never waits on the allocator.
void check_a_tick_with_no_bounds_allocates_nothing(const positronic_franka::ControlMode& mode, const std::string& loop) {
  Robot robot = make_bounded_robot(std::nullopt, mode, false, 10.0);
  robot.set_target_joints(offset_on_joint_1(current_q(robot), 1.0));
  check(wait_until([&] { return robot.state().time > 0.0; }), "the " + loop + " loop does not tick");
  link().tick_by_hand();
  const double start_s = robot.state().time;
  const std::uint64_t before = heap_allocations.load();
  link().tick(200);
  const std::uint64_t made = heap_allocations.load() - before;
  const double ticked_s = robot.state().time - start_s;
  const GoalStatus status = robot.goal().status;
  link().tick_freely();
  robot.stop();
  check(ticked_s > 0.199, "the " + loop + " loop ticks " + std::to_string(ticked_s) + " s, not 200 ticks");
  check(status == GoalStatus::IN_FLIGHT, "the " + loop + " move ends before the ticks are counted");
  check(made == 0, "200 ticks of the " + loop + " loop make " + std::to_string(made) + " allocations");
}

void with_no_bounds_a_tick_of_the_position_loop_allocates_nothing() {
  check_a_tick_with_no_bounds_allocates_nothing(InternalImpedance{}, "position");
}

void with_no_bounds_a_tick_of_the_torque_loop_allocates_nothing() {
  check_a_tick_with_no_bounds_allocates_nothing(SoftwareImpedance{}, "torque");
}

// With a front wall, a tick of the loop of `mode` after its first takes no heap memory, on a move that slows at the
// wall and stops before it.
void check_a_tick_with_bounds_allocates_nothing(const positronic_franka::ControlMode& mode, const std::string& loop) {
  Robot robot = make_bounded_robot(a_front_wall(), mode, false, 10.0);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the start does not end");
  link().tick_by_hand();
  robot.set_target_joints(leaning_forward(start));
  link().tick(1);
  const std::uint64_t before = heap_allocations.load();
  link().tick(2000);
  const std::uint64_t made = heap_allocations.load() - before;
  const auto st = robot.state();
  link().tick_freely();
  robot.stop();
  check(st.guard.slowed_ticks.count("front") && st.guard.slowed_ticks.at("front") > 0,
        "the " + loop + " loop does not slow at the wall");
  check(made == 0, "2000 ticks of the " + loop + " loop with bounds make " + std::to_string(made) + " allocations");
}

void with_bounds_a_tick_of_the_position_loop_allocates_nothing() {
  check_a_tick_with_bounds_allocates_nothing(InternalImpedance{}, "position");
}

void with_bounds_a_tick_of_the_torque_loop_allocates_nothing() {
  check_a_tick_with_bounds_allocates_nothing(SoftwareImpedance{}, "torque");
}

// The state keeps, per side, the deepest pass of a part past its floor at the measured joints.
void the_state_keeps_the_deepest_pass_past_a_floor() {
  const WorkspaceBounds wall({{"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.30, 0.0, -0.005}});
  Robot robot = make_bounded_robot(wall);
  const Vector7d start = current_q(robot);
  shared_kinematics::ArmModel model = fr3_with_gripper();
  model.self.pairs.clear();
  double deepest = 0.0;
  for (const auto& row : shared_kinematics::Guard(model, wall.sides()).distances(start).planes)
    deepest = std::max(deepest, row.floor - row.distance);
  check(deepest > 0.01, "the start is not past the wall");
  robot.set_target_joints(start);
  check(wait_until([&] { return robot.state().guard.deepest.count("front") > 0; }), "the state keeps no pass");
  check(std::abs(robot.state().guard.deepest.at("front") - deepest) < 1e-9,
        "the deepest pass is not the pass at start");
  robot.stop();
}

// A desk 1 mm under the pad at HAND_DOWN, with a pad depth of 30 mm.
WorkspaceBounds a_desk_under_the_pad(double touch_speed = shared_kinematics::GuardParams{}.touch_speed) {
  const auto desk_at = [touch_speed](double d) {
    return WorkspaceBounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), d, 0.03, -0.005}},
                           Eigen::Matrix4d::Identity(), touch_speed);
  };
  const Vector7d hand_down = Eigen::Map<const Vector7d>(HAND_DOWN.data());
  return desk_at(0.001 - pad_height(desk_at(0.0), hand_down));
}

// HAND_DOWN with joint 4 bent so that the pad goes `depth` m past the plane of a_desk_under_the_pad().
Vector7d pad_past_the_desk(double depth) {
  const WorkspaceBounds desk = a_desk_under_the_pad();
  const Vector7d hand_down = Eigen::Map<const Vector7d>(HAND_DOWN.data());
  Vector7d bent = hand_down;
  bent(3) += 1e-4;
  const double rate = (pad_height(desk, bent) - pad_height(desk, hand_down)) / 1e-4;
  Vector7d q = hand_down;
  q(3) -= (depth + 0.001) / rate;
  const double past = -pad_height(desk, q);
  check(std::abs(past - depth) < 0.003, "the pad goes " + std::to_string(past) + " m past the desk");
  return q;
}

Robot robot_with_the_hand_down(const WorkspaceBounds& bounds, const positronic_franka::ControlMode& mode) {
  link().reset();
  link().place(HAND_DOWN);
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, TIMEOUT_S, bounds, false,
               fr3_with_pads_below_the_gripper());
}

// With no position press cap, the position loop stops the pad at the desk. The torque loop lets it go the pad depth.
void a_target_into_the_desk_stops_the_pad_at_the_plane_in_the_position_loop_only() {
  const Vector7d target = pad_past_the_desk(0.02);
  {
    Robot robot = robot_with_the_hand_down(a_desk_under_the_pad(), InternalImpedance{});
    robot.set_target_joints(target);
    const double height = pad_height(a_desk_under_the_pad(), *robot.state().committed_target);
    check(std::abs(height) < positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE,
          "in the position loop the committed pad is " + std::to_string(height) + " m over the desk");
    check(robot.state().guard.bindings.count("desk") == 1, "in the position loop the desk does not bind");
    robot.stop();
  }
  Robot robot = robot_with_the_hand_down(a_desk_under_the_pad(), SoftwareImpedance{});
  robot.set_target_joints(target);
  check(*robot.state().committed_target == target, "in the torque loop the guard cuts a target in the pad depth");
  robot.stop();
}

// The deepest pass at the desk after a position-loop move up from `start`, with the pads at a_desk_under_the_pad().
std::optional<double> deepest_desk_pass_on_a_move_up_from(const Vector7d& start) {
  link().reset();
  link().place({start(0), start(1), start(2), start(3), start(4), start(5), start(6)});
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, InternalImpedance{}, TIMEOUT_S, a_desk_under_the_pad(),
              false, fr3_with_pads_below_the_gripper());
  const Vector7d hand_down = Eigen::Map<const Vector7d>(HAND_DOWN.data());
  robot.set_target_joints(hand_down);
  check(arm_comes_to(robot, hand_down), "the arm does not move up to the hand down");
  const auto deepest = robot.state().guard.deepest;
  robot.stop();
  if (!deepest.count("desk")) return std::nullopt;
  return deepest.at("desk");
}

// With no position press cap, the position loop stops a pad at the desk, but it reports the depth past the box of the
// bounds, with its pad depth.
void the_position_loop_reports_the_depth_past_the_box_with_its_pad_depth() {
  const std::optional<double> inside = deepest_desk_pass_on_a_move_up_from(pad_past_the_desk(0.01));
  check(!inside, "a pad 10 mm in its 30 mm depth reports a pass of " + std::to_string(inside.value_or(0.0)) + " m");
  const Vector7d deep = pad_past_the_desk(0.035);
  const double past_the_depth = -pad_height(a_desk_under_the_pad(), deep) - 0.03;
  const std::optional<double> pass = deepest_desk_pass_on_a_move_up_from(deep);
  check(pass && std::abs(*pass - past_the_depth) < 1e-9,
        "a pad " + std::to_string(past_the_depth) + " m past its depth reports a pass of " +
            std::to_string(pass.value_or(0.0)) + " m");
}

// The fastest that the reference takes the pad down past the desk in the first second of a torque-loop move, m/s.
double fastest_pad_speed_past_the_desk(double touch_speed) {
  const WorkspaceBounds desk = a_desk_under_the_pad(touch_speed);
  Robot robot = robot_with_the_hand_down(desk, SoftwareImpedance{});
  robot.set_target_joints(pad_past_the_desk(0.02));
  std::vector<std::pair<double, double>> heights;
  check(wait_until([&] {
          const auto st = robot.state();
          heights.emplace_back(st.time, pad_height(desk, st.q_d));
          return st.time >= 1.0;
        }, milliseconds(60000)),
        "the loop does not tick for 1 s");
  robot.stop();
  double fastest = 0.0;
  for (std::size_t i = 1; i < heights.size(); ++i) {
    const double dt = heights[i].first - heights[i - 1].first;
    if (dt > 0.0 && heights[i].second < 0.0)
      fastest = std::max(fastest, (heights[i - 1].second - heights[i].second) / dt);
  }
  check(heights.back().second < -0.005, "the pad does not go past the desk");
  return fastest;
}

// Past the desk the torque loop takes the pad down no faster than the touch speed of the box.
void past_the_desk_the_pad_moves_at_most_at_the_touch_speed_of_the_box() {
  const double slow = fastest_pad_speed_past_the_desk(0.02);
  check(slow <= 0.02 * 1.02, "at a touch speed of 2 cm/s the pad goes down at " + std::to_string(slow) + " m/s");
  const double fast = fastest_pad_speed_past_the_desk(0.05);
  check(fast > 0.03, "at a touch speed of 5 cm/s the pad goes down at " + std::to_string(fast) + " m/s");
}

// A desk 5 mm over the pad at HAND_DOWN, with a pad depth of 30 mm and a press cap of `press_cap` N.
WorkspaceBounds a_desk_over_the_pad(double press_cap) {
  const Vector7d hand_down = Eigen::Map<const Vector7d>(HAND_DOWN.data());
  const double height = pad_height(a_desk_under_the_pad(), hand_down);
  return WorkspaceBounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), a_desk_under_the_pad().sides()[0].d -
                                                                                     height - 0.005,
                           0.03, -0.005}},
                         Eigen::Matrix4d::Identity(), shared_kinematics::GuardParams{}.touch_speed, press_cap);
}

// The press of the spring of `gains` on the pad, N, with the reference at `ref` and the arm at `q`: k (g . (q - ref)),
// with g the gradient of the pad distance to the desk and k = 1 / (g^T Kp^+ g). A stiffness under a millionth of the
// stiffest counts as none.
double spring_press(Robot& robot, const WorkspaceBounds& desk, const SoftwareImpedance& gains, const Vector7d& q,
                    const Vector7d& ref) {
  shared_kinematics::ArmModel model = fr3_with_pads_below_the_gripper();
  model.self.pairs.clear();
  Vector7d g = Vector7d::Zero();
  for (const auto& row : shared_kinematics::Guard(model, desk.sides()).distances(q).planes)
    if (row.body == "pads") g = row.gradient;
  const auto J = robot.zero_jacobian(q, gains.stiffness_point);
  const Eigen::Matrix<double, 7, 7> Kp =
      J.transpose() * Eigen::Map<const Eigen::Matrix<double, 6, 1>>(gains.kx.data()).asDiagonal() * J +
      Eigen::Matrix<double, 7, 7>(Eigen::Map<const Vector7d>(gains.kq.data()).asDiagonal());
  Eigen::CompleteOrthogonalDecomposition<Eigen::Matrix<double, 7, 7>> spring;
  spring.setThreshold(1e-6);
  spring.compute(Kp);
  const double compliance = g.dot(spring.pseudoInverse() * g);
  return compliance > 0.0 ? g.dot(q - ref) / compliance : 0.0;
}

// The arm holds the pad 5 mm past the desk, and the target is 20 mm deeper. The reference goes down until the spring
// presses the pad with the press cap, and holds there. Returns the reference pad depth at the end, m.
double reference_depth_under_the_press_cap(double press_cap, const SoftwareImpedance& gains = SoftwareImpedance{}) {
  const WorkspaceBounds desk = a_desk_over_the_pad(press_cap);
  Robot robot = robot_with_the_hand_down(desk, gains);
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  const Vector7d hand_down = Eigen::Map<const Vector7d>(HAND_DOWN.data());
  check(std::abs(pad_height(desk, hand_down) + 0.005) < 1e-9, "the pad is not 5 mm past the desk");
  robot.set_target_joints(pad_past_the_desk(0.02));
  double most = 0.0;
  check(wait_until([&] {
          const auto st = robot.state();
          most = std::max(most, spring_press(robot, desk, gains, st.q, st.q_d));
          return st.time >= 2.0;
        }, milliseconds(60000)),
        "the loop does not tick for 2 s");
  const auto st = robot.state();
  robot.stop();
  check(most <= press_cap * (1.0 + 1e-6), "the spring presses the pad with " + std::to_string(most) + " N");
  const double press = spring_press(robot, desk, gains, st.q, st.q_d);
  check(press > 0.99 * press_cap, "the spring presses the pad with " + std::to_string(press) + " N, under the cap");
  check(st.guard.pressed_ticks.count("desk") && st.guard.pressed_ticks.at("desk") > 0, "no tick counts as pressed");
  check(st.guard.peak_press.count("desk") && std::abs(st.guard.peak_press.at("desk") - press_cap) < 0.01 * press_cap,
        "the peak press is not the cap");
  const double depth = -pad_height(desk, st.q_d);
  check(depth < -pad_height(desk, *st.committed_target) - 0.002, "the reference reaches the target");
  return depth;
}

// The press cap holds the reference where the spring presses a pad past the desk with the cap.
void the_press_cap_holds_the_reference_where_the_spring_presses_the_pad_with_the_cap() {
  const double soft = reference_depth_under_the_press_cap(3.0), hard = reference_depth_under_the_press_cap(6.0);
  check(hard > soft + 0.002, "a cap of 6 N takes the reference " + std::to_string(hard) + " m deep, a cap of 3 N " +
                                 std::to_string(soft) + " m");
}

// With the joint half off, the stiffness of the law is singular along the self-motion of the arm. The cap still holds.
void the_press_cap_holds_with_cartesian_gains_only() {
  const SoftwareImpedance defaults;
  reference_depth_under_the_press_cap(6.0, SoftwareImpedance({}, {}, defaults.kx, defaults.kxd));
}

// fr3_with_pads_below_the_gripper() with the origin of link 5 moved 5 mm along its y, as a model a little off the arm.
shared_kinematics::ArmModel an_fr3_model_off_by_5_mm() {
  shared_kinematics::ArmModel model = fr3_with_pads_below_the_gripper();
  std::vector<shared_kinematics::Link> links = model.chain.links();
  links.at(5).origin.translation() += Eigen::Vector3d(0.0, 0.005, 0.0);
  model.chain = shared_kinematics::Chain(links);
  return model;
}

// With the joint half off and a model a little off the arm, the pad gradient of the guard has a part along the
// self-motion, where the law has no stiffness. The spring presses the pad with the cap and no more.
void the_press_cap_holds_with_cartesian_gains_only_and_a_model_off_the_arm() {
  const double press_cap = 6.0;
  const WorkspaceBounds desk = a_desk_over_the_pad(press_cap);
  const SoftwareImpedance defaults;
  const SoftwareImpedance cartesian({}, {}, defaults.kx, defaults.kxd);
  link().reset();
  link().place(HAND_DOWN);
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, cartesian, TIMEOUT_S, desk, false,
              an_fr3_model_off_by_5_mm());
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  robot.set_target_joints(pad_past_the_desk(0.02));
  double most = 0.0;
  check(wait_until([&] {
          const auto st = robot.state();
          most = std::max(most, spring_press(robot, desk, cartesian, st.q, st.q_d));
          return st.time >= 2.0;
        }, milliseconds(60000)),
        "the loop does not tick for 2 s");
  const auto st = robot.state();
  robot.stop();
  check(most <= 1.1 * press_cap, "the spring presses the pad with " + std::to_string(most) + " N");
  check(st.guard.peak_press.count("desk") && std::abs(st.guard.peak_press.at("desk") - press_cap) < 0.01 * press_cap,
        "the peak press is not the cap");
}

// Moves joint 1 under software impedance with the tool point capped at `max_tool_point_speed` m/s, and returns
// the joint 1 reference speed, rad/s, over the first 200 ms or more.
double joint_1_reference_speed_under_tool_point_cap(double max_tool_point_speed) {
  link().reset();
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0,
              SoftwareImpedance(positronic_franka::DEFAULT_MAX_SPRING_TORQUE_RATE,
                                positronic_franka::DEFAULT_MAX_REFERENCE_SPEED,
                                positronic_franka::DEFAULT_STIFFNESS_POINT, max_tool_point_speed,
                                positronic_franka::DEFAULT_TOOL_POINT),
              TIMEOUT_S);
  const Vector7d start = current_q(robot);
  robot.set_target_joints(offset_on_joint_1(start, 1.0));
  check(wait_until([&] { return robot.state().time >= 0.2; }), "the loop ticks for 200 ms");
  const auto st = robot.state();
  robot.stop();
  return (st.q_d(0) - start(0)) / st.time;
}

Vector7d sample_joints() {
  Vector7d q;
  q << 0.3, -0.5, 0.2, -2.0, 0.4, 1.9, -0.6;
  return q;
}

void the_fake_fr3_kinematics_give_the_fr3_flange_and_its_zero_jacobian() {
  Robot robot = make_robot();
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  const Vector7d q = sample_joints();
  const Eigen::Isometry3d flange = positronic_franka::fr3_link_frames(q)[8];
  const Vector7d pose = robot.forward_kinematics(q);
  check((pose.head<3>() - flange.translation()).norm() < 1e-12, "the fake flange position is the FR3 flange");
  const Eigen::Quaterniond turn(pose(3), pose(4), pose(5), pose(6));
  check(turn.angularDistance(Eigen::Quaterniond(flange.linear())) < 1e-9, "the fake flange turn is the FR3 flange");
  const auto J = robot.zero_jacobian(q, positronic_franka::DEFAULT_STIFFNESS_POINT);
  constexpr double h = 1e-6;
  for (int i = 0; i < 7; ++i) {
    Vector7d dq = Vector7d::Zero();
    dq(i) = h;
    const Eigen::Vector3d slope =
        (robot.forward_kinematics(q + dq).head<3>() - robot.forward_kinematics(q - dq).head<3>()) / (2 * h);
    check((J.block<3, 1>(0, i) - slope).norm() < 1e-6,
          "joint " + std::to_string(i + 1) + " moves the flange as J says");
  }
  const auto st = robot.state();
  check((st.flange_pose.head<3>() - positronic_franka::fr3_link_frames(st.q)[8].translation()).norm() < 1e-12,
        "the state flange is the FR3 flange at the measured joints");
}

void a_reset_gives_the_fake_its_constant_jacobian_again() {
  make_robot();
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  Robot robot = make_robot();
  const auto J = robot.zero_jacobian(sample_joints(), positronic_franka::DEFAULT_STIFFNESS_POINT);
  positronic_franka::SpatialJacobian constant = positronic_franka::SpatialJacobian::Zero();
  constant(0, 0) = franka::Model::JOINT_1_LEVER_ARM_M;
  check(J == constant, "joint 1 moves every frame 0.5 m/rad along x, and nothing else moves");
}

void the_tool_point_cap_slows_a_reference_that_would_move_the_tool_faster() {
  // Joint 1 at its 1.5 rad/s cap moves the fake's tool at 0.75 m/s; a 0.7 m/s cap holds joint 1 at 1.4 rad/s.
  const double speed = joint_1_reference_speed_under_tool_point_cap(0.7);
  check(std::abs(speed - 0.7 / franka::Model::JOINT_1_LEVER_ARM_M) < 0.01,
        "joint 1 moves at " + std::to_string(speed) + " rad/s, not 1.4");
}

void a_tool_point_cap_above_the_joint_cap_leaves_the_joint_cap_in_charge() {
  const double speed = joint_1_reference_speed_under_tool_point_cap(1.0);
  check(std::abs(speed - positronic_franka::DEFAULT_MAX_REFERENCE_SPEED[0]) < 0.01,
        "joint 1 moves at " + std::to_string(speed) + " rad/s, not its 1.5 rad/s cap");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_default_control_link_timeout_is_10_s", the_default_control_link_timeout_is_10_s},
      {"a_bad_control_link_timeout_is_refused", a_bad_control_link_timeout_is_refused},
      {"a_ticking_loop_reports_no_error_and_stops", a_ticking_loop_reports_no_error_and_stops},
      {"a_stalled_loop_reports_the_lost_link_and_aborts_the_move",
       a_stalled_loop_reports_the_lost_link_and_aborts_the_move},
      {"a_stop_of_a_stalled_loop_raises_without_joining", a_stop_of_a_stalled_loop_raises_without_joining},
      {"a_loop_that_resumes_after_goal_reported_the_stall_brakes",
       a_loop_that_resumes_after_goal_reported_the_stall_brakes},
      {"a_loop_that_resumes_after_state_reported_the_stall_brakes",
       a_loop_that_resumes_after_state_reported_the_stall_brakes},
      {"a_longer_timeout_does_not_flag_a_shorter_stall", a_longer_timeout_does_not_flag_a_shorter_stall},
      {"a_loop_with_no_state_after_a_tick_reports_an_error_and_keeps_the_move",
       a_loop_with_no_state_after_a_tick_reports_an_error_and_keeps_the_move},
      {"a_loop_that_waits_for_its_first_tick_reports_no_error", a_loop_that_waits_for_its_first_tick_reports_no_error},
      {"a_repeated_target_after_arrival_is_reached_again", a_repeated_target_after_arrival_is_reached_again},
      {"after_the_torque_loop_the_position_loop_starts_only_with_the_arm_at_rest",
       after_the_torque_loop_the_position_loop_starts_only_with_the_arm_at_rest},
      {"an_arm_slower_than_the_rest_tolerance_gets_the_position_loop_at_once",
       an_arm_slower_than_the_rest_tolerance_gets_the_position_loop_at_once},
      {"a_position_move_is_taken_after_a_torque_stop_that_reads_the_arm_slow_for_one_tick",
       a_position_move_is_taken_after_a_torque_stop_that_reads_the_arm_slow_for_one_tick},
      {"a_position_move_is_taken_when_the_arm_moves_after_the_torque_loop_ended",
       a_position_move_is_taken_when_the_arm_moves_after_the_torque_loop_ended},
      {"a_position_move_while_the_arm_moves_aborts_with_no_reflex",
       a_position_move_while_the_arm_moves_aborts_with_no_reflex},
      {"a_read_that_fails_while_a_position_move_waits_for_rest_aborts_the_move",
       a_read_that_fails_while_a_position_move_waits_for_rest_aborts_the_move},
      {"the_position_loop_runs_under_the_libfranka_rate_limiter",
       the_position_loop_runs_under_the_libfranka_rate_limiter},
      {"a_state_read_carries_the_mode_of_the_arm", a_state_read_carries_the_mode_of_the_arm},
      {"a_state_read_during_a_move_carries_the_mode_of_the_control_tick",
       a_state_read_during_a_move_carries_the_mode_of_the_control_tick},
      {"a_state_read_after_a_recovery_carries_the_mode_that_the_recovery_left",
       a_state_read_after_a_recovery_carries_the_mode_that_the_recovery_left},
      {"the_record_summary_gives_the_span_the_last_joints_and_each_peak_with_its_joint_and_time",
       the_record_summary_gives_the_span_the_last_joints_and_each_peak_with_its_joint_and_time},
      {"only_a_control_exception_with_a_record_writes_a_record_line",
       only_a_control_exception_with_a_record_writes_a_record_line},
      {"a_reflex_during_a_position_move_writes_its_record", a_reflex_during_a_position_move_writes_its_record},
      {"a_reflex_during_a_torque_move_writes_its_record", a_reflex_during_a_torque_move_writes_its_record},
      {"the_fake_fr3_kinematics_give_the_fr3_flange_and_its_zero_jacobian",
       the_fake_fr3_kinematics_give_the_fr3_flange_and_its_zero_jacobian},
      {"a_reset_gives_the_fake_its_constant_jacobian_again", a_reset_gives_the_fake_its_constant_jacobian_again},
      {"with_no_bounds_the_state_reports_no_guard_and_the_target_as_commanded",
       with_no_bounds_the_state_reports_no_guard_and_the_target_as_commanded},
      {"bounds_given_at_the_start_are_in_force", bounds_given_at_the_start_are_in_force},
      {"bounds_need_an_arm_model_with_bounded_parts", bounds_need_an_arm_model_with_bounded_parts},
      {"bounds_change_at_rest_and_go_with_none", bounds_change_at_rest_and_go_with_none},
      {"a_bounds_change_during_a_move_is_refused", a_bounds_change_during_a_move_is_refused},
      {"a_bounds_change_while_a_hand_moves_the_arm_is_refused", a_bounds_change_while_a_hand_moves_the_arm_is_refused},
      {"with_no_clip_a_joint_target_into_the_arm_is_reached_as_commanded",
       with_no_clip_a_joint_target_into_the_arm_is_reached_as_commanded},
      {"the_clip_stops_a_joint_target_at_the_self_collision_floor_and_the_move_ends_bounded",
       the_clip_stops_a_joint_target_at_the_self_collision_floor_and_the_move_ends_bounded},
      {"under_software_impedance_a_move_from_a_reference_that_moved_since_the_clip_is_checked_again",
       under_software_impedance_a_move_from_a_reference_that_moved_since_the_clip_is_checked_again},
      {"a_clear_joint_target_under_the_clip_is_reached", a_clear_joint_target_under_the_clip_is_reached},
      {"under_software_impedance_the_reference_stops_at_the_committed_target",
       under_software_impedance_the_reference_stops_at_the_committed_target},
      {"a_joint_target_past_a_side_stops_at_the_side_and_the_move_ends_bounded",
       a_joint_target_past_a_side_stops_at_the_side_and_the_move_ends_bounded},
      {"a_retarget_whose_plan_brings_two_links_too_close_brakes_and_ends_bounded",
       a_retarget_whose_plan_brings_two_links_too_close_brakes_and_ends_bounded},
      {"a_retarget_toward_a_side_slows_and_stays_inside", a_retarget_toward_a_side_slows_and_stays_inside},
      {"after_the_bounds_go_a_move_plays_at_full_speed", after_the_bounds_go_a_move_plays_at_full_speed},
      {"a_target_at_each_tick_still_slows_near_a_side", a_target_at_each_tick_still_slows_near_a_side},
      {"after_a_box_change_no_tick_counts_at_a_side_of_the_old_box",
       after_a_box_change_no_tick_counts_at_a_side_of_the_old_box},
      {"with_bounds_and_no_clip_a_joint_target_is_not_checked_for_self_collision",
       with_bounds_and_no_clip_a_joint_target_is_not_checked_for_self_collision},
      {"with_no_bounds_the_ik_is_the_ik_of_the_fr3_self_pairs", with_no_bounds_the_ik_is_the_ik_of_the_fr3_self_pairs},
      {"the_ik_keeps_the_parts_inside_the_wall_and_moves_toward_the_target",
       the_ik_keeps_the_parts_inside_the_wall_and_moves_toward_the_target},
      {"each_pose_that_the_ik_holds_at_a_side_counts_one_binding_there_and_ends_bounded",
       each_pose_that_the_ik_holds_at_a_side_counts_one_binding_there_and_ends_bounded},
      {"each_target_of_a_stream_faster_than_the_loop_counts_its_own_binding",
       each_target_of_a_stream_faster_than_the_loop_counts_its_own_binding},
      {"a_target_sent_again_after_a_stop_and_a_recovery_counts_again",
       a_target_sent_again_after_a_stop_and_a_recovery_counts_again},
      {"a_target_that_the_ik_and_the_clip_hold_at_one_side_counts_one_binding",
       a_target_that_the_ik_and_the_clip_hold_at_one_side_counts_one_binding},
      {"a_pose_out_of_reach_that_no_side_limits_counts_no_binding",
       a_pose_out_of_reach_that_no_side_limits_counts_no_binding},
      {"only_a_side_that_keeps_the_tool_more_than_1_mm_short_holds_the_ik",
       only_a_side_that_keeps_the_tool_more_than_1_mm_short_holds_the_ik},
      {"a_side_that_a_part_is_near_does_not_hold_a_pose_that_another_side_limits",
       a_side_that_a_part_is_near_does_not_hold_a_pose_that_another_side_limits},
      {"a_slide_along_the_desk_keeps_the_joint_limit_margin", a_slide_along_the_desk_keeps_the_joint_limit_margin},
      {"a_target_that_meets_no_side_is_not_cut_at_the_joint_limit_margin",
       a_target_that_meets_no_side_is_not_cut_at_the_joint_limit_margin},
      {"a_slide_that_starts_past_the_joint_limit_margin_goes_no_farther_past_it",
       a_slide_that_starts_past_the_joint_limit_margin_goes_no_farther_past_it},
      {"a_name_that_is_no_side_of_the_bounds_is_refused_and_starts_no_move",
       a_name_that_is_no_side_of_the_bounds_is_refused_and_starts_no_move},
      {"each_pose_that_the_ik_holds_to_keep_the_links_apart_counts_one_binding_at_self",
       each_pose_that_the_ik_holds_to_keep_the_links_apart_counts_one_binding_at_self},
      {"the_torque_loop_slows_the_reference_near_a_side_and_brings_it_to_the_committed_target",
       the_torque_loop_slows_the_reference_near_a_side_and_brings_it_to_the_committed_target},
      {"near_a_side_the_torque_loop_reference_keeps_to_its_joint_cap",
       near_a_side_the_torque_loop_reference_keeps_to_its_joint_cap},
      {"with_no_bounds_the_torque_loop_moves_the_reference_at_its_joint_cap",
       with_no_bounds_the_torque_loop_moves_the_reference_at_its_joint_cap},
      {"with_no_bounds_a_tick_of_the_position_loop_allocates_nothing",
       with_no_bounds_a_tick_of_the_position_loop_allocates_nothing},
      {"with_no_bounds_a_tick_of_the_torque_loop_allocates_nothing",
       with_no_bounds_a_tick_of_the_torque_loop_allocates_nothing},
      {"with_bounds_a_tick_of_the_position_loop_allocates_nothing",
       with_bounds_a_tick_of_the_position_loop_allocates_nothing},
      {"with_bounds_a_tick_of_the_torque_loop_allocates_nothing",
       with_bounds_a_tick_of_the_torque_loop_allocates_nothing},
      {"the_state_keeps_the_deepest_pass_past_a_floor", the_state_keeps_the_deepest_pass_past_a_floor},
      {"a_target_into_the_desk_stops_the_pad_at_the_plane_in_the_position_loop_only",
       a_target_into_the_desk_stops_the_pad_at_the_plane_in_the_position_loop_only},
      {"the_position_loop_reports_the_depth_past_the_box_with_its_pad_depth",
       the_position_loop_reports_the_depth_past_the_box_with_its_pad_depth},
      {"past_the_desk_the_pad_moves_at_most_at_the_touch_speed_of_the_box",
       past_the_desk_the_pad_moves_at_most_at_the_touch_speed_of_the_box},
      {"the_press_cap_holds_the_reference_where_the_spring_presses_the_pad_with_the_cap",
       the_press_cap_holds_the_reference_where_the_spring_presses_the_pad_with_the_cap},
      {"the_press_cap_holds_with_cartesian_gains_only", the_press_cap_holds_with_cartesian_gains_only},
      {"the_press_cap_holds_with_cartesian_gains_only_and_a_model_off_the_arm",
       the_press_cap_holds_with_cartesian_gains_only_and_a_model_off_the_arm},
      {"the_tool_point_cap_slows_a_reference_that_would_move_the_tool_faster",
       the_tool_point_cap_slows_a_reference_that_would_move_the_tool_faster},
      {"a_tool_point_cap_above_the_joint_cap_leaves_the_joint_cap_in_charge",
       a_tool_point_cap_above_the_joint_cap_leaves_the_joint_cap_in_charge},
      {"only_a_tick_that_is_slow_in_each_round_is_over_the_budget",
       only_a_tick_that_is_slow_in_each_round_is_over_the_budget},
      {"a_teleop_stream_under_the_box_and_the_clip_keeps_each_tick_in_its_budget",
       a_teleop_stream_under_the_box_and_the_clip_keeps_each_tick_in_its_budget},
      {"a_teleop_stream_under_the_box_and_the_clip_allocates_nothing_after_the_first_tick",
       a_teleop_stream_under_the_box_and_the_clip_allocates_nothing_after_the_first_tick},
  };
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      std::cout << "FAIL " << name << ": " << f.what << "\n";
      ++failed;
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
