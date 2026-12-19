// Checks the torque loop reference of Robot in robot.hpp near the joint limits, on the fake libfranka in
// tests/fake_franka. The robot-control-link job of .github/workflows/tests.yaml builds it.

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "control_thread_heap.hpp"
#include "fr3_speed_limits.hpp"
#include "robot.hpp"

namespace {

namespace sk = shared_kinematics;
using positronic_franka::FR3_JOINT_LOWER_LIMITS;
using positronic_franka::FR3_JOINT_UPPER_LIMITS;
using positronic_franka::GoalStatus;
using positronic_franka::InternalImpedance;
using positronic_franka::Robot;
using positronic_franka::SoftwareImpedance;
using positronic_franka::Vector7d;
using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

franka::fake::Link& link() { return franka::fake::link(); }

bool wait_until(const std::function<bool()>& done, milliseconds limit = milliseconds(3000)) {
  const auto give_up = Clock::now() + limit;
  while (Clock::now() < give_up) {
    if (done()) return true;
    std::this_thread::sleep_for(milliseconds(5));
  }
  return done();
}

// Starts the loop of `robot` with a hold at its joints, then ticks the fake by hand.
void hold_then_tick_by_hand(Robot& robot) {
  robot.set_target_joints(robot.state().q);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the start is not reached");
  link().tick_by_hand();
}

// Ticks the hand-ticked fake until `done`, at most `ticks` times.
bool tick_until(const std::function<bool()>& done, int ticks) {
  for (int i = 0; i < ticks && !done(); ++i) link().tick(1);
  return done();
}

// A Robot under SoftwareImpedance on the FR3 at the joints `q`, with `limits` and the self-collision clip when
// `clip_self`.
Robot make_robot(const std::array<double, 7>& q, std::optional<sk::JointSpeedLimits> limits = fr3_speed_limits(),
                 bool clip_self = false, const positronic_franka::ControlMode& mode = SoftwareImpedance{}) {
  link().reset();
  link().place(q);
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, 10.0, std::nullopt, clip_self, std::nullopt,
               std::move(limits));
}

// Each joint in the middle of its range, and joint 1 `rest` rad inside its upper limit.
std::array<double, 7> joint_1_near_its_upper_limit(double rest) {
  std::array<double, 7> q{};
  for (std::size_t j = 0; j < 7; ++j) q[j] = 0.5 * (FR3_JOINT_LOWER_LIMITS[j] + FR3_JOINT_UPPER_LIMITS[j]);
  q[0] = FR3_JOINT_UPPER_LIMITS[0] - rest;
  return q;
}

Vector7d vector(const std::array<double, 7>& q) { return Eigen::Map<const Vector7d>(q.data()); }

// The goal range of the torque loop reference on the fake, whose robot curve is the FR3 table.
sk::RateLimiter reference_limiter() {
  const sk::ArmModel model = positronic_franka::fr3_arm_model();
  const Eigen::VectorXd speed = Eigen::Map<const Vector7d>(SoftwareImpedance{}.max_reference_speed.data());
  return sk::RateLimiter(sk::within_share(
      positronic_franka::reference_base(speed, model.chain.lower_limits(), model.chain.upper_limits()),
      fr3_speed_limits(), positronic_franka::MAX_REFERENCE_SHARE));
}

std::string text(const Vector7d& q) {
  std::ostringstream out;
  out.precision(17);
  out << q.transpose();
  return out.str();
}

// The hold after a missed goal sends the measured joints, here with joint 1 inside its goal band. The loop clamps the
// target to the goal edge, the reference lands there, the move ends BOUNDED, and the clamped target is the committed
// target, from which a joint delta starts.
void a_hold_target_in_the_goal_band_lands_at_the_goal_edge_and_ends_bounded() {
  Robot robot = make_robot(joint_1_near_its_upper_limit(0.030));
  Vector7d target = vector(joint_1_near_its_upper_limit(0.003));
  robot.set_target_joints(target);
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }), "the move does not end");
  const positronic_franka::State st = robot.state();
  robot.stop();
  Vector7d clamped = target;
  clamped(0) = reference_limiter().goal_upper()(0);
  check(robot.goal().status == GoalStatus::BOUNDED, "the move does not end BOUNDED");
  check(st.q_d == clamped, "the reference rests at " + text(st.q_d) + ", not at the goal edge " + text(clamped));
  check(st.committed_target && *st.committed_target == clamped, "the committed target is not the clamped target");
  check(st.reference_band_clamps == (std::array<std::uint64_t, 7>{1, 0, 0, 0, 0, 0, 0}),
        "the state does not count one band clamp of joint 1");
}

// A loop that starts with joint 1 in its goal band keeps it there: a hold at the reference rests at once.
void a_joint_in_the_goal_band_at_the_start_keeps_its_place_and_a_hold_is_reached() {
  const std::array<double, 7> start = joint_1_near_its_upper_limit(0.003);
  Robot robot = make_robot(start);
  robot.set_target_joints(vector(start));
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the start is not reached");
  robot.set_target_joints(robot.state().q_d);
  check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the hold at the reference");
  const positronic_franka::State st = robot.state();
  robot.stop();
  check(st.q_d == vector(start), "the reference moves to " + text(st.q_d));
  check(st.reference_band_clamps == std::array<std::uint64_t, 7>{}, "a hold in the band counts a band clamp");
}

// Toward a limit the range brake slows the reference, and the state counts the ticks it did.
void near_a_limit_the_state_counts_the_braked_ticks_of_the_joint() {
  Robot robot = make_robot(joint_1_near_its_upper_limit(0.3));
  hold_then_tick_by_hand(robot);
  robot.set_target_joints(vector(joint_1_near_its_upper_limit(0.0)));
  const double edge = reference_limiter().goal_upper()(0);
  check(tick_until([&] { return robot.state().q_d(0) == edge; }, 2000), "the reference does not land on the goal edge");
  const positronic_franka::State st = robot.state();
  link().tick_freely();
  robot.stop();
  check(st.reference_braked_ticks[0] > 10, "joint 1 counts " + std::to_string(st.reference_braked_ticks[0]) +
                                               " braked ticks");
  for (int j = 1; j < 7; ++j) check(st.reference_braked_ticks[j] == 0, "a joint that does not move counts a brake");
}

// A gains change during a move installs the speed cap of the new mode in the running loop.
void a_gains_change_during_a_move_moves_the_reference_at_the_new_cap() {
  Robot robot = make_robot(joint_1_near_its_upper_limit(1.0));
  hold_then_tick_by_hand(robot);
  robot.set_target_joints(vector(joint_1_near_its_upper_limit(1.5)));
  link().tick(20);
  SoftwareImpedance slower;
  slower.max_reference_speed.fill(0.5);
  robot.set_control_mode(slower);
  link().tick(2);
  const double before = robot.state().q_d(0);
  link().tick(100);
  const double moved = before - robot.state().q_d(0);
  link().tick_freely();
  robot.stop();
  check(std::abs(moved - 0.05) < 1e-9, "joint 1 moves " + std::to_string(moved) + " rad in 100 ticks at 0.5 rad/s");
}

// With no joint speed limits the torque loop runs with no range brake and warns once. A target past the joint range
// clamps to the range, and the move ends BOUNDED.
void with_no_joint_speed_limits_the_loop_warns_once_and_a_target_past_the_range_ends_bounded() {
  std::ostringstream err;
  std::streambuf* const cerr = std::cerr.rdbuf(err.rdbuf());
  positronic_franka::State st;
  GoalStatus status = GoalStatus::NONE;
  {
    Robot robot = make_robot(joint_1_near_its_upper_limit(0.02), std::nullopt);
    SoftwareImpedance other;
    other.max_reference_speed.fill(1.0);
    robot.set_control_mode(other);
    Vector7d target = vector(joint_1_near_its_upper_limit(-0.02));
    robot.set_target_joints(target);
    wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; });
    status = robot.goal().status;
    st = robot.state();
    robot.stop();
  }
  std::cerr.rdbuf(cerr);
  std::size_t warnings = 0;
  for (std::size_t at = err.str().find("joint_speed_limits"); at != std::string::npos;
       at = err.str().find("joint_speed_limits", at + 1))
    ++warnings;
  check(warnings == 1, std::to_string(warnings) + " warnings name joint_speed_limits:\n" + err.str());
  check(status == GoalStatus::BOUNDED, "the move past the range does not end BOUNDED");
  check(st.q_d(0) == FR3_JOINT_UPPER_LIMITS[0], "joint 1 rests at " + std::to_string(st.q_d(0)) + ", not its limit");
  check(st.committed_target && *st.committed_target == st.q_d, "the committed target is not the clamped target");
}

// The travel time of a mode that is not in force: its speed cap far from the limits, and longer under the brake.
void the_travel_time_of_a_mode_not_in_force_takes_its_speed_cap_and_the_range_brake() {
  const std::array<double, 7> start = joint_1_near_its_upper_limit(1.5);
  Robot robot = make_robot(start, fr3_speed_limits(), false, InternalImpedance{});
  const Vector7d from = vector(start);
  Vector7d away = from;
  away(0) -= 0.3;
  SoftwareImpedance slower;
  slower.max_reference_speed.fill(1.0);
  const double fast_s = robot.reference_travel_s(from, away, SoftwareImpedance{});
  const double slow_s = robot.reference_travel_s(from, away, slower);
  check(std::abs(fast_s - 0.2) < 1.5e-3 && std::abs(slow_s - 0.3) < 1.5e-3,
        "0.3 rad takes " + std::to_string(fast_s) + " s at 1.5 rad/s and " + std::to_string(slow_s) + " s at 1 rad/s");
  Vector7d to_the_limit = from;
  to_the_limit(0) = FR3_JOINT_UPPER_LIMITS[0];
  const double braked_s = robot.reference_travel_s(from, to_the_limit, SoftwareImpedance{});
  const sk::RateLimiter limiter = reference_limiter();
  const Eigen::VectorXd rest = Eigen::VectorXd::Zero(7);
  const double expected_s = limiter.travel_time(from, rest, to_the_limit, 1e-3, 60.0, false);
  check(braked_s == expected_s, "the travel to the limit takes " + std::to_string(braked_s) + " s, not " +
                                    std::to_string(expected_s) + " s");
  check(braked_s > (limiter.goal_upper()(0) - from(0)) / 1.5 + 0.1, "the brake adds less than 0.1 s");
  check(std::holds_alternative<InternalImpedance>(robot.control_mode()), "the query changes the mode");
  check(link().robot_model_reads() == 0, "the query reads the robot model");
}

// A torque loop with the self-collision clip, toward a limit: a band clamp starts its first line check, the move
// ends BOUNDED, a gains change reaches the loop, and a move ends at its deadline. In all of it the control thread
// takes no heap memory and frees none.
void toward_a_limit_the_control_thread_takes_no_heap_memory_and_frees_none() {
  const std::array<double, 7> start = joint_1_near_its_upper_limit(0.030);
  Robot robot = make_robot(start, fr3_speed_limits(), true);
  hold_then_tick_by_hand(robot);
  std::uint64_t made = 0, freed = 0;
  GoalStatus band_end = GoalStatus::NONE;
  positronic_franka::Goal deadline_end;
  std::uint64_t braked = 0;
  {
    const NotCounted caller;
    const std::uint64_t made_before = heap_allocations.load(), freed_before = heap_frees.load();
    robot.set_target_joints(vector(joint_1_near_its_upper_limit(0.003)));
    tick_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, 2000);
    band_end = robot.goal().status;
    braked = robot.state().reference_braked_ticks[0];
    robot.set_target_joints(vector(joint_1_near_its_upper_limit(0.6)), 0.1);
    link().tick(20);
    SoftwareImpedance slower;
    slower.max_reference_speed.fill(1.0);
    robot.set_control_mode(slower);
    tick_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, 500);
    deadline_end = robot.goal();
    made = heap_allocations.load() - made_before;
    freed = heap_frees.load() - freed_before;
  }
  link().tick_freely();
  robot.stop();
  check(band_end == GoalStatus::BOUNDED, "the move into the band does not end BOUNDED");
  check(braked > 0, "the move into the band brakes no tick");
  check(deadline_end.status == GoalStatus::ABORTED &&
            deadline_end.reason == "the arm did not reach the target within the deadline",
        "the move away does not end at its deadline: " + deadline_end.reason);
  check(made == 0 && freed == 0, "the control thread makes " + std::to_string(made) + " allocations and " +
                                     std::to_string(freed) + " frees");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"a_hold_target_in_the_goal_band_lands_at_the_goal_edge_and_ends_bounded",
       a_hold_target_in_the_goal_band_lands_at_the_goal_edge_and_ends_bounded},
      {"a_joint_in_the_goal_band_at_the_start_keeps_its_place_and_a_hold_is_reached",
       a_joint_in_the_goal_band_at_the_start_keeps_its_place_and_a_hold_is_reached},
      {"near_a_limit_the_state_counts_the_braked_ticks_of_the_joint",
       near_a_limit_the_state_counts_the_braked_ticks_of_the_joint},
      {"a_gains_change_during_a_move_moves_the_reference_at_the_new_cap",
       a_gains_change_during_a_move_moves_the_reference_at_the_new_cap},
      {"with_no_joint_speed_limits_the_loop_warns_once_and_a_target_past_the_range_ends_bounded",
       with_no_joint_speed_limits_the_loop_warns_once_and_a_target_past_the_range_ends_bounded},
      {"the_travel_time_of_a_mode_not_in_force_takes_its_speed_cap_and_the_range_brake",
       the_travel_time_of_a_mode_not_in_force_takes_its_speed_cap_and_the_range_brake},
      {"toward_a_limit_the_control_thread_takes_no_heap_memory_and_frees_none",
       toward_a_limit_the_control_thread_takes_no_heap_memory_and_frees_none},
  };
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      std::cout << "FAIL " << name << ": " << f.what << "\n";
      ++failed;
    } catch (const std::exception& e) {
      std::cout << "FAIL " << name << ": " << e.what() << "\n";
      ++failed;
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
