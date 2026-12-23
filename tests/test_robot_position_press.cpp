// Checks how hard the position loop of Robot in robot.hpp presses a pad on a desk, on the fake libfranka in
// tests/fake_franka. The robot-control-link job of .github/workflows/tests.yaml builds it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "control_thread_heap.hpp"
#include "joint_margin.hpp"
#include "pads_below_the_gripper.hpp"
#include "robot.hpp"

namespace {

using franka::fake::Desk;
using positronic_franka::GoalStatus;
using positronic_franka::InternalImpedance;
using positronic_franka::Robot;
using positronic_franka::SideKind;
using positronic_franka::Vector7d;
using positronic_franka::WorkspaceBounds;
using std::chrono::milliseconds;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

franka::fake::Link& link() { return franka::fake::link(); }

constexpr double CAP = 10.0;
constexpr double TOUCH_SPEED = 0.02;
// The dynamics factor of a rig.
constexpr double DYNAMICS_FACTOR = 0.2;
// The least of the libfranka collision thresholds on a force that a rig sets, N.
constexpr double COLLISION_LIMIT = 20.0;
// The height of the pad over the side at HAND_DOWN, m: over the zone of the limit.
constexpr double START_HEIGHT = 0.035;
// How far a finger pulls its tip up when the gripper opens, m.
constexpr double FINGER_LIFT = 0.020;

Vector7d hand_down() { return Eigen::Map<const Vector7d>(HAND_DOWN.data()); }

// The height of the desk side in the base frame, m.
double side_height() {
  const WorkspaceBounds at_0({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.0, 0.03, -0.005}});
  return pad_height(at_0, hand_down()) - START_HEIGHT;
}

WorkspaceBounds desk_bounds(std::optional<double> position_press_cap = CAP) {
  return WorkspaceBounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), -side_height(), 0.03, -0.005}},
                         Eigen::Matrix4d::Identity(), TOUCH_SPEED, positronic_franka::DEFAULT_PRESS_CAP,
                         position_press_cap);
}

// desk_bounds() in a rig frame in which the arm base stands at `base`.
WorkspaceBounds desk_bounds_from(const Eigen::Isometry3d& base) {
  const Eigen::Vector3d up = base.linear().col(2);
  return WorkspaceBounds(
      {{"desk", SideKind::kSurface, up, -side_height() - up.dot(base.translation()), 0.03, -0.005}}, base.matrix(),
      TOUCH_SPEED, positronic_franka::DEFAULT_PRESS_CAP, CAP);
}

// `from` with the hand moved by `offset`, m, and not turned. With an `elbow`, rad, joint 3 stays that far from `from`,
// and turns the elbow aside.
Vector7d hand_moved_by(const Eigen::Vector3d& offset, const Vector7d& from = hand_down(), double elbow = 0.0) {
  Vector7d q = from;
  const auto flange = [](const Vector7d& at) {
    std::array<double, 7> joints;
    Eigen::Map<Vector7d>(joints.data()) = at;
    return franka::fake::fr3_flange(joints);
  };
  const Eigen::Matrix4d start = Eigen::Map<const Eigen::Matrix4d>(flange(q).pose.data());
  q(2) += elbow;
  for (int i = 0; i < 20; ++i) {
    const auto now = flange(q);
    const Eigen::Map<const Eigen::Matrix4d> T(now.pose.data());
    Eigen::Matrix<double, 6, 7> J = Eigen::Map<const Eigen::Matrix<double, 6, 7>>(now.zero_jacobian.data());
    if (elbow != 0.0) J.col(2).setZero();
    Eigen::Matrix<double, 6, 1> step;
    step.head<3>() = start.block<3, 1>(0, 3) + offset - T.block<3, 1>(0, 3);
    const Eigen::AngleAxisd turn(Eigen::Matrix3d(start.block<3, 3>(0, 0) * T.block<3, 3>(0, 0).transpose()));
    step.tail<3>() = turn.angle() * turn.axis();
    q += J.transpose() * (J * J.transpose()).ldlt().solve(step);
  }
  return q;
}

// The hand moved so that the pad is `height` m over the side, and `aside` m to the side.
Vector7d pad_at(double height, double aside = 0.0) {
  return hand_moved_by({0.0, aside, height - START_HEIGHT});
}

// A desk whose top is `over_the_side` m over the desk side.
Desk desk_at(double over_the_side, double stiffness = 1e5) {
  Desk desk;
  desk.height = side_height() + over_the_side;
  desk.stiffness = stiffness;
  desk.reading_delay = 26;
  return desk;
}

// fr3_with_pads_below_the_gripper() with a finger for the pads: its tip is the pad point when closed, and FINGER_LIFT
// over it when open.
shared_kinematics::ArmModel fr3_with_a_finger() {
  shared_kinematics::ArmModel model = fr3_with_pads_below_the_gripper();
  shared_kinematics::Body& pads = model.bodies.back();
  pads.capsule.a = {0, 0, 0.155 - FINGER_LIFT};
  pads.capsule.radius = 0.001;
  pads.hull.resize(1, 3);
  pads.hull << 0.0, 0.0, 0.155;
  pads.hull_offsets = {{0.0, Eigen::Vector3d::Zero()}, {1.0, {0.0, 0.0, -FINGER_LIFT}}};
  return model;
}

// The robot with the hand down over `desk`, its control loop ticking by hand. With an `opening` it has the finger of
// fr3_with_a_finger(), and reports that opening in each tick.
class Rig {
 public:
  explicit Rig(const Desk& desk, const WorkspaceBounds& bounds = desk_bounds(), double link_timeout_s = 60.0,
               std::optional<double> opening = std::nullopt, double joint_limit_margin = 0.0)
      : bounds_(bounds), opening_(opening) {
    link().reset();
    link().use_kinematics(franka::fake::Kinematics::kFr3);
    link().place(HAND_DOWN);
    link().put_desk(desk);
    robot_.emplace("fake", franka::RealtimeConfig::kIgnore, DYNAMICS_FACTOR, InternalImpedance{}, link_timeout_s, bounds,
                   false, opening ? fr3_with_a_finger() : fr3_with_pads_below_the_gripper(), std::nullopt,
                   positronic_franka::MAX_REFERENCE_SHARE, joint_limit_margin);
    robot_->set_target_joints(hand_down());
    for (int i = 0; i < 600 && robot_->goal().status != GoalStatus::REACHED; ++i)
      std::this_thread::sleep_for(milliseconds(5));
    check(robot_->goal().status == GoalStatus::REACHED, "the hold at the start is not reached");
    link().tick_by_hand();
  }
  ~Rig() {
    link().tick_freely();
    robot_->stop();
  }
  Robot& robot() { return *robot_; }
  void report_opening() {
    if (opening_) robot_->set_gripper_opening(*opening_, *opening_);
  }

  // Lets the loop tick for `seconds`, and returns the most force on the desk in that time, N.
  double run(double seconds) {
    double most = 0.0;
    for (int i = 0; i < static_cast<int>(seconds * 1e3); ++i) {
      report_opening();
      link().tick(1);
      most = std::max(most, link().desk_force());
      const double height = reference_height();
      fastest_down_ = std::max(fastest_down_, height < positronic_franka::PRESS_PARAMS.zone - 0.003
                                                  ? (last_height_ - height) / 1e-3 : 0.0);
      last_height_ = height;
      lowest_ = std::min(lowest_, height);
    }
    return most;
  }
  double reference_height() { return pad_height(bounds_, Eigen::Map<const Vector7d>(link().state().q_d.data())); }
  // The fastest that the reference took the pad down more than 3 mm inside the zone of the limit, m/s.
  double fastest_down() const { return fastest_down_; }
  // The lowest that the reference took the pad, m over the side.
  double lowest() const { return lowest_; }

 private:
  WorkspaceBounds bounds_;
  std::optional<double> opening_;
  std::optional<Robot> robot_;
  double fastest_down_ = 0.0;
  double last_height_ = 1.0;
  double lowest_ = 1.0;
};

std::string newtons(double force) { return std::to_string(force) + " N"; }

// The pads go down on a desk at `over_the_side` until the press limit stops them. The touch stays under the collision
// limit, and the arm then rests with a press under the cap.
void check_a_press(const std::string& name, const Desk& desk) {
  Rig rig(desk);
  rig.robot().set_target_joints(pad_at(-0.02));
  const double most = rig.run(5.0);
  check(rig.robot().goal().status == GoalStatus::BOUNDED, name + ": the move does not end BOUNDED");
  check(rig.run(1.0) < CAP, name + ": the arm rests over the cap");
  // The target again: the touch on a stiff desk bounces, and the arm can rest with less than it may.
  rig.robot().set_target_joints(pad_at(-0.02));
  const double again = rig.run(2.0);
  const double rest = rig.run(0.5);
  std::cout << "  " << name << ": the touch peaks at " << newtons(most) << ", the target again at " << newtons(again)
            << ", the rest is " << newtons(rest) << "\n";
  check(std::max(most, again) < 0.8 * COLLISION_LIMIT, name + ": the press peaks at " + newtons(std::max(most, again)));
  check(rest < CAP && rest > 0.35 * CAP, name + ": the arm rests with " + newtons(rest));
  check(rig.fastest_down() < 1.05 * TOUCH_SPEED, name + ": the pads go down at " + std::to_string(rig.fastest_down()));
  const auto guard = rig.robot().state().guard;
  check(guard.pressed_ticks.count("desk") == 1 && guard.bindings.count("desk") == 1, name + ": no report of the press");
  check(guard.peak_press.at("desk") > 0.8 * rest, name + ": the peak press is less than the press");
}

void the_position_loop_presses_with_at_most_the_cap() {
  for (const double stiffness : {5e3, 1e5}) {
    const std::string desk = std::to_string(static_cast<int>(stiffness / 1e3)) + " N/mm desk";
    check_a_press(desk + " at its side", desk_at(0.0, stiffness));
    check_a_press(desk + " 4.5 mm over its side", desk_at(0.0045, stiffness));
    check_a_press(desk + " 15.7 mm over its side", desk_at(0.0157, stiffness));
    check_a_press(desk + " 8 mm under its side", desk_at(-0.008, stiffness));
    for (const double offset : {-3.0, 3.0}) {
      Desk off = desk_at(0.0, stiffness);
      off.reading_offset = offset;
      check_a_press(desk + ", reading off by " + newtons(offset), off);
    }
  }
}

// A reading that is 3 N too high sets the press, so a force that is read along another axis changes it.
void the_press_does_not_change_with_the_turn_of_the_base() {
  const auto rest_at = [](const Eigen::Isometry3d& base) {
    Desk desk = desk_at(0.0, 5e3);
    desk.reading_offset = 3.0;
    Rig rig(desk, desk_bounds_from(base));
    rig.robot().set_target_joints(pad_at(-0.02));
    rig.run(5.0);
    return rig.run(0.5);
  };
  const auto turned = [](double angle, const Eigen::Vector3d& axis) {
    return Eigen::Isometry3d(Eigen::Translation3d(0.35, 0.44, 0.3) * Eigen::AngleAxisd(angle, axis));
  };
  const double straight = rest_at(Eigen::Isometry3d::Identity());
  const std::vector<std::pair<std::string, Eigen::Isometry3d>> bases = {
      {"turned 90 degrees about the vertical", turned(M_PI / 2, Eigen::Vector3d::UnitZ())},
      {"tilted 30 degrees", turned(M_PI / 6, Eigen::Vector3d::UnitX())},
      {"on a wall, so the side is vertical", turned(M_PI / 2, Eigen::Vector3d::UnitY())},
  };
  for (const auto& [name, base] : bases) {
    const double rest = rest_at(base);
    std::cout << "  base " << name << ": rests with " << newtons(rest) << ", not turned " << newtons(straight) << "\n";
    check(std::abs(rest - straight) < 0.01, "a base " + name + " changes the press");
  }
}

// Near the base the joint springs are stiffer, and the plan to a target that yielded dips.
void near_the_base_the_touch_stays_under_the_collision_limit() {
  for (const double over_the_side : {0.0157, 0.020}) {
    Rig rig(desk_at(over_the_side));
    rig.robot().set_target_joints(hand_moved_by({-0.25, 0.0, over_the_side - 0.005}));
    rig.run(4.0);
    rig.robot().set_target_joints(hand_moved_by({-0.25, 0.0, -START_HEIGHT - 0.02}));
    const double most = rig.run(5.0);
    std::cout << "  near the base, " << 1e3 * over_the_side << " mm over its side: peak " << newtons(most) << "\n";
    check(most < 0.8 * COLLISION_LIMIT, "near the base the press peaks at " + newtons(most));
    check(rig.run(0.5) < CAP, "near the base the arm rests over the cap");
  }
}

// With no desk in the way the pads go to their target past the side, and the move ends REACHED.
void in_free_air_the_pads_reach_a_target_past_the_side() {
  Rig rig(desk_at(-1.0));
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(6.0);
  check(rig.robot().goal().status == GoalStatus::REACHED, "the target is not reached");
  check(std::abs(rig.reference_height() + 0.02) < 1e-4, "the pad is not at its target");
  check(rig.fastest_down() < 1.05 * TOUCH_SPEED, "the pads go down at " + std::to_string(rig.fastest_down()) + " m/s");
}

// With no position press cap, each pad stops at the side.
void with_no_position_press_cap_the_pads_stop_at_the_side() {
  Rig rig(desk_at(-1.0), desk_bounds(std::nullopt));
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(6.0);
  check(rig.reference_height() > -0.0015, "the pad goes past the side");
  check(rig.robot().state().guard.pressed_ticks.empty(), "a press counts with no press limit");
}

// With no force reading the pads stop where the IK stops them with no press limit.
void with_no_force_reading_the_pads_do_not_push() {
  for (const Desk::Reading reading : {Desk::Reading::kAllZero, Desk::Reading::kNan, Desk::Reading::kInfinite}) {
    Desk desk = desk_at(-1.0);
    desk.reading = reading;
    Rig rig(desk);
    rig.robot().set_target_joints(pad_at(-0.02));
    rig.run(6.0);
    const double height = rig.reference_height();
    check(std::abs(height - positronic_franka::PRESS_PARAMS.needs_reading_below) < 0.001,
          "with no reading the pad stops " + std::to_string(height) + " m over the side");
  }
}

// Under a reading over the cap a pad may go up but not down. An open finger goes up to a target at which the closed
// finger is lower than the open one is now.
void the_press_limit_reads_the_reported_opening() {
  Desk desk = desk_at(-1.0);
  Rig rig(desk, desk_bounds(), 60.0, 1.0);
  rig.report_opening();
  rig.robot().set_target_joints(pad_at(0.015 - FINGER_LIFT));
  rig.run(4.0);
  check(rig.robot().goal().status == GoalStatus::REACHED, "the open finger does not reach its place over the side");
  desk.reading_offset = 1.2 * CAP;
  link().put_desk(desk);
  rig.robot().set_target_joints(pad_at(0.020 - FINGER_LIFT));
  rig.run(4.0);
  const double tip = rig.reference_height() + FINGER_LIFT;
  check(rig.robot().goal().status == GoalStatus::REACHED && std::abs(tip - 0.020) < 1e-4,
        "the open finger stops " + std::to_string(tip) + " m over the side");
}

// A reading that fails during the way down stops the pads there, and they go on when it is back.
void a_reading_that_fails_on_the_way_down_stops_the_pads() {
  Desk desk = desk_at(-1.0);
  Rig rig(desk);
  rig.robot().set_target_joints(pad_at(-0.02));
  while (rig.reference_height() > 0.0) rig.run(0.001);
  desk.reading = Desk::Reading::kAllZero;
  link().put_desk(desk);
  rig.run(2.0);
  const double height = rig.reference_height();
  check(height > -0.001, "the pad goes on to " + std::to_string(height) + " m with no reading");
  desk.reading = Desk::Reading::kForce;
  link().put_desk(desk);
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(4.0);
  check(rig.reference_height() < -0.019, "the pad does not go on with a reading");
}

// Gives the arm random targets in motion, each `period` s, over and under a desk at `over_the_side`, with the hand
// turned. A plan that starts in motion can go lower than both of its ends. Returns the most force on the desk, N.
double run_random_targets(Rig& rig, double over_the_side, double lowest, double period, int seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<> any(-1.0, 1.0);
  double aside = 0.0, height = 0.05, most = 0.0;
  for (int i = 0; i < static_cast<int>(6.0 / period); ++i) {
    aside = std::clamp(aside + 0.4 * period * any(rng), -0.2, 0.2);
    height = std::clamp(height + (0.6 * any(rng) - 0.02) * period, lowest, 0.05);
    Vector7d target = pad_at(over_the_side + height, aside);
    target(6) += 1.5 * any(rng);
    rig.robot().set_target_joints(target);
    most = std::max(most, rig.run(period));
  }
  return most;
}

void targets_that_reach_the_arm_in_motion_press_under_the_collision_limit() {
  for (const double over_the_side : {0.0, 0.0157})
    for (const double period : {0.04, 0.3})
      for (const double lowest : {0.0005, -0.02}) {
        double most = 0.0, fastest = 0.0;
        for (int seed = 0; seed < 2; ++seed) {
          Rig rig(desk_at(over_the_side));
          most = std::max(most, run_random_targets(rig, over_the_side, lowest, period, seed));
          fastest = std::max(fastest, rig.fastest_down());
        }
        const std::string name = "targets each " + std::to_string(period) + " s from " + std::to_string(lowest) +
                                 " m over a desk " + std::to_string(over_the_side) + " m over its side";
        std::cout << "  " << name << ": peak " << newtons(most) << ", at most " << fastest << " m/s down\n";
        check(most < COLLISION_LIMIT, name + ": the press peaks at " + newtons(most));
        check(fastest < 2.5 * TOUCH_SPEED, name + ": the pads go down at " + std::to_string(fastest) + " m/s");
      }
}

// With no force reading, new targets do not take the pads lower than the limit on the way either.
void with_no_reading_targets_in_motion_do_not_push() {
  Desk desk = desk_at(-1.0);
  desk.reading = Desk::Reading::kAllZero;
  Rig rig(desk);
  std::mt19937 rng(7);
  std::uniform_real_distribution<> any(-1.0, 1.0);
  double ahead = 0.0, aside = 0.0, height = 0.012;
  for (int i = 0; i < 250; ++i) {
    aside = std::clamp(aside + 0.02 * any(rng), -0.2, 0.2);
    ahead = std::clamp(ahead + 0.015 * any(rng), -0.1, 0.1);
    height = std::clamp(height + 0.004 * any(rng), 0.0005, 0.02);
    Vector7d target = hand_moved_by({ahead, aside, height - START_HEIGHT});
    target(4) += 0.15 * any(rng);
    target(6) += 0.3 * any(rng);
    rig.robot().set_target_joints(target);
    rig.run(0.04);
  }
  std::cout << "  with no reading the pads go to " << rig.lowest() << " m over the side\n";
  check(rig.lowest() > positronic_franka::PRESS_PARAMS.needs_reading_below - 0.001,
        "with no reading the pads go to " + std::to_string(rig.lowest()) + " m over the side");
}

// A pad that rests on the desk moves aside to a target at the height of the desk, and reaches it.
void a_move_along_the_desk_presses_with_about_the_cap() {
  for (const double stiffness : {5e3, 1e5}) {
    Rig rig(desk_at(0.0, stiffness));
    rig.robot().set_target_joints(pad_at(-0.02));
    rig.run(5.0);
    rig.robot().set_target_joints(pad_at(0.0, 0.25));
    const double most = rig.run(6.0);
    std::cout << "  a move along a " << stiffness / 1e3 << " N/mm desk presses with at most " << newtons(most) << "\n";
    check(most < 1.6 * CAP, "a move along the desk presses with " + newtons(most));
    check(rig.robot().goal().status == GoalStatus::REACHED, "the move along the desk does not reach its target");
    check(std::abs(link().state().O_T_EE[13] - 0.25) < 0.002, "the move along the desk ends off its target");
  }
}

// A new target takes the place of a lift and of the target after it.
void a_new_target_during_a_lift_is_the_target() {
  Rig rig(desk_at(0.0, 5e3));
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(5.0);
  rig.robot().set_target_joints(pad_at(0.0, 0.25));
  const double pressed = rig.reference_height();
  int waited = 0;
  while (rig.reference_height() < pressed + 0.0003 && ++waited < 3000) rig.run(0.001);
  check(waited < 3000, "the pad is not lifted");
  rig.robot().set_target_joints(pad_at(0.03, -0.05));
  rig.run(4.0);
  check(rig.robot().goal().status == GoalStatus::REACHED, "the new target is not reached");
  check(std::abs(link().state().O_T_EE[13] + 0.05) < 0.002, "the arm ends off the new target");
}

// A pad that rests on the desk moves aside, and a lift plays. Returns the ticks since the target of that move.
int start_a_lift(Rig& rig, double deadline_s = 60.0) {
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(5.0);
  const double pressed = rig.reference_height();
  rig.robot().set_target_joints(pad_at(0.0, 0.25), deadline_s);
  int ticks = 0;
  while (rig.reference_height() < pressed + 0.0003 && ++ticks < 3000) rig.run(0.001);
  check(ticks < 3000, "the pad is not lifted");
  return ticks;
}

double aside() { return link().state().O_T_EE[13]; }

// The arm stays where it is, with its move ABORTED.
void check_no_lift_goes_on(Rig& rig, const std::string& name) {
  rig.run(0.3);
  const double rests_at = aside();
  check(rig.robot().goal().status == GoalStatus::ABORTED, name + ": the move is not ABORTED");
  rig.run(2.0);
  const double moved = aside() - rests_at;
  check(std::abs(moved) < 1e-4, name + ": the arm goes on by " + std::to_string(moved) + " m");
}

// The deadline of a move can expire at each tick of a lift, also at its last.
void no_lift_goes_on_after_the_deadline() {
  int ticks = 0;
  {
    Rig rig(desk_at(0.0, 5e3));
    ticks = start_a_lift(rig);
    double height = -1.0;
    for (; rig.reference_height() > height; ++ticks) {
      height = rig.reference_height();
      rig.run(0.001);
    }
  }
  for (int deadline = ticks - 6; deadline <= ticks + 6; ++deadline) {
    Rig rig(desk_at(0.0, 5e3));
    start_a_lift(rig, deadline * 1e-3);
    rig.run(0.2);
    check_no_lift_goes_on(rig, "a deadline " + std::to_string(deadline - ticks) + " ms after the lift");
  }
}

void no_lift_goes_on_after_the_loop_ends() {
  const std::vector<std::pair<std::string, std::function<void(Rig&)>>> ends = {
      {"a stop", [](Rig& rig) { rig.robot().stop(); }},
      {"a new control mode",
       [](Rig& rig) { rig.robot().set_control_mode(InternalImpedance{{2000, 2000, 2000, 2000, 2000, 2000, 2000}}); }},
      {"a reflex",
       [](Rig& rig) {
         link().reflex_after(1, "cartesian_reflex");
         std::this_thread::sleep_for(milliseconds(50));
         rig.robot().recover_from_errors();
       }},
  };
  for (const auto& [name, end] : ends) {
    Rig rig(desk_at(0.0, 5e3));
    start_a_lift(rig);
    link().tick_freely();
    end(rig);
    check(rig.robot().goal().status != GoalStatus::IN_FLIGHT, name + ": the move goes on");
    // The next loop starts with a hold where the arm is, and with no lift.
    const auto state = link().state();
    const Vector7d here = Eigen::Map<const Vector7d>(state.q.data());
    const double rests_at = aside();
    rig.robot().set_target_joints(here);
    std::this_thread::sleep_for(milliseconds(500));
    const double moved = aside() - rests_at;
    check(std::abs(moved) < 1e-3, name + ": the arm goes on by " + std::to_string(moved) + " m");
    link().tick_by_hand();
  }
}

// A link that comes back after its timeout finds the move ABORTED.
void no_lift_goes_on_after_a_lost_link() {
  Rig rig(desk_at(0.0, 5e3), desk_bounds(), 1.0);
  start_a_lift(rig);
  link().pause();
  std::this_thread::sleep_for(milliseconds(1200));
  check(rig.robot().goal().status == GoalStatus::ABORTED, "a lost link does not end the move");
  const double rests_at = aside();
  link().tick_freely();
  link().resume();
  std::this_thread::sleep_for(milliseconds(1000));
  check(std::abs(aside() - rests_at) < 1e-3, "after a lost link the arm goes on");
}

// A lift is part of its move, so no new box comes in during a lift.
void no_new_box_comes_in_during_a_lift() {
  Rig rig(desk_at(0.0, 5e3));
  start_a_lift(rig);
  link().tick_freely();
  bool refused = false;
  try {
    rig.robot().set_workspace_bounds(std::nullopt);
  } catch (const std::runtime_error&) {
    refused = true;
  }
  check(refused, "a new box comes in during a lift");
  link().tick_by_hand();
}

// Fingers that close against the desk grow down by `growth` m in `seconds`, with the hand `ahead` m ahead of HAND_DOWN.
// The arm gives way.
void check_fingers_that_close(double growth, double seconds, double over_the_side, double ahead = 0.0) {
  for (const double stiffness : {5e3, 1e5}) {
    Desk desk = desk_at(over_the_side, stiffness);
    Rig rig(desk);
    rig.robot().set_target_joints(hand_moved_by({ahead, 0.0, 0.0}));
    rig.run(3.0);
    rig.robot().set_target_joints(hand_moved_by({ahead, 0.0, -0.02 - START_HEIGHT}));
    rig.run(4.0);
    const double from = desk.height;
    double most = 0.0;
    for (int i = 1; i <= static_cast<int>(seconds * 1e3); ++i) {
      const double s = i / (seconds * 1e3);
      desk.height = from + growth * (s - std::sin(2 * M_PI * s) / (2 * M_PI));
      link().put_desk(desk);
      most = std::max(most, rig.run(0.001));
    }
    most = std::max(most, rig.run(1.0));
    const double rest = rig.run(0.5);
    std::cout << "  fingers grow " << 1e3 * growth << " mm on a " << stiffness / 1e3 << " N/mm desk "
              << 1e3 * over_the_side << " mm over its side, hand " << ahead << " m ahead: peak " << newtons(most)
              << ", rest " << newtons(rest) << "\n";
    check(most < COLLISION_LIMIT, "the closing fingers press with " + newtons(most));
    check(rest < CAP, "after the fingers closed the arm presses with " + newtons(rest));
  }
}

void the_arm_gives_way_to_fingers_that_close_against_the_desk() {
  check_fingers_that_close(0.0029, 0.35, 0.0);
  check_fingers_that_close(0.0029, 0.35, 0.0, -0.25);  // the arm is about twice as stiff there
  check_fingers_that_close(0.0134, 0.65, 0.0);
  check_fingers_that_close(0.0112, 0.65, 0.0045);
}

// A stream of targets below the desk, as from a teleop hand held low, slides the pad along the desk.
void a_low_hand_slides_along_the_desk() {
  Rig rig(desk_at(0.0));
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(4.0);
  double most = 0.0;
  for (int i = 1; i <= 100; ++i) {
    rig.robot().set_target_joints(pad_at(-0.02, 0.001 * i));
    most = std::max(most, rig.run(0.03));
  }
  const auto T = link().state().O_T_EE;
  std::cout << "  the pad slides " << T[13] << " m, with at most " << newtons(most) << "\n";
  check(T[13] > 0.08, "the pad slides only " + std::to_string(T[13]) + " m of 0.1 m");
  check(most < 1.2 * CAP, "the slide presses with " + newtons(most));
}

// The hand down and low, so that a lift bends joint 4 toward its lower limit.
Vector7d low_hand() { return (Vector7d() << 0.0, 0.5, 0.0, -2.2, 0.0, 2.7, 0.7853981633974483).finished(); }

// The hand presses, moves aside and presses again, with the elbow aside. The margin ends where the lowest target has
// joint 4.
void a_press_keeps_the_joint_limit_margin() {
  const WorkspaceBounds at_0({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.0, 0.03, -0.005}});
  const double side = pad_height(at_0, low_hand()) - START_HEIGHT;
  const WorkspaceBounds bounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), -side, 0.03, -0.005}},
                               Eigen::Matrix4d::Identity(), TOUCH_SPEED, positronic_franka::DEFAULT_PRESS_CAP, CAP);
  Desk desk;
  desk.height = side;
  desk.stiffness = 5e3;
  desk.reading_delay = 26;
  const auto at = [&](double height, double aside) {
    return hand_moved_by({0.0, aside, height - START_HEIGHT}, low_hand(), 0.5);
  };
  const std::vector<Vector7d> presses = {at(-0.02, 0.0), at(-0.02, 0.03), at(0.0, 0.05), at(-0.02, 0.0)};
  const shared_kinematics::Chain chain = positronic_franka::fr3_arm_model().chain;
  double lowest = 0.0;
  for (const Vector7d& q : presses) lowest = std::min(lowest, q(3));
  const double margin = lowest - chain.lower_limits()(3) - 1e-9;
  const positronic_franka::MarginRange range(chain, margin, presses[0]);
  Rig rig(desk, bounds, 60.0, std::nullopt, margin);
  NotCounted this_thread;
  const auto before = heap_allocations.load();
  double past = 0.0;
  for (std::size_t press = 0; press < presses.size(); ++press) {
    check(range.holds(presses[press]), "a target is past the margin");
    rig.robot().set_target_joints(presses[press]);
    // The way down to the first press starts past the margin.
    if (press == 0) rig.run(5.0);
    for (int i = 0; i < 5000; ++i) {
      rig.run(0.001);
      const auto state = rig.robot().state();
      for (const Vector7d& now : {state.q_d, *state.committed_target})
        past = std::max(past, (now - range.highest).cwiseMax(range.lowest - now).maxCoeff());
    }
    const double rest = rig.run(0.5);
    check(rest < CAP, "the arm rests with " + newtons(rest));
  }
  check(past < 1e-8, "a joint goes " + std::to_string(past) + " rad past the margin");
  check(heap_allocations.load() == before,
        "the presses take " + std::to_string(heap_allocations.load() - before) + " heap blocks");
}

// The arm leans back with the pad under joint 6: only joints 2 and 4 lift the pad, and the margin blocks both.
void a_press_comes_off_when_the_margin_blocks_the_lift() {
  const Vector7d pressed = (Vector7d() << 0.0, -0.45, 0.0, -1.5, 0.0, 0.72, 0.7853981633974483).finished();
  const double margin = 1.4;
  shared_kinematics::ArmModel model = fr3_with_pads_below_the_gripper();
  model.self.pairs.clear();
  model.bodies.erase(model.bodies.begin(), model.bodies.end() - 1);
  const WorkspaceBounds at_0({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.0, 0.03, -0.005}});
  // The pad at the reference is 20 mm past the side, on a desk at the side.
  const double depth = 0.02, side = pad_height(at_0, pressed) + depth;
  const shared_kinematics::Guard box(model,
                                     {{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), -side, 0.03, -0.005}});
  const Eigen::VectorXd up = box.distances(pressed).planes[0].gradient;
  const Vector7d q = pressed + depth * up / up.squaredNorm();
  positronic_franka::TrajectoryGenerator traj(DYNAMICS_FACTOR);
  std::array<double, 7> start;
  Eigen::Map<Vector7d>(start.data()) = pressed;
  traj.start_at_rest(start);
  shared_kinematics::Guard::Scratch scratch;
  positronic_franka::PlanPressLimit limit(InternalImpedance{}.k_theta, margin);
  const std::array<double, 6> wrench{0.0, 0.0, -2.0 * CAP, 0.0, 0.0, 0.0};
  const auto tick = limit.tick(box, box.distances(q).planes, q, wrench, CAP, traj, scratch, {});
  check(tick.yielded.has_value(), "the target does not yield");
  const double height = pad_height(at_0, *tick.yielded) - side;
  std::cout << "  the pad at the target goes from " << -depth << " to " << height << " m\n";
  check(height > -0.5 * depth, "the pad stays at " + std::to_string(height) + " m");
  const positronic_franka::MarginRange range(model.chain, margin, pressed);
  check(!range.holds(*tick.yielded), "the margin does not block the lift");
  check((*tick.yielded - pressed).cwiseAbs().maxCoeff() < 0.15, "a joint makes a large turn");
}

// The arm on its springs still moves when the loop ends. It comes to rest, so the next loop starts.
void a_move_starts_after_a_stop_on_the_way() {
  Rig rig(desk_at(-1.0));
  rig.robot().set_target_joints(pad_at(0.005));
  rig.run(0.3);
  link().tick_freely();
  rig.robot().stop();
  rig.robot().set_target_joints(hand_down());
  for (int i = 0; i < 600 && rig.robot().goal().status == GoalStatus::IN_FLIGHT; ++i)
    std::this_thread::sleep_for(milliseconds(5));
  check(rig.robot().goal().status == GoalStatus::REACHED, "the move ends short: " + rig.robot().goal().reason);
}

// A target up takes the pad off the desk at once.
void a_target_up_leaves_the_desk() {
  Rig rig(desk_at(0.0));
  rig.robot().set_target_joints(pad_at(-0.02));
  rig.run(4.0);
  rig.robot().set_target_joints(pad_at(0.035));
  rig.run(0.2);
  check(link().desk_force() == 0.0, "after 0.2 s the pad still presses with " + newtons(link().desk_force()));
  rig.run(3.0);
  check(rig.robot().goal().status == GoalStatus::REACHED, "the target up is not reached");
}

// A tick of the press limit takes no heap memory.
void a_press_allocates_nothing() {
  Rig rig(desk_at(0.0));
  rig.robot().set_target_joints(pad_at(-0.02));
  NotCounted this_thread;
  const auto before = heap_allocations.load();
  for (int i = 0; i < 40; ++i) link().tick(100);
  check(rig.robot().goal().status == GoalStatus::BOUNDED, "the press does not end the move");
  check(heap_allocations.load() == before,
        "the press takes " + std::to_string(heap_allocations.load() - before) + " heap blocks");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_position_loop_presses_with_at_most_the_cap", the_position_loop_presses_with_at_most_the_cap},
      {"the_press_does_not_change_with_the_turn_of_the_base", the_press_does_not_change_with_the_turn_of_the_base},
      {"near_the_base_the_touch_stays_under_the_collision_limit",
       near_the_base_the_touch_stays_under_the_collision_limit},
      {"in_free_air_the_pads_reach_a_target_past_the_side", in_free_air_the_pads_reach_a_target_past_the_side},
      {"with_no_position_press_cap_the_pads_stop_at_the_side", with_no_position_press_cap_the_pads_stop_at_the_side},
      {"with_no_force_reading_the_pads_do_not_push", with_no_force_reading_the_pads_do_not_push},
      {"the_press_limit_reads_the_reported_opening", the_press_limit_reads_the_reported_opening},
      {"a_reading_that_fails_on_the_way_down_stops_the_pads", a_reading_that_fails_on_the_way_down_stops_the_pads},
      {"targets_that_reach_the_arm_in_motion_press_under_the_collision_limit",
       targets_that_reach_the_arm_in_motion_press_under_the_collision_limit},
      {"with_no_reading_targets_in_motion_do_not_push", with_no_reading_targets_in_motion_do_not_push},
      {"a_move_along_the_desk_presses_with_about_the_cap", a_move_along_the_desk_presses_with_about_the_cap},
      {"a_new_target_during_a_lift_is_the_target", a_new_target_during_a_lift_is_the_target},
      {"the_arm_gives_way_to_fingers_that_close_against_the_desk",
       the_arm_gives_way_to_fingers_that_close_against_the_desk},
      {"no_lift_goes_on_after_the_deadline", no_lift_goes_on_after_the_deadline},
      {"no_lift_goes_on_after_the_loop_ends", no_lift_goes_on_after_the_loop_ends},
      {"no_lift_goes_on_after_a_lost_link", no_lift_goes_on_after_a_lost_link},
      {"no_new_box_comes_in_during_a_lift", no_new_box_comes_in_during_a_lift},
      {"a_low_hand_slides_along_the_desk", a_low_hand_slides_along_the_desk},
      {"a_move_starts_after_a_stop_on_the_way", a_move_starts_after_a_stop_on_the_way},
      {"a_target_up_leaves_the_desk", a_target_up_leaves_the_desk},
      {"a_press_keeps_the_joint_limit_margin", a_press_keeps_the_joint_limit_margin},
      {"a_press_comes_off_when_the_margin_blocks_the_lift", a_press_comes_off_when_the_margin_blocks_the_lift},
      {"a_press_allocates_nothing", a_press_allocates_nothing},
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
