// Checks the slide of a pad along a side under the press cap of the torque loop of Robot in robot.hpp, on a soft arm
// that the fake libfranka in tests/fake_franka moves by its torques. The robot-control-link job of
// .github/workflows/tests.yaml builds it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "control_thread_heap.hpp"
#include "joint_margin.hpp"
#include "robot.hpp"
#include "soft_arm.hpp"

namespace {

using positronic_franka::Robot;
using positronic_franka::Side;
using positronic_franka::SideKind;
using positronic_franka::SoftwareImpedance;
using positronic_franka::Vector7d;
using positronic_franka::WorkspaceBounds;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

franka::fake::Link& link() { return franka::fake::link(); }

constexpr double CAP = 10.0;  // N
constexpr double TOUCH_SPEED = 0.02;
constexpr double NO_CAP = 1e6;  // N
constexpr double MM = 1e-3;
// The depth of the target past the side in a press, m.
constexpr double DEEP = 0.02;
// Points in the flange frame, m.
const Eigen::Vector3d PAD(0.0, 0.0, 0.155), FLANGE(0.0, 0.0, 0.0);

Vector7d hand_down() { return (Vector7d() << 0.0, 0.2, 0.0, -2.2, 0.0, 2.4, 0.7853981633974483).finished(); }

std::array<double, 7> joints(const Vector7d& q) {
  std::array<double, 7> out;
  Eigen::Map<Vector7d>(out.data()) = q;
  return out;
}

Eigen::Vector3d pad_at(const Vector7d& q, const Eigen::Vector3d& pad = PAD) {
  const auto flange = franka::fake::fr3_flange(joints(q));
  return Eigen::Isometry3d(Eigen::Map<const Eigen::Matrix4d>(flange.pose.data())) * pad;
}

Eigen::Matrix3d flange_turn(const Vector7d& q) {
  const auto flange = franka::fake::fr3_flange(joints(q));
  return Eigen::Map<const Eigen::Matrix4d>(flange.pose.data()).block<3, 3>(0, 0);
}

// `from` with the hand moved by `offset`, m, and not turned.
Vector7d hand_moved_by(const Vector7d& from, const Eigen::Vector3d& offset) {
  const auto start = franka::fake::fr3_flange(joints(from));
  const Eigen::Map<const Eigen::Matrix4d> T0(start.pose.data());
  Vector7d q = from;
  for (int i = 0; i < 20; ++i) {
    const auto now = franka::fake::fr3_flange(joints(q));
    const Eigen::Map<const Eigen::Matrix4d> T(now.pose.data());
    const Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(now.zero_jacobian.data());
    Eigen::Matrix<double, 6, 1> step;
    step.head<3>() = T0.block<3, 1>(0, 3) + offset - T.block<3, 1>(0, 3);
    const Eigen::AngleAxisd turn(Eigen::Matrix3d(T0.block<3, 3>(0, 0) * T.block<3, 3>(0, 0).transpose()));
    step.tail<3>() = turn.angle() * turn.axis();
    q += J.transpose() * (J * J.transpose() + 1e-8 * Eigen::Matrix<double, 6, 6>::Identity()).ldlt().solve(step);
  }
  return q;
}

// The gains of a rig that moves the arm softly, with a cap on the tool point speed.
SoftwareImpedance soft_gains(double max_tool_point_speed = 0.7) {
  return SoftwareImpedance({40, 30, 50, 25, 35, 25, 10}, {4, 6, 5, 5, 3, 2, 1}, {400, 400, 400, 15, 15, 15},
                           {37, 37, 37, 2, 2, 2}, SoftwareImpedance{}.max_spring_torque_rate, {1, 1, 1, 1, 1, 1, 1},
                           {0, 0, 0}, max_tool_point_speed);
}

// The side whose plane is `past` m along -`normal` from the pad at `q`, where a pad can go 30 mm past it.
Side side_at(const std::string& name, const Eigen::Vector3d& normal, const Vector7d& q, double past) {
  return {name, SideKind::kSurface, normal, past - normal.dot(pad_at(q)), 0.03, -0.005};
}

// Wider than the arm, so that the finger meets a wall first, m.
constexpr double WIDE = 0.10, FINGER_TRAVEL = 0.05;
constexpr double BAR_RADIUS = 0.001, BAR_CLEARANCE = 0.004;

struct Setup {
  Vector7d start = hand_down();
  // By default a desk 35 mm under the pad.
  std::vector<Side> sides = {side_at("desk", Eigen::Vector3d::UnitZ(), hand_down(), 0.035)};
  // How far the surface of each side is over the side, m.
  double surface_over = 0.0;
  double friction = 0.0;
  double cap = CAP;
  SoftwareImpedance gains = soft_gains();
  std::vector<Eigen::Vector3d> pads = {PAD};
  bool clip_self_collision = false;
  // A thin bar that the base holds: the self-collision clip keeps the pads BAR_CLEARANCE away from it.
  std::optional<shared_kinematics::Capsule> bar;
  // The opening that the caller reports in each tick, of a finger that is WIDE to +y of the pads when closed, and
  // FINGER_TRAVEL more when open.
  std::optional<double> opening;
  double joint_limit_margin = 0.0;
};

// The robot with a soft arm at rest over real surfaces at its sides, its control loop ticking by hand.
class Bench {
 public:
  explicit Bench(const Setup& setup)
      : setup_(setup),
        arm_(setup.pads),
        range_(positronic_franka::fr3_arm_model().chain, setup.joint_limit_margin, setup.start) {
    for (const Side& side : setup.sides)
      arm_.put({side.n, -side.d + setup.surface_over, 2e4, setup.friction});
    link().reset();
    link().use_kinematics(franka::fake::Kinematics::kFr3);
    link().place(joints(setup.start));
    link().move_by_torques([this](franka::RobotState& state, const std::array<double, 7>& torque) {
      arm_.move(state, torque);
    });
    shared_kinematics::ArmModel model = positronic_franka::fr3_arm_model();
    for (const auto& c : model.self.capsules) model.bodies.push_back({c, shared_kinematics::Role::kRigid, c.link > 2});
    const int flange = positronic_franka::FR3_FLANGE_LINK;
    model.bodies.push_back({{"gripper", flange, {0, 0, 0.01}, {0, 0, 0.08}, 0.03}, shared_kinematics::Role::kRigid});
    for (std::size_t i = 0; i < setup.pads.size(); ++i)
      model.bodies.push_back({{"pad " + std::to_string(i), flange, setup.pads[i], setup.pads[i], 0.0},
                              shared_kinematics::Role::kPad});
    if (setup.bar) {
      const int bar = static_cast<int>(model.self.capsules.size());
      model.self.capsules.push_back(*setup.bar);
      model.self.capsules.push_back({"pad", flange, setup.pads[0], setup.pads[0], 0.0});
      model.self.pairs.push_back({"bar-pad", {bar}, {bar + 1}, shared_kinematics::ParallelTest::kAngle, false,
                                  BAR_CLEARANCE});
    }
    if (setup.opening) {
      shared_kinematics::Body finger{{"finger", flange, {0, 0, 0.06}, {0, 0, 0.08}, WIDE + FINGER_TRAVEL + 0.01},
                                     shared_kinematics::Role::kRigid};
      const Eigen::Vector3d out = flange_turn(setup.start).transpose() * Eigen::Vector3d::UnitY();
      finger.hull = (Eigen::Vector3d(0.0, 0.0, 0.07) + WIDE * out).transpose();
      finger.hull_offsets = {{0.0, Eigen::Vector3d::Zero()}, {1.0, FINGER_TRAVEL * out}};
      model.bodies.push_back(finger);
    }
    const WorkspaceBounds bounds(setup.sides, Eigen::Matrix4d::Identity(), TOUCH_SPEED, setup.cap);
    robot_.emplace("fake", franka::RealtimeConfig::kIgnore, 1.0, setup.gains, 60.0, bounds, setup.clip_self_collision,
                   model, std::nullopt, positronic_franka::MAX_REFERENCE_SHARE, setup.joint_limit_margin);
    robot_->set_target_joints(setup.start);
    for (int i = 0; i < 5000 && !(robot_->state().time > 0.0); ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    link().tick_by_hand();
    model.self.pairs.clear();
    box_.emplace(model, setup.sides);
    last_ref_ = robot_->state().q_d;
  }
  ~Bench() {
    link().tick_freely();
    robot_->stop();
  }

  Robot& robot() { return *robot_; }
  SoftArm& arm() { return arm_; }
  Vector7d q() { return Eigen::Map<const Vector7d>(link().state().q.data()); }
  Eigen::Vector3d pad() { return pad_at(q()); }

  void run(int ticks) {
    const NotCounted caller;
    for (int i = 0; i < ticks; ++i) {
      report_opening();
      link().tick(1);
      const Vector7d ref = robot_->state().q_d;
      fastest_joint = std::max(fastest_joint, (ref - last_ref_).cwiseAbs().maxCoeff() / MM);
      fastest_tool = std::max(fastest_tool, (pad_at(ref, FLANGE) - pad_at(last_ref_, FLANGE)).norm() / MM);
      last_ref_ = ref;
      for (const auto& row : box_->distances(ref).planes) deepest = std::max(deepest, row.floor - row.distance);
      past_range = std::max(past_range, (ref - range_.highest).cwiseMax(range_.lowest - ref).maxCoeff());
    }
  }
  // Moves the target to `offset` from the start, with each joint in its range, and lets the loop tick.
  void aim(const Eigen::Vector3d& offset, int ticks) {
    {
      const NotCounted caller;
      report_opening();
      robot_->set_target_joints(hand_moved_by(setup_.start, offset).cwiseMax(range_.lowest).cwiseMin(range_.highest));
    }
    run(ticks);
  }
  // Moves the target from `from` by `move` in steps of 1 mm, one each 30 ms.
  void slide(const Eigen::Vector3d& from, const Eigen::Vector3d& move) {
    const int steps = static_cast<int>(std::lround(move.norm() / MM));
    for (int i = 1; i <= steps; ++i) aim(from + move * i / steps, 30);
  }

  // Of the reference since the start: the fastest joint, rad/s, the fastest flange, m/s, the deepest pass of a part
  // past its floor, m, and the farthest pass of a joint past its range with the joint limit margin, rad.
  double fastest_joint = 0.0, fastest_tool = 0.0, deepest = 0.0, past_range = 0.0;

 private:
  void report_opening() {
    if (setup_.opening) robot_->set_gripper_opening(*setup_.opening, *setup_.opening);
  }

  Setup setup_;
  SoftArm arm_;
  positronic_franka::MarginRange range_;
  std::optional<Robot> robot_;
  std::optional<shared_kinematics::Guard> box_;
  Vector7d last_ref_;
};

const Eigen::Vector3d INTO_THE_DESK(0.0, 0.0, -0.035 - DEEP);
const Eigen::Vector3d ASIDE(0.0, 0.1, 0.0);

std::vector<SoftwareImpedance> each_gains() { return {soft_gains(), SoftwareImpedance{}}; }

struct Slide {
  double steady;  // the press on the desk before the slide, N
  double most;    // the most press on a side in the slide, N
  double moved;   // how far the pad goes along the move of the target, mm
};

// Presses the pad at `in`, slides the target by `move`, and lets the arm come to rest.
Slide press_and_slide(Bench& bench, const Eigen::Vector3d& in, const Eigen::Vector3d& move) {
  bench.aim(in, 3000);
  Slide out{};
  out.steady = bench.arm().force(0);
  const Eigen::Vector3d start = bench.pad();
  bench.arm().take_most();
  bench.slide(in, move);
  bench.run(3000);
  out.moved = (bench.pad() - start).dot(move.normalized()) / MM;
  out.most = bench.arm().take_most();
  return out;
}

std::string text(const Slide& s) {
  return "the pad slides " + std::to_string(s.moved) + " mm, with " + std::to_string(s.steady) +
         " N before the slide and " + std::to_string(s.most) + " N at most";
}

// The target is 20 mm past the desk, so the cap holds the press from before the slide to its end.
void at_the_press_cap_the_pad_slides_as_far_as_the_target() {
  for (const SoftwareImpedance& gains : each_gains()) {
    Setup setup;
    setup.gains = gains;
    Bench bench(setup);
    const Slide slide = press_and_slide(bench, INTO_THE_DESK, ASIDE);
    std::cout << "  " << text(slide) << "\n";
    check(std::abs(slide.moved - 100.0) < 2.0, text(slide));
    check(std::abs(slide.steady - CAP) < 0.02 * CAP && slide.most < 1.02 * CAP, text(slide));
  }
}

void with_friction_the_pad_slides_at_the_press_cap() {
  Setup setup;
  setup.friction = 0.3;
  Bench bench(setup);
  const Slide slide = press_and_slide(bench, INTO_THE_DESK, ASIDE);
  check(slide.moved > 90.0 && slide.most < 1.1 * CAP, text(slide));
}

void two_pads_past_the_desk_slide_with_the_press_cap_on_both_together() {
  Setup setup;
  setup.pads = {PAD + Eigen::Vector3d(0.03, 0.0, 0.0), PAD - Eigen::Vector3d(0.03, 0.0, 0.0)};
  Bench bench(setup);
  const Slide slide = press_and_slide(bench, INTO_THE_DESK, ASIDE);
  check(std::abs(slide.moved - 100.0) < 2.0 && slide.most < 1.02 * CAP, text(slide));
}

// The pad presses on the desk and on a wall in front of it, and slides along both. The cap reads the press on each side
// as if the pad touched that side alone.
void in_a_corner_the_pad_slides_with_the_press_cap_at_each_side() {
  Setup setup;
  setup.gains = SoftwareImpedance{};
  // Before the gripper body, so that the pad meets the wall first.
  const Eigen::Vector3d pad = PAD + flange_turn(hand_down()).transpose() * Eigen::Vector3d(0.06, 0.0, 0.0);
  setup.pads = {pad};
  const Eigen::Vector3d back = -Eigen::Vector3d::UnitX();
  setup.sides.push_back({"front", SideKind::kSurface, back, 0.02 - back.dot(pad_at(hand_down(), pad)), 0.03, -0.005});
  Bench bench(setup);
  const Slide slide = press_and_slide(bench, INTO_THE_DESK + Eigen::Vector3d(0.04, 0.0, 0.0), ASIDE);
  check(bench.arm().force(0) > 5.0 && bench.arm().force(1) > 5.0, "the pad leaves a side");
  check(slide.moved > 95.0, text(slide));
  const auto peak = bench.robot().state().guard.peak_press;
  check(peak.at("desk") < 1.05 * CAP && peak.at("front") < 1.05 * CAP,
        "the spring presses with " + std::to_string(peak.at("desk")) + " N on the desk and " +
            std::to_string(peak.at("front")) + " N on the front");
}

void a_move_off_the_side_is_not_cut() {
  Bench bench(Setup{});
  bench.aim(INTO_THE_DESK, 3000);
  const std::uint64_t pressed = bench.robot().state().guard.pressed_ticks.at("desk");
  bench.aim(Eigen::Vector3d::Zero(), 2000);
  const auto state = bench.robot().state();
  check(state.guard.pressed_ticks.at("desk") == pressed, "the cap cuts a move off the desk");
  check(state.q_d == *state.committed_target, "the reference does not reach the target over the desk");
}

SoftwareImpedance cartesian_gains() {
  return SoftwareImpedance({}, {}, SoftwareImpedance{}.kx, SoftwareImpedance{}.kxd);
}

// The hand down near the full reach of the arm, where a small move of the hand takes a large turn of the joints.
Setup a_stretched_arm(const SoftwareImpedance& gains) {
  Setup setup;
  setup.gains = gains;
  setup.start << 0.0, 1.3, 0.0, -0.2, 0.0, 1.5, 0.785;
  setup.sides = {side_at("desk", Eigen::Vector3d::UnitZ(), setup.start, 0.01)};
  return setup;
}

void a_stretched_arm_slides_inside_the_joint_speed_caps_and_the_box() {
  for (const SoftwareImpedance& gains : {soft_gains(), SoftwareImpedance{}, cartesian_gains()}) {
    Bench bench(a_stretched_arm(gains));
    const Slide slide = press_and_slide(bench, {0.0, 0.0, -0.01 - DEEP}, ASIDE);
    check(slide.moved > 95.0 && slide.most < 1.02 * CAP, text(slide));
    check(bench.fastest_joint <= gains.max_reference_speed[0] * (1.0 + 1e-9),
          "a joint of the reference turns at " + std::to_string(bench.fastest_joint) + " rad/s");
    check(bench.deepest <= 0.0, "the reference passes a floor by " + std::to_string(bench.deepest) + " m");
  }
}

// The part of the step that presses into the desk also moves the gripper back. Without it, the gripper goes toward the
// wall in front of it.
void a_press_beside_a_wall_keeps_the_gripper_off_the_wall() {
  Setup setup;
  setup.gains = SoftwareImpedance{};
  setup.sides.push_back(side_at("front", -Eigen::Vector3d::UnitX(), hand_down(), 0.0462));
  Bench bench(setup);
  bench.aim({0.0, 0.0, -0.064}, 5000);
  check(bench.robot().state().guard.pressed_ticks.at("desk") > 1000, "the cap does not act");
  check(bench.deepest <= 0.0, "the reference passes a floor by " + std::to_string(bench.deepest / MM) + " mm");
}

void a_slide_toward_a_wall_goes_as_far_as_the_reported_opening_lets_it() {
  constexpr double WALL = 0.25;
  for (const double opening : {0.0, 1.0}) {
    Setup setup;
    setup.opening = opening;
    setup.sides.push_back(side_at("left", -Eigen::Vector3d::UnitY(), hand_down(), WALL));
    Bench bench(setup);
    const Slide slide = press_and_slide(bench, INTO_THE_DESK, 2.0 * ASIDE);
    // Each side keeps a rigid part 5 mm away.
    const double room = (WALL - 0.005 - WIDE - opening * FINGER_TRAVEL) / MM;
    check(std::abs(slide.moved - room) < 2.0, "at opening " + std::to_string(opening) + ", " + text(slide));
    check(slide.most < 1.05 * CAP, text(slide));
  }
}

// A bar that the base holds, `at` from the point of the desk under the pad, along `axis`.
struct Bar {
  Eigen::Vector3d at, axis;
};

// How near the pad at the reference comes to `bar`, m, while the target goes to `target`. The bar is clear of the line
// to the target, and the press cap of 3 N takes the reference off that line. The desk can rise to a ramp 50 mm aside.
double nearest_to_a_bar(const Bar& bar, const Eigen::Vector3d& target, bool ramp) {
  Setup setup;
  setup.gains = SoftwareImpedance{};
  setup.cap = 3.0;
  setup.clip_self_collision = true;
  const Eigen::Vector3d desk = pad_at(setup.start) - Eigen::Vector3d(0.0, 0.0, 0.035);
  const Eigen::Vector3d middle = desk + bar.at;
  setup.bar = shared_kinematics::Capsule{"bar", 0, middle - 0.1 * bar.axis, middle + 0.1 * bar.axis, BAR_RADIUS};
  Bench bench(setup);
  if (ramp) {
    const Eigen::Vector3d up = Eigen::Vector3d(0.0, -0.3, 1.0).normalized();
    bench.arm().put({up, up.dot(desk + Eigen::Vector3d(0.0, 0.05, 0.0)), 2e4, 0.0});
  }
  bench.aim({0.0, 0.0, -0.036}, 3000);
  bench.aim(target, 1);
  check(*bench.robot().state().committed_target == hand_moved_by(setup.start, target), "the clip cuts the target");
  double nearest = 1.0;
  const std::uint64_t before = heap_allocations.load();
  for (int i = 0; i < 4000; ++i) {
    bench.run(1);
    const NotCounted caller;
    const Eigen::Vector3d off = pad_at(bench.robot().state().q_d) - middle;
    nearest = std::min(nearest, off.cross(bar.axis).norm() - BAR_RADIUS);
  }
  const std::uint64_t made = heap_allocations.load() - before;
  check(made == 0, "the slide beside the bar makes " + std::to_string(made) + " allocations");
  check(bench.robot().state().guard.pressed_ticks.at("desk") > 100, "the cap does not act");
  return nearest;
}

constexpr double LEAST_TO_THE_BAR = BAR_CLEARANCE - positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE;

// The cap moves the reference forward, toward the bar, and the line to the target goes down, away from the bar.
void the_step_of_the_press_cap_keeps_the_self_collision_clearance() {
  const Bar in_front{{0.008, 0.0, -0.0036}, Eigen::Vector3d::UnitY()};
  const double nearest = nearest_to_a_bar(in_front, {0.0, 0.0, -0.063}, false);
  check(nearest >= LEAST_TO_THE_BAR, "the pad comes to " + std::to_string(nearest / MM) + " mm of the bar");
}

// The ramp lifts the pad off the desk, so the cap stops, and the reference goes straight to the target from there.
void after_a_slide_the_way_to_the_target_keeps_the_self_collision_clearance() {
  const Bar aside{{0.0, 0.062, -0.008}, Eigen::Vector3d::UnitX()};
  const double nearest = nearest_to_a_bar(aside, {0.0, 0.1, -0.063}, true);
  check(nearest >= LEAST_TO_THE_BAR, "the pad comes to " + std::to_string(nearest / MM) + " mm of the bar");
}

// The slide turns joint 4 toward the end of its range.
void a_slide_toward_a_joint_limit_stays_in_the_joint_range() {
  Bench bench(a_stretched_arm(SoftwareImpedance{}));
  bench.aim({0.0, 0.0, -0.01 - DEEP}, 3000);
  bench.aim({-0.05, 0.4, -0.01}, 3000);
  check(bench.past_range <= 1e-12, "a joint goes " + std::to_string(bench.past_range) + " rad past its range");
}

// The start is inside the margin of 0.02 rad, and past the margin of 0.05 rad.
void a_slide_keeps_the_joint_limit_margin() {
  for (const double margin : {0.02, 0.05}) {
    Setup setup = a_stretched_arm(SoftwareImpedance{});
    setup.joint_limit_margin = margin;
    Bench bench(setup);
    const std::uint64_t before = heap_allocations.load();
    bench.aim({0.0, 0.0, -0.01 - DEEP}, 3000);
    bench.aim({-0.05, 0.4, -0.01}, 3000);
    const std::uint64_t made = heap_allocations.load() - before;
    check(made == 0, "the slide makes " + std::to_string(made) + " allocations");
    check(bench.robot().state().guard.pressed_ticks.at("desk") > 100, "the cap does not act");
    check(bench.past_range <= 1e-12, "a joint goes " + std::to_string(bench.past_range) + " rad past its margin of " +
                                         std::to_string(margin) + " rad");
    check(bench.pad().y() > 0.1, "the pad slides only to " + std::to_string(bench.pad().y() / MM) + " mm");
    // Up, with joint 4 away from its limit.
    Vector7d back = bench.robot().state().q_d;
    back(1) -= 0.3;
    back(3) -= 0.2;
    bench.robot().set_target_joints(back);
    bench.run(3000);
    check(bench.robot().state().q_d == back, "the arm does not come back from the margin");
  }
}

void a_slide_keeps_the_tool_point_speed_cap() {
  Setup setup;
  setup.gains = soft_gains(0.05);
  Bench bench(setup);
  bench.aim(INTO_THE_DESK, 3000);
  bench.aim(INTO_THE_DESK + ASIDE, 3000);
  check(bench.fastest_tool > 0.049, "the slide does not reach the cap");
  check(bench.fastest_tool < 0.05 * (1.0 + 2e-5),
        "the reference moves the flange at " + std::to_string(bench.fastest_tool) + " m/s");
}

struct Crossing {
  int switches = 0;            // how often the cap starts or stops
  double largest_jump = 0.0;   // the most change of the speed of the pad at the reference in a tick, m/s
  double force_change = 0.0;   // the most change of the press in a tick, N
};

// The target goes down past the desk and up again while it moves aside, so the cap starts and stops in the slide.
Crossing cross_the_cap(double cap) {
  Setup setup;
  setup.gains = SoftwareImpedance{};
  setup.cap = cap;
  Bench bench(setup);
  const Eigen::Vector3d over(0.0, 0.0, -0.03), into(0.0, 0.05, -0.055), out(0.0, 0.1, -0.03);
  bench.aim(over, 1000);
  Crossing seen;
  bool capped = false;
  std::uint64_t pressed = 0;
  Eigen::Vector3d pad = pad_at(bench.robot().state().q_d), speed = Eigen::Vector3d::Zero();
  double force = 0.0;
  for (int i = 0; i < 6000; ++i) {
    if (i % 30 == 0) bench.aim(i < 3000 ? over + (into - over) * i / 3000 : into + (out - into) * (i - 3000) / 3000, 0);
    bench.run(1);
    const auto state = bench.robot().state();
    const Eigen::Vector3d now = pad_at(state.q_d), speed_now = (now - pad) / MM;
    seen.largest_jump = std::max(seen.largest_jump, (speed_now - speed).norm());
    seen.force_change = std::max(seen.force_change, std::abs(bench.arm().force(0) - force));
    pad = now;
    speed = speed_now;
    force = bench.arm().force(0);
    const auto ticks = state.guard.pressed_ticks.find("desk");
    const std::uint64_t pressed_now = ticks == state.guard.pressed_ticks.end() ? 0 : ticks->second;
    seen.switches += (pressed_now > pressed) != capped;
    capped = pressed_now > pressed;
    pressed = pressed_now;
  }
  return seen;
}

void where_the_cap_starts_and_stops_the_slide_does_not_jump() {
  const Crossing capped = cross_the_cap(CAP), free = cross_the_cap(NO_CAP);
  check(capped.switches == 2 && free.switches == 0, "the cap switches " + std::to_string(capped.switches) + " times");
  check(capped.largest_jump < 1.05 * free.largest_jump,
        "the reference pad changes its speed by " + std::to_string(capped.largest_jump) + " m/s in a tick, and by " +
            std::to_string(free.largest_jump) + " m/s with no cap");
  check(capped.force_change < 1.05 * free.force_change,
        "the press changes by " + std::to_string(capped.force_change) + " N in a tick, and by " +
            std::to_string(free.force_change) + " N with no cap");
}

// With the self-collision clip, a slide also checks the self pairs off the line to its target.
void a_slide_with_the_self_collision_clip_takes_no_heap_memory_and_keeps_the_tick_budget() {
  Setup setup;
  setup.clip_self_collision = true;
  Bench bench(setup);
  link().time_callbacks();
  const std::uint64_t before = heap_allocations.load();
  const Slide slide = press_and_slide(bench, INTO_THE_DESK, ASIDE);
  const std::uint64_t made = heap_allocations.load() - before;
  std::vector<double> took = link().callback_cpu_seconds();
  check(std::abs(slide.moved - 100.0) < 2.0, text(slide));
  check(bench.fastest_joint <= setup.gains.max_reference_speed[0] * (1.0 + 1e-9), "the reference jumps");
  check(made == 0, std::to_string(took.size()) + " ticks make " + std::to_string(made) + " allocations");
  std::sort(took.begin(), took.end());
  const double p99 = took[took.size() * 99 / 100];
  check(p99 < std::chrono::duration<double>(positronic_franka::TICK_BUDGET).count(),
        "1 % of the ticks take more than " + std::to_string(p99 * 1e3) + " ms");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"at_the_press_cap_the_pad_slides_as_far_as_the_target", at_the_press_cap_the_pad_slides_as_far_as_the_target},
      {"with_friction_the_pad_slides_at_the_press_cap", with_friction_the_pad_slides_at_the_press_cap},
      {"two_pads_past_the_desk_slide_with_the_press_cap_on_both_together",
       two_pads_past_the_desk_slide_with_the_press_cap_on_both_together},
      {"in_a_corner_the_pad_slides_with_the_press_cap_at_each_side",
       in_a_corner_the_pad_slides_with_the_press_cap_at_each_side},
      {"a_move_off_the_side_is_not_cut", a_move_off_the_side_is_not_cut},
      {"a_stretched_arm_slides_inside_the_joint_speed_caps_and_the_box",
       a_stretched_arm_slides_inside_the_joint_speed_caps_and_the_box},
      {"a_press_beside_a_wall_keeps_the_gripper_off_the_wall", a_press_beside_a_wall_keeps_the_gripper_off_the_wall},
      {"a_slide_toward_a_wall_goes_as_far_as_the_reported_opening_lets_it",
       a_slide_toward_a_wall_goes_as_far_as_the_reported_opening_lets_it},
      {"the_step_of_the_press_cap_keeps_the_self_collision_clearance",
       the_step_of_the_press_cap_keeps_the_self_collision_clearance},
      {"after_a_slide_the_way_to_the_target_keeps_the_self_collision_clearance",
       after_a_slide_the_way_to_the_target_keeps_the_self_collision_clearance},
      {"a_slide_toward_a_joint_limit_stays_in_the_joint_range", a_slide_toward_a_joint_limit_stays_in_the_joint_range},
      {"a_slide_keeps_the_joint_limit_margin", a_slide_keeps_the_joint_limit_margin},
      {"a_slide_keeps_the_tool_point_speed_cap", a_slide_keeps_the_tool_point_speed_cap},
      {"where_the_cap_starts_and_stops_the_slide_does_not_jump",
       where_the_cap_starts_and_stops_the_slide_does_not_jump},
      {"a_slide_with_the_self_collision_clip_takes_no_heap_memory_and_keeps_the_tick_budget",
       a_slide_with_the_self_collision_clip_takes_no_heap_memory_and_keeps_the_tick_budget},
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
  std::cout << tests.size() - failed << "/" << tests.size() << " passed\n";
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
