// Checks that the guard of Robot in robot.hpp holds the fingers at the sides at the gripper opening that the caller
// reports. It runs on the fake libfranka in tests/fake_franka; the robot-control-link job of
// .github/workflows/tests.yaml builds it.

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

#include "fr3_flange.hpp"
#include "gripper_opening.hpp"
#include "robot.hpp"
#include "room_for_a_close.hpp"

namespace {

namespace sk = shared_kinematics;
using positronic_franka::GoalStatus;
using positronic_franka::GripperOpening;
using positronic_franka::InternalImpedance;
using positronic_franka::Robot;
using positronic_franka::SoftwareImpedance;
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

bool wait_until(const std::function<bool()>& done, milliseconds limit = milliseconds(20000)) {
  const auto give_up = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < give_up) {
    if (done()) return true;
    std::this_thread::sleep_for(milliseconds(5));
  }
  return done();
}

Vector7d flange_pose_at(const Vector7d& q) { return pose_wxyz(fr3_flange(q).pose); }

// How far the fingertip rises, along the flange z axis, while the gripper opens, m.
constexpr double TIP_RISE = 0.015;
constexpr double TOLERANCE = positronic_franka::IK_SELF_COLLISION_PATH_TOLERANCE;

// The FR3 with one fingertip, 0.155 m along the flange z axis when closed.
sk::ArmModel fr3_with_a_fingertip() {
  sk::ArmModel model = positronic_franka::fr3_arm_model();
  sk::Body tip{{"tip", positronic_franka::FR3_FLANGE_LINK, {0, 0, 0.140}, {0, 0, 0.155}, 0.002}, sk::Role::kPad};
  tip.hull = Eigen::RowVector3d(0.0, 0.0, 0.155);
  tip.hull_offsets = {{0.0, Eigen::Vector3d::Zero()}, {1.0, {0.0, 0.0, -TIP_RISE}}};
  model.bodies.push_back(tip);
  return model;
}

// The height of the fingertip at `opening` over the base plane, m.
double tip_height(const Vector7d& q, double opening) {
  const Vector7d pose = flange_pose_at(q);
  const Eigen::Quaterniond turn(pose(3), pose(4), pose(5), pose(6));
  return pose(2) + (turn * Eigen::Vector3d(0.0, 0.0, 0.155 - opening * TIP_RISE)).z();
}

// The hand down, the flange 0.17 m over the base plane.
constexpr std::array<double, 7> HAND_DOWN = {0.0, 0.2, 0.0, -2.2, 0.0, 2.4, 0.7853981633974483};

Vector7d hand_down() { return Eigen::Map<const Vector7d>(HAND_DOWN.data()); }

// A desk `below` m under the closed fingertip at hand_down().
WorkspaceBounds a_desk(double below) {
  const double height = tip_height(hand_down(), 0.0) - below;
  return WorkspaceBounds({{"desk", sk::SideKind::kSurface, Eigen::Vector3d::UnitZ(), -height, 0.0, 0.0}});
}

// hand_down() lowered by about 4 cm.
Vector7d lower() {
  Vector7d q = hand_down();
  q(3) -= 0.12;
  check(tip_height(hand_down(), 0.0) - tip_height(q, 0.0) > 0.03, "the target is not 3 cm lower");
  return q;
}

Robot robot_over(const WorkspaceBounds& desk, const positronic_franka::ControlMode& mode) {
  link().reset();
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  link().place(HAND_DOWN);
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, 10.0, desk, false, fr3_with_a_fingertip());
}

// The height of the lowest fingertip of `openings` over a desk 1 cm below, at `q`, m.
double over_the_desk(const Vector7d& q, double opening) {
  return tip_height(q, opening) - (tip_height(hand_down(), 0.0) - 0.01);
}

void a_report_is_in_force_until_it_is_too_old() {
  using Clock = GripperOpening::Clock;
  const auto is = [](const sk::Opening& o, double start, double end) { return o.start == start && o.end == end; };
  GripperOpening gripper;
  const Clock::time_point t0 = Clock::now();
  check(is(gripper.measured(t0), 0.0, 1.0) && is(gripper.to_commanded(t0), 0.0, 1.0), "with no report, an opening");
  gripper.report(0.8, 0.1, t0);
  const Clock::time_point last = t0 + positronic_franka::GRIPPER_REPORT_FRESH_FOR - milliseconds(1);
  check(is(gripper.measured(last), 0.8, 0.8), "the measured opening is not in force");
  check(is(gripper.to_commanded(last), 0.8, 0.1), "the move is not in force");
  const Clock::time_point old = last + milliseconds(1);
  check(is(gripper.measured(old), 0.0, 1.0) && is(gripper.to_commanded(old), 0.0, 1.0), "an old report is in force");
}

void an_opening_outside_0_to_1_is_refused() {
  for (const auto& [measured, commanded] : {std::pair{-0.01, 0.5}, {0.5, 1.01}, {std::nan(""), 0.5}}) {
    bool refused = false;
    try {
      GripperOpening().report(measured, commanded);
    } catch (const std::invalid_argument&) {
      refused = true;
    }
    check(refused, "the gripper takes " + std::to_string(measured) + " to " + std::to_string(commanded));
  }
}

// The opening whose fingertip a target into the desk stops at the desk, for a report of the gripper.
struct Case {
  std::string gripper;
  std::optional<std::pair<double, double>> report;
  double stops_at;
};

const std::vector<Case> CASES = {{"open", {{1.0, 1.0}}, 1.0},
                                 {"closed", {{0.0, 0.0}}, 0.0},
                                 {"half open", {{0.5, 0.5}}, 0.5},
                                 {"open and closing", {{1.0, 0.0}}, 0.0},
                                 {"not known", std::nullopt, 0.0}};

void a_target_into_the_desk_stops_the_fingertip_of_the_reported_opening_at_the_desk() {
  for (const positronic_franka::ControlMode& mode :
       {positronic_franka::ControlMode(InternalImpedance{}), positronic_franka::ControlMode(SoftwareImpedance{})})
    for (const Case& c : CASES) {
      Robot robot = robot_over(a_desk(0.01), mode);
      if (c.report) robot.set_gripper_opening(c.report->first, c.report->second);
      robot.set_target_joints(lower());
      const double height = over_the_desk(*robot.state().committed_target, c.stops_at);
      robot.stop();
      check(std::abs(height) < TOLERANCE,
            "with the gripper " + c.gripper + ", the tip stops " + std::to_string(height) + " m over the desk");
    }
}

// The IK pushes a part out of a band above the desk.
void the_ik_stops_the_fingertip_of_the_reported_opening_over_the_desk() {
  for (const Case& c : CASES) {
    Robot robot = robot_over(a_desk(0.01), InternalImpedance{});
    if (c.report) robot.set_gripper_opening(c.report->first, c.report->second);
    const Vector7d q = robot.inverse_kinematics_with_limits(flange_pose_at(lower()), hand_down(), 1.0);
    const double height = over_the_desk(q, c.stops_at);
    check(height > 0.0 && height < positronic_franka::IK_PLANE_PUSH_BAND + TOLERANCE,
          "with the gripper " + c.gripper + ", the IK puts the tip " + std::to_string(height) + " m over the desk");
  }
}

// The target is clear for the open fingertip. The gripper starts to close on the way, and the closed tip would pass
// the desk there.
void a_gripper_that_closes_on_the_way_down_stops_the_move_before_its_closed_fingertip_passes_the_desk() {
  for (const positronic_franka::ControlMode& mode :
       {positronic_franka::ControlMode(InternalImpedance{}), positronic_franka::ControlMode(SoftwareImpedance{})}) {
    Robot robot = robot_over(a_desk(0.01), mode);
    robot.set_gripper_opening(1.0, 1.0);
    Vector7d target = hand_down();
    while (over_the_desk(target, 1.0) > 0.003) target(3) -= 1e-4;
    robot.set_target_joints(hand_down());
    check(wait_until([&] { return robot.state().time > 0.0; }), "the loop does not tick");
    link().tick_by_hand();
    robot.set_target_joints(target);
    check(*robot.state().committed_target == target, "the guard cuts a target that is clear for the open gripper");
    link().tick(100);
    double lowest = 1.0;
    for (int i = 0; i < 1500; ++i) {
      robot.set_gripper_opening(1.0, 0.0);
      link().tick(1);
      lowest = std::min(lowest, over_the_desk(robot.state().q_d, 0.0));
    }
    link().tick_freely();
    robot.stop();
    check(lowest > -TOLERANCE, "the closed tip passes the desk by " + std::to_string(-lowest) + " m");
    check(lowest < 0.008, "the arm does not move down");
  }
}

// The report of the deepest pass reads the measured opening, not the one that the gripper moves to.
void the_deepest_pass_is_that_of_the_measured_fingertip() {
  Robot robot = robot_over(a_desk(-0.005), InternalImpedance{});
  robot.set_gripper_opening(1.0, 0.0);
  robot.set_target_joints(hand_down());
  const auto deepest = [&robot] { return robot.state().guard.deepest; };
  check(wait_until([&] { return robot.goal().status != GoalStatus::IN_FLIGHT; }, milliseconds(200)), "no end");
  check(deepest().empty(), "an open fingertip over the desk counts as past it");
  check(wait_until([&] { return !deepest().empty(); }), "with no fresh report, the closed fingertip does not count");
  check(std::abs(deepest().at("desk") - 0.005) < 1e-6, "the deepest pass is not that of the closed fingertip");
  robot.stop();
}

// The open fingertip rests 2 mm over the desk, and the closed one would be 13 mm past it. A wall is far away.
WorkspaceBounds a_desk_under_the_open_fingertip() {
  const double height = tip_height(hand_down(), 0.0) + 0.013;
  return WorkspaceBounds({{"wall", sk::SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.9, 0.0, 0.0},
                          {"desk", sk::SideKind::kSurface, Eigen::Vector3d::UnitZ(), -height, 0.0, 0.0}});
}

double over_a_desk_under_the_open_fingertip(const Vector7d& q, double opening) {
  return tip_height(q, opening) - (tip_height(hand_down(), 0.0) + 0.013);
}

void a_close_over_the_desk_at_an_arm_that_stands_still_raises_the_hand_to_put_the_closed_fingertip_at_the_desk() {
  for (const positronic_franka::ControlMode& mode :
       {positronic_franka::ControlMode(InternalImpedance{}), positronic_franka::ControlMode(SoftwareImpedance{})}) {
    Robot robot = robot_over(a_desk_under_the_open_fingertip(), mode);
    robot.set_gripper_opening(1.0, 1.0);
    robot.set_target_joints(hand_down());
    check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the arm does not come to rest");
    check(!robot.make_room_for_the_gripper(), "an open gripper with room moves the arm");
    robot.set_gripper_opening(1.0, 0.0);
    check(robot.make_room_for_the_gripper(), "a close past the desk does not move the arm");
    const Vector7d target = *robot.state().committed_target;
    const double height = over_a_desk_under_the_open_fingertip(target, 0.0);
    check(std::abs(height) < TOLERANCE, "the closed tip ends " + std::to_string(height) + " m over the desk");
    const Vector7d before = flange_pose_at(hand_down());
    const Vector7d after = flange_pose_at(target);
    check((after.head<2>() - before.head<2>()).norm() < 1e-4, "the hand moves to the side");
    check(std::abs(after.tail<4>().dot(before.tail<4>())) > 1.0 - 1e-7, "the hand turns");
    robot.set_gripper_opening(1.0, 0.0);
    check(!robot.make_room_for_the_gripper(), "a move in flight gives way to a new one");
    check(wait_until([&] {
            robot.set_gripper_opening(0.0, 0.0);
            return robot.goal().status == GoalStatus::REACHED;
          }),
          "the arm does not reach the raised joints");
    check(!robot.make_room_for_the_gripper(), "a closed gripper with room moves the arm");
    robot.stop();
  }
}

// The hand turns about the vertical joint 1, 2 mm over the desk at the open fingertip, while the gripper closes.
void a_close_during_a_move_raises_the_hand_once_the_arm_rests() {
  for (const positronic_franka::ControlMode& mode :
       {positronic_franka::ControlMode(InternalImpedance{}), positronic_franka::ControlMode(SoftwareImpedance{})}) {
    Robot robot = robot_over(a_desk_under_the_open_fingertip(), mode);
    robot.set_gripper_opening(1.0, 1.0);
    robot.set_target_joints(hand_down());
    check(wait_until([&] { return robot.goal().status == GoalStatus::REACHED; }), "the arm does not come to rest");
    link().tick_by_hand();
    Vector7d target = hand_down();
    target(0) += 0.3;
    robot.set_target_joints(target);
    link().tick(50);
    for (int i = 1; i <= 20; ++i) {
      robot.set_gripper_opening(1.0 - i / 20.0, 0.0);
      check(!robot.make_room_for_the_gripper(), "a raise takes the place of a move in flight");
      link().tick(1);
    }
    link().tick_freely();
    check(wait_until([&] {
            robot.set_gripper_opening(0.0, 0.0);
            return robot.goal().status != GoalStatus::IN_FLIGHT;
          }),
          "the move does not end");
    check(wait_until([&] {
            robot.set_gripper_opening(0.0, 0.0);
            return robot.make_room_for_the_gripper();
          }, milliseconds(2000)),
          "the arm at rest does not make room for the gripper that closed on the way");
    const double height = over_a_desk_under_the_open_fingertip(*robot.state().committed_target, 0.0);
    check(std::abs(height) < TOLERANCE, "the closed tip ends " + std::to_string(height) + " m over the desk");
    robot.stop();
  }
}

// A joint that moves with no move in flight, as when a hand guides the arm or a stopped move brakes.
void a_close_at_an_arm_that_moves_with_no_goal_raises_the_hand_once_the_arm_rests() {
  for (const positronic_franka::ControlMode& mode :
       {positronic_franka::ControlMode(InternalImpedance{}), positronic_franka::ControlMode(SoftwareImpedance{})}) {
    Robot robot = robot_over(a_desk_under_the_open_fingertip(), mode);
    link().guide({0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    for (const double opening : {1.0, 0.5, 0.0}) {
      robot.set_gripper_opening(opening, 0.0);
      check(!robot.make_room_for_the_gripper(), "an arm that moves takes a raise");
    }
    link().guide({});
    robot.set_gripper_opening(0.0, 0.0);
    check(robot.make_room_for_the_gripper(), "the arm at rest does not make room for the gripper that closed");
    robot.stop();
  }
}

void a_gripper_move_with_room_or_with_no_report_in_force_does_not_move_the_arm() {
  struct Rest {
    std::string gripper;
    double desk_below;
    std::optional<std::pair<double, double>> report;
  };
  for (const Rest& c : std::vector<Rest>{{"a close high over the desk", 0.01, {{1.0, 0.0}}},
                                         {"a close that stops before the desk", -0.013, {{1.0, 0.9}}},
                                         {"an open at the desk", -0.005, {{0.0, 1.0}}},
                                         {"no report", -0.013, std::nullopt}}) {
    Robot robot = robot_over(a_desk(c.desk_below), InternalImpedance{});
    if (c.report) robot.set_gripper_opening(c.report->first, c.report->second);
    check(!robot.make_room_for_the_gripper(), c.gripper + " moves the arm");
    robot.stop();
  }
}

void the_move_off_the_sides_is_the_shortest_that_makes_room_at_every_side() {
  struct Sides {
    std::string sides;
    Eigen::MatrixX3d normals;
    Eigen::VectorXd least;
    std::optional<Eigen::Vector3d> move;
  };
  const auto two = [](const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
    Eigen::MatrixX3d normals(2, 3);
    normals << a.transpose(), b.transpose();
    return normals;
  };
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ(), x = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d slant(std::sqrt(0.75), 0.0, -0.5);
  const std::vector<Sides> cases = {
      {"one side", up.transpose(), Eigen::VectorXd::Constant(1, 0.01), 0.01 * up},
      {"two at a right angle", two(up, x), Eigen::Vector2d(0.01, 0.02), Eigen::Vector3d(0.02, 0.0, 0.01)},
      {"two normals with the dot product -0.5", two(up, slant), Eigen::Vector2d(0.01, 0.01), 0.02 * (up + slant)},
      {"a side with room that the move would use up", two(up, slant), Eigen::Vector2d(0.01, -0.002),
       Eigen::Vector3d(0.003 / std::sqrt(0.75), 0.0, 0.01)},
      {"two parallel", two(up, up), Eigen::Vector2d(0.01, 0.006), 0.01 * up},
      {"two parallel with the same need", two(up, up), Eigen::Vector2d(0.01, 0.01), 0.01 * up},
      {"two that face each other with room between", two(up, -up), Eigen::Vector2d(0.01, -0.012), 0.01 * up},
      {"two that face each other with too little room", two(up, -up), Eigen::Vector2d(0.01, -0.008), std::nullopt},
      {"two that face each other and both need room", two(up, -up), Eigen::Vector2d(0.01, 0.01), std::nullopt}};
  for (const Sides& c : cases) {
    const std::optional<Eigen::Vector3d> move = positronic_franka::shortest_move(c.normals, c.least);
    check(move.has_value() == c.move.has_value(), c.sides + ": a move is wrong or missing");
    if (move) check((*move - *c.move).norm() < 1e-6, c.sides + ": the move is not the shortest");
  }
}

// A close over a desk with a side so near over the fingertip that no move makes room at both.
void a_close_with_no_move_that_makes_room_at_every_side_moves_the_arm_only_once_one_does() {
  const double height = tip_height(hand_down(), 0.0) + 0.013;
  const double under = height + 0.010;
  sk::ArmModel model = fr3_with_a_fingertip();
  for (sk::Body& body : model.bodies) body.in_planes = body.capsule.name == "tip";
  link().reset();
  link().use_kinematics(franka::fake::Kinematics::kFr3);
  link().place(HAND_DOWN);
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, InternalImpedance{}, 10.0,
              WorkspaceBounds({{"desk", sk::SideKind::kSurface, Eigen::Vector3d::UnitZ(), -height, 0.0, 0.0},
                               {"shelf", sk::SideKind::kSurface, -Eigen::Vector3d::UnitZ(), under, 0.0, 0.0}}),
              false, model);
  robot.set_gripper_opening(1.0, 0.0);
  check(!robot.make_room_for_the_gripper(), "a close with no room between the desk and the shelf moves the arm");
  robot.set_workspace_bounds(
      WorkspaceBounds({{"desk", sk::SideKind::kSurface, Eigen::Vector3d::UnitZ(), -height, 0.0, 0.0}}));
  robot.set_gripper_opening(0.0, 0.0);
  check(robot.make_room_for_the_gripper(), "the closed gripper gets no room once the shelf is gone");
  robot.stop();
}

// The elbow holds the wrist as far from the shoulder as it goes, and the closed fingertip points back at the shoulder,
// 13 mm past a side. Only a wrist farther out would make room.
void a_close_whose_room_is_out_of_reach_gives_no_joints() {
  Vector7d stretched;
  stretched << 0.0, 1.0, 0.0, -0.467, 0.0, 0.209, 0.0;
  const Eigen::Matrix4d flange = fr3_flange(stretched).pose;
  const Eigen::Vector3d out = -flange.block<3, 1>(0, 2);
  const Eigen::Vector3d tip = flange.block<3, 1>(0, 3) - 0.155 * out;
  sk::ArmModel model = fr3_with_a_fingertip();
  for (sk::Body& body : model.bodies) body.in_planes = body.capsule.name == "tip";
  const sk::Guard guard(model, {{"side", sk::SideKind::kSurface, out, -out.dot(tip) - 0.013, 0.0, 0.0}},
                        positronic_franka::fr3_guard_params());
  check(!positronic_franka::room_for_a_close(fr3_flange, guard, stretched, sk::Opening(1.0), sk::Opening(1.0, 0.0)),
        "a move that ends short of the room counts as room");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"a_report_is_in_force_until_it_is_too_old", a_report_is_in_force_until_it_is_too_old},
      {"an_opening_outside_0_to_1_is_refused", an_opening_outside_0_to_1_is_refused},
      {"a_target_into_the_desk_stops_the_fingertip_of_the_reported_opening_at_the_desk",
       a_target_into_the_desk_stops_the_fingertip_of_the_reported_opening_at_the_desk},
      {"the_ik_stops_the_fingertip_of_the_reported_opening_over_the_desk",
       the_ik_stops_the_fingertip_of_the_reported_opening_over_the_desk},
      {"a_gripper_that_closes_on_the_way_down_stops_the_move_before_its_closed_fingertip_passes_the_desk",
       a_gripper_that_closes_on_the_way_down_stops_the_move_before_its_closed_fingertip_passes_the_desk},
      {"the_deepest_pass_is_that_of_the_measured_fingertip", the_deepest_pass_is_that_of_the_measured_fingertip},
      {"a_close_over_the_desk_at_an_arm_that_stands_still_raises_the_hand_to_put_the_closed_fingertip_at_the_desk",
       a_close_over_the_desk_at_an_arm_that_stands_still_raises_the_hand_to_put_the_closed_fingertip_at_the_desk},
      {"a_close_during_a_move_raises_the_hand_once_the_arm_rests",
       a_close_during_a_move_raises_the_hand_once_the_arm_rests},
      {"a_close_at_an_arm_that_moves_with_no_goal_raises_the_hand_once_the_arm_rests",
       a_close_at_an_arm_that_moves_with_no_goal_raises_the_hand_once_the_arm_rests},
      {"a_gripper_move_with_room_or_with_no_report_in_force_does_not_move_the_arm",
       a_gripper_move_with_room_or_with_no_report_in_force_does_not_move_the_arm},
      {"the_move_off_the_sides_is_the_shortest_that_makes_room_at_every_side",
       the_move_off_the_sides_is_the_shortest_that_makes_room_at_every_side},
      {"a_close_with_no_move_that_makes_room_at_every_side_moves_the_arm_only_once_one_does",
       a_close_with_no_move_that_makes_room_at_every_side_moves_the_arm_only_once_one_does},
      {"a_close_whose_room_is_out_of_reach_gives_no_joints", a_close_whose_room_is_out_of_reach_gives_no_joints},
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
