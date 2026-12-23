// Checks the workspace box and the guard report in workspace_bounds.hpp, and the guards of arm_guards.hpp. Needs
// Eigen and the headers of the shared kinematics core. The workspace-bounds job of .github/workflows/tests.yaml
// builds it.

#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "arm_guards.hpp"
#include "fr3_with_gripper.hpp"
#include "pose_ik.hpp"
#include "workspace_bounds.hpp"

namespace {

using positronic_franka::GuardCounts;
using positronic_franka::GuardReport;
using positronic_franka::Side;
using positronic_franka::SideKind;
using positronic_franka::WorkspaceBounds;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

// A desk 2 cm below the base and a front wall 0.8 m ahead of it.
std::vector<Side> desk_and_front() {
  return {
      {"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.02, 0.006, -0.005},
      {"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), 0.8, 0.0, -0.005},
  };
}

bool refused(const std::function<void()>& make) {
  try {
    make();
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}

void the_sides_are_kept_in_the_order_of_their_names() {
  std::vector<Side> sides = desk_and_front();
  std::swap(sides[0], sides[1]);
  const WorkspaceBounds box(sides);
  check(box.sides()[0].name == "desk" && box.sides()[1].name == "front", "the sides are not in the order of names");
  check(box.hash() == WorkspaceBounds(desk_and_front()).hash(), "the hash depends on the order of the sides");
}

void the_hash_of_a_known_box_is_stable() {
  const std::string hash = WorkspaceBounds(desk_and_front()).hash();
  check(hash.size() == 16 && hash.find_first_not_of("0123456789abcdef") == std::string::npos,
        "the hash is not 16 hex digits: " + hash);
  check(hash == "0db70f23eea547b4", "the hash of the known box changed: " + hash);
}

void the_hash_changes_with_every_name_kind_and_number() {
  std::vector<std::function<void(std::vector<Side>&, Eigen::Matrix4d&)>> changes = {
      [](auto& s, auto&) { s[0].name = "table"; },
      [](auto& s, auto&) { s[0].kind = SideKind::kVirtual; },
      [](auto& s, auto&) { s[0].n = Eigen::Vector3d(0, std::sin(0.01), std::cos(0.01)); },
      [](auto& s, auto&) { s[0].d += 1e-4; },
      [](auto& s, auto&) { s[0].pad_allowance += 1e-4; },
      [](auto& s, auto&) { s[0].rigid_allowance += 1e-4; },
      [](auto&, auto& pose) { pose(2, 3) += 1e-4; },
      [](auto& s, auto&) { s.pop_back(); },
  };
  std::set<std::string> hashes = {WorkspaceBounds(desk_and_front()).hash()};
  for (const auto& change : changes) {
    std::vector<Side> sides = desk_and_front();
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    change(sides, pose);
    hashes.insert(WorkspaceBounds(sides, pose).hash());
  }
  hashes.insert(WorkspaceBounds(desk_and_front(), Eigen::Matrix4d::Identity(), 0.02).hash());
  hashes.insert(WorkspaceBounds(desk_and_front(), Eigen::Matrix4d::Identity(), 0.05, 8.0).hash());
  hashes.insert(WorkspaceBounds(desk_and_front(), Eigen::Matrix4d::Identity(), 0.05, 10.0, 10.0).hash());
  hashes.insert(WorkspaceBounds(desk_and_front(), Eigen::Matrix4d::Identity(), 0.05, 10.0, 8.0).hash());
  check(hashes.size() == changes.size() + 5, "a change keeps the hash");
}

void the_touch_speed_of_a_box_is_that_of_the_core_unless_given() {
  check(WorkspaceBounds(desk_and_front()).touch_speed() == shared_kinematics::GuardParams{}.touch_speed,
        "the default touch speed is not that of the core");
  check(WorkspaceBounds(desk_and_front(), Eigen::Matrix4d::Identity(), 0.02).touch_speed() == 0.02,
        "the touch speed is not kept");
}

void a_negative_zero_hashes_as_zero() {
  std::vector<Side> sides = desk_and_front();
  sides[1].pad_allowance = -0.0;
  check(WorkspaceBounds(sides).hash() == WorkspaceBounds(desk_and_front()).hash(), "-0.0 and 0.0 hash apart");
}

void a_bad_box_is_refused() {
  const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
  const std::vector<std::pair<std::string, std::function<void(std::vector<Side>&)>>> bad_sides = {
      {"no side", [](auto& s) { s.clear(); }},
      {"no name", [](auto& s) { s[0].name = ""; }},
      {"the name self", [](auto& s) { s[0].name = "self"; }},
      {"two sides of one name", [](auto& s) { s[1].name = s[0].name; }},
      {"a normal not of unit length", [](auto& s) { s[0].n *= 1.01; }},
      {"a NaN normal", [nan](auto& s) { s[0].n(0) = nan; }},
      {"a NaN offset", [nan](auto& s) { s[0].d = nan; }},
      {"an infinite pad allowance", [inf](auto& s) { s[0].pad_allowance = inf; }},
      {"an infinite rigid allowance", [inf](auto& s) { s[0].rigid_allowance = -inf; }},
  };
  for (const auto& [what, change] : bad_sides) {
    std::vector<Side> sides = desk_and_front();
    change(sides);
    check(refused([&] { WorkspaceBounds box(sides); }), "a box with " + what + " is taken");
  }
  Eigen::Matrix4d scaled = Eigen::Matrix4d::Identity(), reflected = scaled, projective = scaled, nan_pose = scaled;
  scaled(0, 0) = 1.01;
  reflected(2, 2) = -1.0;
  projective(3, 0) = 0.1;
  nan_pose(0, 3) = nan;
  for (const Eigen::Matrix4d& pose : {scaled, reflected, projective, nan_pose})
    check(refused([&] { WorkspaceBounds box(desk_and_front(), pose); }), "a base pose that is not rigid is taken");
  for (const double speed : {0.0, -0.01, nan, inf})
    check(refused([&] { WorkspaceBounds box(desk_and_front(), Eigen::Matrix4d::Identity(), speed); }),
          "a touch speed of " + std::to_string(speed) + " is taken");
  for (const double cap : {0.0, -1.0, nan, inf}) {
    check(refused([&] { WorkspaceBounds box(desk_and_front(), Eigen::Matrix4d::Identity(), 0.05, cap); }),
          "a press cap of " + std::to_string(cap) + " is taken");
    check(refused([&] { WorkspaceBounds box(desk_and_front(), Eigen::Matrix4d::Identity(), 0.05, 10.0, cap); }),
          "a position press cap of " + std::to_string(cap) + " is taken");
  }
}

void a_turned_and_moved_base_pose_is_taken() {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.rotate(Eigen::AngleAxisd(0.3, Eigen::Vector3d(1, 2, 3).normalized()));
  pose.translation() << 0.3, -0.305, 0.3;
  const WorkspaceBounds box(desk_and_front(), pose.matrix());
  check(box.base_pose().isApprox(pose.matrix(), 0.0), "the base pose is not kept");
}

void the_report_counts_bindings_and_keeps_the_deepest_pass() {
  std::vector<Side> sides = desk_and_front();
  sides.push_back({"left", SideKind::kSurface, Eigen::Vector3d::UnitY(), 0.5, 0.0, -0.005});
  GuardCounts counts{WorkspaceBounds(sides)};
  check(counts.report().bindings.empty() && counts.report().slowed_ticks.empty() && counts.report().deepest.empty(),
        "a new report has an entry");
  counts.start_target(1);
  counts.count_binding(1, "desk");
  counts.count_binding(1, "desk");
  counts.start_target(2);
  counts.count_binding(2, "desk");
  counts.count_binding(2, "self");
  counts.count_slowed("front");
  counts.record_depth("desk", 0.002);
  counts.record_depth("desk", 0.001);
  counts.record_depth("front", 0.0);
  counts.record_depth("front", -0.01);
  counts.record_depth("left", std::numeric_limits<double>::quiet_NaN());
  counts.count_pressed("desk");
  counts.record_press("desk", 6.0);
  counts.record_press("desk", 4.0);
  counts.record_press("front", -1.0);
  const GuardReport report = counts.report();
  check(report.bindings.at("desk") == 2 && report.bindings.at("self") == 1 && report.bindings.size() == 2,
        "the bindings are not one per target and key");
  check(report.slowed_ticks.size() == 1 && report.slowed_ticks.at("front") == 1, "the slowed ticks are not counted");
  check(report.deepest.size() == 1 && report.deepest.at("desk") == 0.002,
        "the report keeps more than the deepest pass of each side");
  check(report.pressed_ticks.size() == 1 && report.pressed_ticks.at("desk") == 1, "the pressed ticks are not counted");
  check(report.peak_press.size() == 1 && report.peak_press.at("desk") == 6.0, "the report keeps more than the peak press");
  check(refused([&] { counts.count_binding(2, "back"); }), "a count at a side that the bounds do not have is taken");
}

// The control loop can still check the target of goal 1 when the caller has put that of goal 2 in force.
void a_brake_of_a_replaced_target_counts_no_binding() {
  GuardCounts counts{WorkspaceBounds(desk_and_front())};
  counts.start_target(1);
  counts.count_binding(1, "desk");
  counts.start_target(2);
  counts.count_binding(1, "desk");
  counts.count_binding(1, "front");
  check(counts.report().bindings == std::map<std::string, std::uint64_t>{{"desk", 1}}, "a replaced target counts");
  counts.count_binding(2, "front");
  check(counts.report().bindings.at("front") == 1, "the replaced target hides the hold of the one in force");
}

shared_kinematics::ArmModel fr3_with_a_gripper_body() {
  shared_kinematics::ArmModel model = positronic_franka::fr3_arm_model();
  model.bodies.push_back({{"gripper", positronic_franka::FR3_FLANGE_LINK, {0, 0, 0.01}, {0, 0, 0.11}, 0.045}});
  return model;
}

void with_no_bounds_and_no_clip_only_the_ik_has_a_guard_and_it_checks_the_self_pairs() {
  const auto guards = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), std::nullopt, false);
  check(!guards.target && !guards.box, "a guard checks joint targets or the fast loop with nothing configured");
  check(guards.ik->planes().empty() && guards.ik->model().self.pairs.size() == 8, "the IK guard is not the self pairs");
}

void the_self_collision_clip_checks_joint_targets_against_the_self_pairs() {
  const auto guards = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), std::nullopt, true);
  check(guards.target && guards.target->planes().empty() && guards.target->model().self.pairs.size() == 8 &&
            !guards.box,
        "the joint target guard does not check the self pairs alone");
}

void bounds_go_to_every_guard_and_only_the_ik_and_the_clip_keep_the_self_pairs() {
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
  pose(0, 3) = 0.3;
  const WorkspaceBounds bounds(desk_and_front(), pose);
  const auto without_clip = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), bounds, false);
  check(without_clip.box->model().self.pairs.empty() && without_clip.target->model().self.pairs.empty(),
        "the box guard or the joint target guard checks self pairs without the clip");
  check(without_clip.ik->planes().size() == 2 && without_clip.box->planes().size() == 2 &&
            without_clip.target->planes().size() == 2,
        "a guard has no box");
  check(without_clip.box->model().base_pose.matrix() == pose, "the arm base is not at the base pose of the bounds");
  const auto with_clip = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), bounds, true);
  check(with_clip.target->model().self.pairs.size() == 8 && with_clip.target->planes().size() == 2,
        "the clip does not check the self pairs and the box");
}

// With no position press cap, each pad stops at a side in the position loop. The torque loop lets a pad past a side by
// its pad allowance. A pad margin stays in both, and every guard takes the touch speed of the box.
void the_position_loop_guards_stop_each_pad_at_a_side_and_the_torque_loop_guards_keep_its_depth() {
  std::vector<Side> sides = desk_and_front();
  sides[1].pad_allowance = -0.002;
  const WorkspaceBounds bounds(sides, Eigen::Matrix4d::Identity(), 0.02);
  const auto guards = positronic_franka::make_loop_guards(fr3_with_a_gripper_body(), bounds, true);
  const std::vector<std::pair<const positronic_franka::ArmGuards*, double>> loops = {{&guards.position, 0.0},
                                                                                       {&guards.torque, 0.006}};
  for (const auto& [loop, desk_depth] : loops)
    for (const auto* guard : {loop->ik.get(), loop->box.get(), loop->target.get()}) {
      check(guard->planes()[0].pad_allowance == desk_depth, "a guard lets a pad past the desk by the wrong depth");
      check(guard->planes()[1].pad_allowance == -0.002, "a guard drops the pad margin at the front");
      check(guard->planes()[0].rigid_allowance == -0.005, "a guard changes the rigid margin");
      check(guard->params().touch_speed == 0.02, "a guard does not take the touch speed of the box");
    }
}

void the_joint_target_guards_keep_the_fr3_joint_limits_and_the_ik_guard_its_own() {
  const WorkspaceBounds bounds(desk_and_front());
  const auto guards = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), bounds, true);
  for (int i = 0; i < 7; ++i) {
    const auto j = static_cast<std::size_t>(i);
    for (const auto* guard : {guards.box.get(), guards.target.get()})
      check(guard->model().chain.lower_limits()(i) == positronic_franka::FR3_JOINT_LOWER_LIMITS[j] &&
                guard->model().chain.upper_limits()(i) == positronic_franka::FR3_JOINT_UPPER_LIMITS[j],
            "a joint target guard does not keep the FR3 limits of joint " + std::to_string(i + 1));
    check(guards.ik->model().chain.lower_limits()(i) == positronic_franka::FR3_JOINT_LOWER_LIMITS[j] &&
              guards.ik->model().chain.upper_limits()(i) == positronic_franka::IK_JOINT_UPPER_LIMITS[j],
          "the IK guard does not keep the IK limits of joint " + std::to_string(i + 1));
  }
}

void with_bounds_a_joint_target_past_an_fr3_limit_stops_at_the_limit() {
  const auto guards = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), WorkspaceBounds(desk_and_front()),
                                                         false);
  Eigen::VectorXd from(7);
  from << 0.0, -0.3, 0.0, -2.2, 0.0, 2.0, 0.8;
  Eigen::VectorXd to = from;
  to(0) = positronic_franka::FR3_JOINT_UPPER_LIMITS[0] + 0.2;
  const shared_kinematics::ClipResult clip = guards.target->clip(from, to);
  check(clip.q(0) == positronic_franka::FR3_JOINT_UPPER_LIMITS[0] && clip.joint_limit == std::vector<int>{0},
        "a joint target past the FR3 limit of joint 1 goes to " + std::to_string(clip.q(0)) + " rad");
}

// A move into the desk whose slide along the desk takes joint 4 above its IK bound in the FR3 limits.
void a_slide_of_the_ik_at_a_side_keeps_joint_4_at_or_below_its_ik_bound() {
  const WorkspaceBounds bounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.02, 0.006, -0.005}});
  const auto guards = positronic_franka::make_arm_guards(fr3_with_a_gripper_body(), bounds, false);
  Eigen::VectorXd from(7), to(7);
  from << -0.787275, -1.569550, 1.997507, -0.848704, -0.444742, 2.709910, -1.277006;
  to << 0.266556, -1.783700, 2.504241, -0.700000, -0.734982, 3.327435, -1.862789;
  const shared_kinematics::ClipResult target = guards.box->clip(from, to);
  check(target.slid && target.q(3) > positronic_franka::IK_JOINT_UPPER_LIMITS[3] + 0.05,
        "in the FR3 limits the slide does not take joint 4 above its IK bound");
  const shared_kinematics::ClipResult ik = guards.ik->clip(from, to);
  check(ik.slid && !ik.bound_sides.empty(), "the IK move does not slide along the desk");
  check(ik.q(3) <= positronic_franka::IK_JOINT_UPPER_LIMITS[3],
        "the IK slide takes joint 4 to " + std::to_string(ik.q(3)) + " rad");
}

// A move into the desk whose slide takes joint 4 to its lower limit. Its ends keep 0.05 rad to each limit.
void a_slide_of_a_joint_target_keeps_the_joint_limit_margin() {
  const double margin = 0.05, least = positronic_franka::FR3_JOINT_LOWER_LIMITS[3] + margin;
  const WorkspaceBounds bounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.02, 0.006, -0.005}});
  Eigen::VectorXd from(7), to(7);
  from << -0.249, 0.649, -0.430, -2.992, 0.741, 2.013, 2.382;
  to << 0.096, 0.064, -0.342, -2.682, 1.603, 2.224, 2.707;
  for (const bool clip_self : {false, true}) {
    const auto guards = positronic_franka::make_loop_guards(fr3_with_gripper(), bounds, clip_self, margin);
    for (const auto* loop : {&guards.position, &guards.torque}) {
      const shared_kinematics::ClipResult wide = loop->target->clip(from, to);
      check(wide.slid && wide.q(3) < least - 0.02, "with no margin the slide keeps joint 4 away from its limit");
      const shared_kinematics::ClipResult clip = loop->slide->clip(from, to);
      check(clip.slid && clip.bound_sides == wide.bound_sides, "with the margin the move does not slide");
      check(clip.q(3) == least, "the slide takes joint 4 to " + std::to_string(clip.q(3)) + " rad");
    }
  }
}

void a_joint_limit_margin_that_leaves_no_range_is_refused() {
  for (const double margin : {-0.01, 1.5, std::numeric_limits<double>::quiet_NaN()})
    check(refused([&] { positronic_franka::make_loop_guards(fr3_with_gripper(), std::nullopt, false, margin); }),
          "a joint limit margin of " + std::to_string(margin) + " rad is taken");
}

void bounds_on_a_model_with_no_bounded_part_or_a_model_of_other_joints_are_refused() {
  const WorkspaceBounds bounds(desk_and_front());
  check(refused([&] { positronic_franka::make_arm_guards(positronic_franka::fr3_arm_model(), bounds, false); }),
        "bounds on a model with no bounded part are taken");
  shared_kinematics::ArmModel six = fr3_with_a_gripper_body();
  std::vector<shared_kinematics::Link> links = six.chain.links();
  links[8].joint = -1;
  six.chain = shared_kinematics::Chain(links);
  check(refused([&] { positronic_franka::make_arm_guards(six, std::nullopt, false); }), "a 6 joint model is taken");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_sides_are_kept_in_the_order_of_their_names", the_sides_are_kept_in_the_order_of_their_names},
      {"the_hash_of_a_known_box_is_stable", the_hash_of_a_known_box_is_stable},
      {"the_hash_changes_with_every_name_kind_and_number", the_hash_changes_with_every_name_kind_and_number},
      {"a_negative_zero_hashes_as_zero", a_negative_zero_hashes_as_zero},
      {"a_bad_box_is_refused", a_bad_box_is_refused},
      {"a_turned_and_moved_base_pose_is_taken", a_turned_and_moved_base_pose_is_taken},
      {"the_report_counts_bindings_and_keeps_the_deepest_pass", the_report_counts_bindings_and_keeps_the_deepest_pass},
      {"a_brake_of_a_replaced_target_counts_no_binding", a_brake_of_a_replaced_target_counts_no_binding},
      {"with_no_bounds_and_no_clip_only_the_ik_has_a_guard_and_it_checks_the_self_pairs",
       with_no_bounds_and_no_clip_only_the_ik_has_a_guard_and_it_checks_the_self_pairs},
      {"the_self_collision_clip_checks_joint_targets_against_the_self_pairs",
       the_self_collision_clip_checks_joint_targets_against_the_self_pairs},
      {"bounds_go_to_every_guard_and_only_the_ik_and_the_clip_keep_the_self_pairs",
       bounds_go_to_every_guard_and_only_the_ik_and_the_clip_keep_the_self_pairs},
      {"the_touch_speed_of_a_box_is_that_of_the_core_unless_given",
       the_touch_speed_of_a_box_is_that_of_the_core_unless_given},
      {"the_position_loop_guards_stop_each_pad_at_a_side_and_the_torque_loop_guards_keep_its_depth",
       the_position_loop_guards_stop_each_pad_at_a_side_and_the_torque_loop_guards_keep_its_depth},
      {"the_joint_target_guards_keep_the_fr3_joint_limits_and_the_ik_guard_its_own",
       the_joint_target_guards_keep_the_fr3_joint_limits_and_the_ik_guard_its_own},
      {"with_bounds_a_joint_target_past_an_fr3_limit_stops_at_the_limit",
       with_bounds_a_joint_target_past_an_fr3_limit_stops_at_the_limit},
      {"a_slide_of_the_ik_at_a_side_keeps_joint_4_at_or_below_its_ik_bound",
       a_slide_of_the_ik_at_a_side_keeps_joint_4_at_or_below_its_ik_bound},
      {"a_slide_of_a_joint_target_keeps_the_joint_limit_margin", a_slide_of_a_joint_target_keeps_the_joint_limit_margin},
      {"a_joint_limit_margin_that_leaves_no_range_is_refused", a_joint_limit_margin_that_leaves_no_range_is_refused},
      {"bounds_on_a_model_with_no_bounded_part_or_a_model_of_other_joints_are_refused",
       bounds_on_a_model_with_no_bounded_part_or_a_model_of_other_joints_are_refused},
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
