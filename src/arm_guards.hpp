#pragma once

#include <algorithm>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <shared_kinematics/shared_kinematics.hpp>

#include "fr3_arm.hpp"
#include "pose_ik.hpp"
#include "workspace_bounds.hpp"

namespace positronic_franka {

// The core guards of one arm for one box. A guard that would check nothing is empty.
struct ArmGuards {
  // inverse_kinematics_with_limits: the self pairs and the box, in the joint box of the IK.
  std::shared_ptr<const sk::Guard> ik;
  // set_target_joints: the box, and the self pairs when the self-collision clip is on.
  std::shared_ptr<const sk::Guard> target;
  // `target` for a move whose slide passes the joint limit margin: it keeps each joint that far inside its limits. Empty
  // with no bounds.
  std::shared_ptr<const sk::Guard> slide;
  // The control loops: the box alone.
  std::shared_ptr<const sk::Guard> box;
};

// The guards of `model` with `bounds`. The arm base takes the base pose of the bounds. A slide of a joint target keeps
// each joint `joint_limit_margin` rad inside its limits, or where the move starts when that is past the margin. Raises
// std::invalid_argument for a model whose joints are not the 7 of the FR3, for bounds on a model with no bounded part,
// and for a margin that is negative or leaves a joint no range.
inline ArmGuards make_arm_guards(const sk::ArmModel& model, const std::optional<WorkspaceBounds>& bounds,
                                 bool clip_self_collision, double joint_limit_margin = 0.0) {
  if (model.chain.joint_count() != 7) throw std::invalid_argument("the arm model must have the 7 joints of the FR3");
  sk::ArmModel placed = model;
  std::vector<sk::Plane> planes;
  if (bounds) {
    if (std::none_of(model.bodies.begin(), model.bodies.end(), [](const sk::Body& b) { return b.in_planes; }))
      throw std::invalid_argument("workspace bounds need an arm model with bounded parts");
    placed.base_pose.matrix() = bounds->base_pose();
    planes = bounds->sides();
  }
  sk::ArmModel no_self = placed;
  no_self.self.pairs.clear();
  sk::ArmModel ik = placed;
  ik.chain = in_ik_joint_box(placed.chain);
  sk::GuardParams params = fr3_guard_params();
  if (bounds) params.touch_speed = bounds->touch_speed();
  ArmGuards guards;
  guards.ik = std::make_shared<const sk::Guard>(ik, planes, params);
  if (bounds) guards.box = std::make_shared<const sk::Guard>(no_self, planes, params);
  if (clip_self_collision)
    guards.target = std::make_shared<const sk::Guard>(placed, planes, params);
  else
    guards.target = guards.box;
  sk::GuardParams inside = params;
  inside.joint_limit_margin = joint_limit_margin;
  const auto slide = std::make_shared<const sk::Guard>(clip_self_collision ? placed : no_self, planes, inside);
  if (bounds) guards.slide = slide;
  return guards;
}

// The guard of the self pairs of `model` alone: no side and no body. It has no pair with the self-collision clip off.
inline sk::Guard self_guard(sk::ArmModel model, bool clip_self_collision) {
  model.bodies.clear();
  if (!clip_self_collision) model.self.pairs.clear();
  return sk::Guard(std::move(model), {}, fr3_guard_params());
}

// `bounds` with no pad past a side: a pad allowance above 0 becomes 0, and a pad margin stays.
inline std::optional<WorkspaceBounds> with_no_pad_depth(const std::optional<WorkspaceBounds>& bounds) {
  if (!bounds) return std::nullopt;
  std::vector<Side> sides = bounds->sides();
  for (Side& side : sides) side.pad_allowance = std::min(side.pad_allowance, 0.0);
  return WorkspaceBounds(std::move(sides), bounds->base_pose(), bounds->touch_speed(), bounds->press_cap());
}

// The guards of each control loop for one box. A loop lets a pad past a side by the pad allowance of the side when it
// limits the press of the pad. The torque loop always does. The position loop does with a position press cap; with none
// a pad stops at each side there.
struct LoopGuards {
  ArmGuards position;
  ArmGuards torque;
};

inline LoopGuards make_loop_guards(const sk::ArmModel& model, const std::optional<WorkspaceBounds>& bounds,
                                   bool clip_self_collision, double joint_limit_margin = 0.0) {
  const bool limits_the_press = bounds && bounds->position_press_cap();
  return {make_arm_guards(model, limits_the_press ? bounds : with_no_pad_depth(bounds), clip_self_collision,
                          joint_limit_margin),
          make_arm_guards(model, bounds, clip_self_collision, joint_limit_margin)};
}

}  // namespace positronic_franka
