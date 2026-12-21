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
  // The control loops: the box alone.
  std::shared_ptr<const sk::Guard> box;
};

// `chain` with each joint limit inside FR3_JOINT_LOWER_LIMITS to IK_JOINT_UPPER_LIMITS, so a slide keeps joint 4 at or
// below its IK bound.
inline sk::Chain in_ik_joint_box(const sk::Chain& chain) {
  std::vector<sk::Link> links = chain.links();
  for (sk::Link& link : links)
    if (link.joint >= 0) {
      const auto j = static_cast<size_t>(link.joint);
      link.lower = std::max(link.lower, FR3_JOINT_LOWER_LIMITS[j]);
      link.upper = std::min(link.upper, IK_JOINT_UPPER_LIMITS[j]);
    }
  return sk::Chain(std::move(links));
}

// The guards of `model` with `bounds`. The arm base takes the base pose of the bounds. Raises std::invalid_argument
// for a model whose joints are not the 7 of the FR3, and for bounds on a model with no bounded part.
inline ArmGuards make_arm_guards(const sk::ArmModel& model, const std::optional<WorkspaceBounds>& bounds,
                                 bool clip_self_collision) {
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
  return guards;
}

// `bounds` with no pad past a side: a pad allowance above 0 becomes 0, and a pad margin stays.
inline std::optional<WorkspaceBounds> with_no_pad_depth(const std::optional<WorkspaceBounds>& bounds) {
  if (!bounds) return std::nullopt;
  std::vector<Side> sides = bounds->sides();
  for (Side& side : sides) side.pad_allowance = std::min(side.pad_allowance, 0.0);
  return WorkspaceBounds(std::move(sides), bounds->base_pose(), bounds->touch_speed(), bounds->press_cap());
}

// The guards of each control loop for one box. The position loop is stiff, so there a pad stops at each side. The
// torque loop lets a pad past a side by the pad allowance of the side.
struct LoopGuards {
  ArmGuards position;
  ArmGuards torque;
  // The box of the bounds, with the pad allowance of each side: both loops report the deepest pass past it.
  std::shared_ptr<const sk::Guard> depth;
};

inline LoopGuards make_loop_guards(const sk::ArmModel& model, const std::optional<WorkspaceBounds>& bounds,
                                   bool clip_self_collision) {
  ArmGuards torque = make_arm_guards(model, bounds, clip_self_collision);
  std::shared_ptr<const sk::Guard> depth = torque.box;
  return {make_arm_guards(model, with_no_pad_depth(bounds), clip_self_collision), std::move(torque), std::move(depth)};
}

}  // namespace positronic_franka
