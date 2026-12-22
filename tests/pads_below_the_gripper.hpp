#pragma once

#include <array>
#include <stdexcept>

#include <shared_kinematics/shared_kinematics.hpp>

#include "fr3_arm.hpp"
#include "impedance_law.hpp"
#include "workspace_bounds.hpp"

// The hand down, the flange 0.17 m over the base plane.
constexpr std::array<double, 7> HAND_DOWN = {0.0, 0.2, 0.0, -2.2, 0.0, 2.4, 0.7853981633974483};

// The FR3 with a gripper body that ends 45 mm above a pad point, so the pad can go a few cm past a desk.
inline shared_kinematics::ArmModel fr3_with_pads_below_the_gripper() {
  shared_kinematics::ArmModel model = positronic_franka::fr3_arm_model();
  for (const auto& c : model.self.capsules) model.bodies.push_back({c, shared_kinematics::Role::kRigid, c.link > 2});
  const int flange = positronic_franka::FR3_FLANGE_LINK;
  model.bodies.push_back({{"gripper", flange, {0, 0, 0.01}, {0, 0, 0.08}, 0.03}, shared_kinematics::Role::kRigid});
  model.bodies.push_back({{"pads", flange, {0, 0, 0.155}, {0, 0, 0.155}, 0.0}, shared_kinematics::Role::kPad});
  return model;
}

// The distance of the pad point of fr3_with_pads_below_the_gripper() over the plane of `bounds` at `q`, m.
inline double pad_height(const positronic_franka::WorkspaceBounds& bounds, const positronic_franka::Vector7d& q) {
  shared_kinematics::ArmModel model = fr3_with_pads_below_the_gripper();
  model.self.pairs.clear();
  model.base_pose.matrix() = bounds.base_pose();
  for (const auto& row : shared_kinematics::Guard(model, bounds.sides()).distances(q).planes)
    if (row.body == "pads") return row.distance;
  throw std::logic_error("the model has no pad");
}
