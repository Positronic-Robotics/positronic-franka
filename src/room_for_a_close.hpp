#pragma once

#include <algorithm>
#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include <shared_kinematics/shared_kinematics.hpp>

#include "pose_ik.hpp"

namespace positronic_franka {

// The least move of the hand off the sides, in the arm base frame, m, after which the gripper can go from the opening
// `measured` to the end of `motion` at joints `q` with no part deeper past its floor than now.
inline Eigen::Vector3d move_off_the_sides(const sk::Guard& guard, const Vector7d& q, const sk::Opening& measured,
                                          const sk::Opening& motion) {
  const std::vector<sk::PlaneDistance> now = guard.distances(q, {}, measured).planes;
  const std::vector<sk::PlaneDistance> closing = guard.distances(q, {}, motion).planes;
  const std::vector<sk::Plane>& sides = guard.planes();
  // Guard::distances gives the bounded parts of one side after another.
  const std::size_t parts = sides.empty() ? 0 : now.size() / sides.size();
  Eigen::Vector3d move = Eigen::Vector3d::Zero();
  for (std::size_t s = 0; s < sides.size(); ++s) {
    double lack = 0.0;
    for (std::size_t k = s * parts; k < (s + 1) * parts; ++k)
      lack = std::max(lack, std::min(now[k].floor, now[k].distance) - closing[k].distance);
    if (lack > guard.params().path_tolerance) move += lack * sides[s].n;
  }
  return guard.model().base_pose.linear().transpose() * move;
}

// The joints from `q` that move the flange by move_off_the_sides and keep its rotation. Empty when the gripper has room.
// `kinematics` gives the ToolKinematics of the flange in the arm base frame.
template <typename Kinematics>
std::optional<Vector7d> room_for_a_close(const Kinematics& kinematics, const sk::Guard& guard, const Vector7d& q,
                                         const sk::Opening& measured, const sk::Opening& motion) {
  const Eigen::Vector3d move = move_off_the_sides(guard, q, measured, motion);
  if (move.isZero()) return std::nullopt;
  const Eigen::Matrix4d flange = kinematics(q).pose;
  const Eigen::Quaterniond turn(Eigen::Matrix3d(flange.topLeftCorner<3, 3>()));
  Vector7d target;
  target << flange.topRightCorner<3, 1>() + move, turn.w(), turn.x(), turn.y(), turn.z();
  return solve_damped_pose_ik(kinematics, target, q, DAMPED_IK_TOLERANCE, DAMPED_IK_MAX_ITERATIONS,
                              DAMPED_IK_MIN_STEP, DAMPED_IK_DAMPING, /*nullspace_gain=*/0.0);
}

}  // namespace positronic_franka
