#pragma once

#include <algorithm>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <shared_kinematics/shared_kinematics.hpp>

#include "pose_ik.hpp"

namespace positronic_franka {

// The shortest move x with normals * x >= least, where a row of `normals` is a unit vector. Empty when no move meets
// every row. It solves the dual on the box solver of the shared core: x = normals^T force, with each force 0 or more.
inline std::optional<Eigen::Vector3d> shortest_move(const Eigen::MatrixX3d& normals, const Eigen::VectorXd& least) {
  constexpr double kRidge = 1e-9;  // the dual of two parallel rows is singular
  constexpr double kSlack = 1e-5;  // m
  const Eigen::Index rows = least.size();
  const Eigen::VectorXd force = sk::minimize_on_box(
      normals * normals.transpose() + kRidge * Eigen::MatrixXd::Identity(rows, rows), -least,
      Eigen::VectorXd::Zero(rows), Eigen::VectorXd::Constant(rows, std::numeric_limits<double>::infinity()));
  const Eigen::Vector3d move = normals.transpose() * force;
  if (!((normals * move - least).minCoeff() >= -kSlack)) return std::nullopt;
  return move;
}

// The shortest move of the hand off the sides, in the arm base frame, m, after which the gripper can make `motion` at
// joints `q` with no part deeper past its floor than at the end of `before` where it is less deep. Empty when the
// gripper has room, and when no move makes room at every side.
inline std::optional<Eigen::Vector3d> move_off_the_sides(const sk::Guard& guard, const Vector7d& q,
                                                         const sk::Opening& before, const sk::Opening& motion) {
  std::vector<sk::PlaneDistance> now = guard.distances(q, {}, before.start).planes;
  const std::vector<sk::PlaneDistance> at_end = guard.distances(q, {}, before.end).planes;
  for (std::size_t k = 0; k < now.size(); ++k) now[k].distance = std::max(now[k].distance, at_end[k].distance);
  const std::vector<sk::PlaneDistance> closing = guard.distances(q, {}, motion).planes;
  if (now.empty()) return std::nullopt;
  const std::vector<sk::Plane>& sides = guard.planes();
  // Guard::distances gives the bounded parts of one side after another.
  const std::size_t parts = now.size() / sides.size();
  Eigen::MatrixX3d normals(sides.size(), 3);
  Eigen::VectorXd least = Eigen::VectorXd::Constant(sides.size(), -std::numeric_limits<double>::infinity());
  for (std::size_t s = 0; s < sides.size(); ++s) normals.row(s) = sides[s].n;
  for (std::size_t k = 0; k < now.size(); ++k)
    least(k / parts) =
        std::max(least(k / parts), std::min(now[k].floor, now[k].distance) - closing[k].distance);
  if (least.maxCoeff() <= guard.params().path_tolerance) return std::nullopt;
  const std::optional<Eigen::Vector3d> move = shortest_move(normals, least);
  if (!move) return std::nullopt;
  return guard.model().base_pose.linear().transpose() * *move;
}

// The joints from `q` that move the flange by move_off_the_sides and keep its rotation; empty as it is. `kinematics`
// gives the ToolKinematics of the flange in the arm base frame.
template <typename Kinematics>
std::optional<Vector7d> room_for_a_close(const Kinematics& kinematics, const sk::Guard& guard, const Vector7d& q,
                                         const sk::Opening& before, const sk::Opening& motion) {
  const std::optional<Eigen::Vector3d> move = move_off_the_sides(guard, q, before, motion);
  if (!move) return std::nullopt;
  const Eigen::Matrix4d flange = kinematics(q).pose;
  const Eigen::Quaterniond turn(Eigen::Matrix3d(flange.topLeftCorner<3, 3>()));
  Vector7d target;
  target << flange.topRightCorner<3, 1>() + *move, turn.w(), turn.x(), turn.y(), turn.z();
  return solve_damped_pose_ik(kinematics, target, q, DAMPED_IK_TOLERANCE, DAMPED_IK_MAX_ITERATIONS,
                              DAMPED_IK_MIN_STEP, DAMPED_IK_DAMPING, /*nullspace_gain=*/0.0);
}

}  // namespace positronic_franka
