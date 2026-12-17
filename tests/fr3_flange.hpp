#pragma once

#include <array>

#include "pose_ik.hpp"

// The FR3 flange (link8, the robot's kFlange) and the zero Jacobian there, from Franka's modified DH parameters.
inline positronic_franka::ToolKinematics fr3_flange(const positronic_franka::Vector7d& q) {
  constexpr double kPi = 3.14159265358979323846;
  const std::array<double, 8> a = {0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0};
  const std::array<double, 8> d = {0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107};
  const std::array<double, 8> alpha = {0, -kPi / 2, kPi / 2, kPi / 2, -kPi / 2, kPi / 2, kPi / 2, 0};
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  std::array<Eigen::Vector3d, 7> axis, origin;
  for (int i = 0; i < 8; ++i) {
    T = T * Eigen::AngleAxisd(alpha[i], Eigen::Vector3d::UnitX()) * Eigen::Translation3d(a[i], 0, 0) *
        Eigen::AngleAxisd(i < 7 ? q(i) : 0.0, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(0, 0, d[i]);
    if (i < 7) {
      axis[i] = T.linear().col(2);
      origin[i] = T.translation();
    }
  }
  positronic_franka::ToolKinematics k{T.matrix(), positronic_franka::SpatialJacobian::Zero()};
  for (int i = 0; i < 7; ++i) {
    k.jacobian.block<3, 1>(0, i) = axis[i].cross(T.translation() - origin[i]);
    k.jacobian.block<3, 1>(3, i) = axis[i];
  }
  return k;
}

// The pose of T as (tx, ty, tz, qw, qx, qy, qz).
inline positronic_franka::Vector7d pose_wxyz(const Eigen::Matrix4d& T) {
  const Eigen::Quaterniond quat(Eigen::Matrix3d(T.block<3, 3>(0, 0)));
  positronic_franka::Vector7d pose;
  pose << T.block<3, 1>(0, 3), quat.w(), quat.x(), quat.y(), quat.z();
  return pose;
}
