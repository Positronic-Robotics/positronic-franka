#pragma once

// A stand-in for libfranka's franka/rate_limiting.h: the FR3 joint speed curve of the header, on the numbers of the
// shared kinematics FR3 table, deprecated as in libfranka 0.21.

#include <array>

#include <Eigen/Core>

#include "fr3_speed_limits.hpp"

namespace franka {

inline const std::array<double, 7> kJointVelocityLimitsTolerance = [] {
  std::array<double, 7> out;
  out.fill(fr3_speed_limits().tolerance);
  return out;
}();

namespace fake {

inline Eigen::VectorXd header_curve(const std::array<double, 7>& q, bool toward_upper) {
  Eigen::VectorXd down(7), up(7);
  shared_kinematics::speed_limits_at(fr3_speed_limits(), Eigen::Map<const Eigen::Matrix<double, 7, 1>>(q.data()),
                                     down, up);
  return toward_upper ? up : down;
}

}  // namespace fake

[[deprecated("Use Robot::getUpperJointVelocityLimits")]] inline std::array<double, 7> computeUpperLimitsJointVelocity(
    const std::array<double, 7>& q) {
  std::array<double, 7> out;
  Eigen::Map<Eigen::Matrix<double, 7, 1>>(out.data()) = fake::header_curve(q, true);
  return out;
}

[[deprecated("Use Robot::getLowerJointVelocityLimits")]] inline std::array<double, 7> computeLowerLimitsJointVelocity(
    const std::array<double, 7>& q) {
  std::array<double, 7> out;
  Eigen::Map<Eigen::Matrix<double, 7, 1>>(out.data()) = fake::header_curve(q, false);
  return out;
}

}  // namespace franka
