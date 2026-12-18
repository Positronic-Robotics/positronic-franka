#pragma once

// The one file that reads the FR3 joint speed curve from libfranka. libfranka 0.21 deprecates the header functions
// of the curve for the curve that the robot reports (system 5.9.0 and later); libfranka 0.15 has only the header.

#include <algorithm>
#include <array>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>

#include <franka/rate_limiting.h>
#if __has_include(<franka/joint_velocity_limits.h>)
#include <franka/joint_velocity_limits.h>
#define POSITRONIC_FRANKA_ROBOT_SPEED_CURVE 1
#endif

#include <Eigen/Core>
#include <shared_kinematics/speed_limits.hpp>

namespace positronic_franka {

namespace sk = shared_kinematics;

// The curve of the header of the linked libfranka at the joints q (7,): the most speed toward lower (down) and toward
// upper (up), rad/s, as sk::speed_limits_at gives it.
inline void header_speed_curve(const Eigen::VectorXd& q, Eigen::VectorXd& down, Eigen::VectorXd& up) {
  std::array<double, 7> joints;
  Eigen::Map<Eigen::Matrix<double, 7, 1>>(joints.data()) = q;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::array<double, 7> lower = franka::computeLowerLimitsJointVelocity(joints);
  const std::array<double, 7> upper = franka::computeUpperLimitsJointVelocity(joints);
#pragma GCC diagnostic pop
  down = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(lower.data());
  up = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(upper.data());
}

#ifdef POSITRONIC_FRANKA_ROBOT_SPEED_CURVE
// The numbers of a curve that libfranka read from a robot model.
inline sk::JointSpeedLimits speed_limits_from(const franka::JointVelocityLimitsConfig& config) {
  constexpr int n = franka::JointVelocityLimitsConfig::kNumJoints;
  sk::JointSpeedLimits out{Eigen::VectorXd(n),
                           {Eigen::VectorXd(n), Eigen::VectorXd(n)},
                           *std::max_element(franka::kJointVelocityLimitsTolerance.begin(),
                                             franka::kJointVelocityLimitsTolerance.end()),
                           Eigen::VectorXd(n),
                           Eigen::VectorXd(n)};
  for (int j = 0; j < n; ++j) {
    const franka::PositionBasedJointVelocityLimitConstants& joint = config[static_cast<std::size_t>(j)];
    out.max_speed(j) = joint.max_velocity;
    out.brake.accel(j) = joint.deceleration_limit;
    out.brake.offset(j) = joint.velocity_offset;
    out.lower(j) = joint.lower_position_limit;
    out.upper(j) = joint.upper_position_limit;
  }
  return out;
}
#endif

// The curve that `robot` reports in its robot model, or none where libfranka or the robot gives none: libfranka 0.15,
// or a robot model with no curve (a system before 5.9.0). An error of the robot model call reaches the caller.
template <class Robot>
std::optional<sk::JointSpeedLimits> robot_speed_limits([[maybe_unused]] Robot& robot) {
#ifdef POSITRONIC_FRANKA_ROBOT_SPEED_CURVE
  const std::string model = robot.getRobotModel();
  try {
    return speed_limits_from(franka::JointVelocityLimitsConfig(model));
  } catch (const std::runtime_error& e) {
    // The header curve of the linked libfranka is the curve of such a system.
    std::cerr << "Reference envelope: the robot model has no joint speed curve (" << e.what()
              << "); the check takes the curve of the libfranka header" << std::endl;
    return std::nullopt;
  }
#else
  return std::nullopt;
#endif
}

}  // namespace positronic_franka
