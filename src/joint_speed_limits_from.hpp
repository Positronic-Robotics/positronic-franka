#pragma once

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <shared_kinematics/speed_limits.hpp>

namespace positronic_franka {

namespace py = pybind11;
namespace sk = shared_kinematics;

// Reads joint speed limits from any object with the attributes of shared_kinematics.JointSpeedLimits, so that this
// module does not need to share pybind11 type data with the shared_kinematics module. The Robot checks the values.
inline sk::JointSpeedLimits joint_speed_limits_from(const py::handle& limits) {
  const py::object brake = limits.attr("brake");
  return {limits.attr("max_speed").cast<Eigen::VectorXd>(),
          {brake.attr("accel").cast<Eigen::VectorXd>(), brake.attr("offset").cast<Eigen::VectorXd>()},
          limits.attr("tolerance").cast<double>(),
          limits.attr("lower").cast<Eigen::VectorXd>(),
          limits.attr("upper").cast<Eigen::VectorXd>()};
}

}  // namespace positronic_franka
