#pragma once

// A stand-in for libfranka 0.21's franka/joint_velocity_limits.h: the joint speed curve that a robot model gives. It
// reads the robot model that the fake Robot writes, and throws as libfranka does where a joint has no curve.

#include <array>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace franka {

struct PositionBasedJointVelocityLimitConstants {
  double max_velocity = 0;
  double velocity_offset = 0;
  double deceleration_limit = 0;
  double upper_position_limit = 0;
  double lower_position_limit = 0;
};

class JointVelocityLimitsConfig {
 public:
  static constexpr int kNumJoints = 7;

  explicit JointVelocityLimitsConfig(const std::string& urdf) {
    for (int j = 0; j < kNumJoints; ++j) {
      const std::string name = "fr3_joint" + std::to_string(j + 1);
      const std::size_t start = urdf.find("name=\"" + name + "\"");
      if (start == std::string::npos) throw std::runtime_error("Missing required joints: " + name);
      const std::string joint = urdf.substr(start, urdf.find("</joint>", start) - start);
      if (joint.find("<position_based_velocity_limits") == std::string::npos)
        throw std::runtime_error("Missing <position_based_velocity_limits> element for joint: " + name);
      joint_params_[static_cast<std::size_t>(j)] = {attribute_(joint, "velocity"), attribute_(joint, "velocity_offset"),
                                                    attribute_(joint, "deceleration_limit"),
                                                    attribute_(joint, "upper"), attribute_(joint, "lower")};
    }
  }

  const PositionBasedJointVelocityLimitConstants& operator[](std::size_t joint_index) const {
    return joint_params_[joint_index];
  }

 private:
  static double attribute_(const std::string& element, const std::string& name) {
    const std::string key = " " + name + "=\"";
    const std::size_t at = element.find(key);
    if (at == std::string::npos) throw std::runtime_error("Missing '" + name + "' attribute");
    return std::stod(element.substr(at + key.size()));
  }

  std::array<PositionBasedJointVelocityLimitConstants, kNumJoints> joint_params_;
};

}  // namespace franka
