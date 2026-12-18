#pragma once

#include <iomanip>
#include <optional>
#include <sstream>
#include <string>

#include <shared_kinematics/speed_limits.hpp>

// The joints of an FR3 robot model in the URDF form that libfranka 0.21 reads its joint speed curve from: the curve
// of `curve`, or with none no curve, as a system before 5.9.0 gives.
inline std::string fr3_robot_model(const std::optional<shared_kinematics::JointSpeedLimits>& curve) {
  std::ostringstream out;
  out << std::setprecision(17) << "<robot name=\"fr3\">\n";
  for (int j = 0; j < 7; ++j) {
    out << "  <joint name=\"fr3_joint" << j + 1 << "\" type=\"revolute\">\n";
    if (curve) {
      out << "    <limit lower=\"" << curve->lower(j) << "\" upper=\"" << curve->upper(j) << "\" velocity=\""
          << curve->max_speed(j) << "\"/>\n    <position_based_velocity_limits velocity_offset=\""
          << curve->brake.offset(j) << "\" deceleration_limit=\"" << curve->brake.accel(j) << "\"/>\n";
    }
    out << "  </joint>\n";
  }
  out << "</robot>";
  return out.str();
}
