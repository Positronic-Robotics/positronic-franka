// Checks the reference envelope check of Robot in robot.hpp on the fake libfranka in tests/fake_franka, whose robot
// model reports a joint speed curve as libfranka 0.21 reads it. Needs Eigen, the vendored Ruckig, and the headers and
// tests of the shared kinematics core. The robot-control-link job of .github/workflows/tests.yaml builds it.

#include <cstdlib>
#include <functional>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "fr3_speed_limits.hpp"
#include "robot.hpp"

namespace {

namespace sk = shared_kinematics;
using positronic_franka::InternalImpedance;
using positronic_franka::ReferenceEnvelopeError;
using positronic_franka::Robot;
using positronic_franka::SoftwareImpedance;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

franka::fake::Link& link() { return franka::fake::link(); }

Robot make_robot(std::optional<sk::JointSpeedLimits> limits = fr3_speed_limits(),
                 const positronic_franka::ControlMode& mode = InternalImpedance{}, double share = 0.8) {
  return Robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode, 0.1, std::nullopt, false, std::nullopt,
               std::move(limits), share);
}

// The FR3 table with the range of joint 3 1e-6 rad inside the FR3 joint range at its upper side.
sk::JointSpeedLimits curve_inside_the_joint_range() {
  sk::JointSpeedLimits curve = fr3_speed_limits();
  curve.upper(2) = positronic_franka::FR3_JOINT_UPPER_LIMITS[2] - 1e-6;
  return curve;
}

bool refuses(const std::function<void()>& run) {
  try {
    run();
  } catch (const ReferenceEnvelopeError&) {
    return true;
  }
  return false;
}

void the_first_software_impedance_mode_reads_the_robot_curve_once_per_robot() {
  link().reset();
  Robot robot = make_robot();
  check(link().robot_model_reads() == 0, "the start reads the robot model");
  robot.set_control_mode(SoftwareImpedance{});
  check(std::holds_alternative<SoftwareImpedance>(robot.control_mode()), "the torque loop mode is not in force");
  robot.set_control_mode(InternalImpedance{});
  SoftwareImpedance other;
  other.max_reference_speed[0] = 1.0;
  robot.set_control_mode(other);
  check(link().robot_model_reads() == 1,
        "the robot model is read " + std::to_string(link().robot_model_reads()) + " times, not once");
}

void a_robot_curve_range_inside_the_joint_range_refuses_software_impedance_and_keeps_the_mode() {
  link().reset();
  link().report_speed_curve(curve_inside_the_joint_range());
  Robot robot = make_robot();
  check(refuses([&] { robot.set_control_mode(SoftwareImpedance{}); }), "the torque loop mode is not refused");
  check(std::holds_alternative<InternalImpedance>(robot.control_mode()), "the refused mode is in force");
  check(refuses([&] { robot.set_control_mode(SoftwareImpedance{}); }), "a second try is not refused");
}

void a_robot_curve_with_other_numbers_than_the_table_passes_on_its_own_numbers() {
  link().reset();
  sk::JointSpeedLimits robot_curve = fr3_speed_limits();
  robot_curve.brake.offset << 0.25, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65;
  robot_curve.upper(2) = positronic_franka::FR3_JOINT_UPPER_LIMITS[2] + 4e-5;
  link().report_speed_curve(robot_curve);
  Robot robot = make_robot();
  robot.set_control_mode(SoftwareImpedance{});
  check(std::holds_alternative<SoftwareImpedance>(robot.control_mode()), "the torque loop mode is not in force");
}

void a_robot_model_with_no_curve_takes_the_header_curve_on_the_numbers_of_joint_speed_limits() {
  link().reset();
  link().report_speed_curve(std::nullopt);
  Robot robot = make_robot();
  robot.set_control_mode(SoftwareImpedance{});
  check(std::holds_alternative<SoftwareImpedance>(robot.control_mode()), "the table does not fit the header curve");
  sk::JointSpeedLimits faster = fr3_speed_limits();
  faster.brake.accel(4) *= 1.6;
  Robot fast = make_robot(faster);
  check(refuses([&] { fast.set_control_mode(SoftwareImpedance{}); }),
        "a table with a faster brake than the header curve is not refused");
}

void with_no_joint_speed_limits_no_curve_is_read() {
  link().reset();
  link().report_speed_curve(curve_inside_the_joint_range());
  Robot robot = make_robot(std::nullopt);
  robot.set_control_mode(SoftwareImpedance{});
  check(link().robot_model_reads() == 0, "the robot model is read with no joint speed limits");
}

void a_software_impedance_mode_at_the_start_is_checked_at_the_start() {
  link().reset();
  link().report_speed_curve(curve_inside_the_joint_range());
  check(refuses([] { make_robot(fr3_speed_limits(), SoftwareImpedance{}); }), "the start does not refuse the mode");
}

void a_share_above_0_8_or_a_table_of_other_joints_is_refused_at_the_start() {
  link().reset();
  sk::JointSpeedLimits six = fr3_speed_limits();
  six.max_speed.conservativeResize(6);
  for (const auto& start : std::vector<std::function<void()>>{[] { make_robot(fr3_speed_limits(), {}, 0.81); },
                                                              [&] { make_robot(six); }}) {
    try {
      start();
    } catch (const std::invalid_argument&) {
      continue;
    }
    throw Failure{"a bad start is not refused"};
  }
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_first_software_impedance_mode_reads_the_robot_curve_once_per_robot",
       the_first_software_impedance_mode_reads_the_robot_curve_once_per_robot},
      {"a_robot_curve_range_inside_the_joint_range_refuses_software_impedance_and_keeps_the_mode",
       a_robot_curve_range_inside_the_joint_range_refuses_software_impedance_and_keeps_the_mode},
      {"a_robot_curve_with_other_numbers_than_the_table_passes_on_its_own_numbers",
       a_robot_curve_with_other_numbers_than_the_table_passes_on_its_own_numbers},
      {"a_robot_model_with_no_curve_takes_the_header_curve_on_the_numbers_of_joint_speed_limits",
       a_robot_model_with_no_curve_takes_the_header_curve_on_the_numbers_of_joint_speed_limits},
      {"with_no_joint_speed_limits_no_curve_is_read", with_no_joint_speed_limits_no_curve_is_read},
      {"a_software_impedance_mode_at_the_start_is_checked_at_the_start",
       a_software_impedance_mode_at_the_start_is_checked_at_the_start},
      {"a_share_above_0_8_or_a_table_of_other_joints_is_refused_at_the_start",
       a_share_above_0_8_or_a_table_of_other_joints_is_refused_at_the_start},
  };
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      std::cout << "FAIL " << name << ": " << f.what << "\n";
      ++failed;
    } catch (const std::exception& e) {
      std::cout << "FAIL " << name << ": " << e.what() << "\n";
      ++failed;
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
