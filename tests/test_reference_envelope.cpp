// Checks the reference envelope check of reference_envelope.hpp on curves that the shared kinematics core computes.
// Needs Eigen and the headers and tests of the shared kinematics core. The reference-envelope job of
// .github/workflows/tests.yaml builds it.

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "fr3_arm.hpp"
#include "fr3_speed_limits.hpp"
#include "reference_envelope.hpp"

namespace {

namespace sk = shared_kinematics;
using positronic_franka::checked_reference_envelope;
using positronic_franka::ReferenceEnvelopeError;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

const Eigen::VectorXd& fr3_lower() {
  static const Eigen::VectorXd lower = positronic_franka::fr3_chain().lower_limits();
  return lower;
}

const Eigen::VectorXd& fr3_upper() {
  static const Eigen::VectorXd upper = positronic_franka::fr3_chain().upper_limits();
  return upper;
}

// The curve of `limits`, as the robot reports it.
std::function<void(const Eigen::VectorXd&, Eigen::VectorXd&, Eigen::VectorXd&)> curve_of(sk::JointSpeedLimits limits) {
  return [limits](const Eigen::VectorXd& q, Eigen::VectorXd& down, Eigen::VectorXd& up) {
    sk::speed_limits_at(limits, q, down, up);
  };
}

// The message of the ReferenceEnvelopeError that `run` raises.
std::string envelope_error(const std::function<void()>& run) {
  try {
    run();
  } catch (const ReferenceEnvelopeError& e) {
    return e.what();
  }
  throw Failure{"no ReferenceEnvelopeError"};
}

void contains(const std::string& text, const std::string& part) {
  check(text.find(part) != std::string::npos, "'" + text + "' does not name '" + part + "'");
}

void the_fr3_table_at_0_8_gives_its_envelope_and_fits_its_curve() {
  const sk::JointSpeedLimits table = fr3_speed_limits();
  const sk::RateLimits envelope = checked_reference_envelope(table, fr3_lower(), fr3_upper(), curve_of(table), 0.8);
  check(envelope.lower == fr3_lower() && envelope.upper == fr3_upper(), "the envelope has another joint range");
  check(envelope.caps.max_dt == positronic_franka::REFERENCE_MAX_DT, "the envelope counts another late tick");
  check(envelope.caps.brake.has_value(), "the envelope has no range brake");
  for (int j = 0; j < 7; ++j) {
    const std::string joint = " of joint " + std::to_string(j + 1);
    check(std::isinf(envelope.caps.max_accel(j)), "the envelope caps the acceleration" + joint);
    check(std::abs(envelope.caps.max_speed(j) - 0.8 * (table.max_speed(j) - table.tolerance)) < 1e-15,
          "the speed cap is not 0.8 of the curve cap" + joint);
    check(std::abs(envelope.caps.brake->accel(j) - 0.64 * table.brake.accel(j)) < 1e-14,
          "the brake accel is not 0.8^2 of the curve accel" + joint);
    check(std::abs(envelope.caps.brake->offset(j) - 0.8 * (table.brake.offset(j) + table.tolerance)) < 1e-15,
          "the brake offset is not 0.8 of the curve offset and tolerance" + joint);
  }
}

void a_brake_faster_than_the_curve_is_refused_with_the_joint_and_side() {
  sk::JointSpeedLimits faster = fr3_speed_limits();
  faster.brake.accel(2) *= 1.6;
  const std::string what = envelope_error(
      [&] { checked_reference_envelope(faster, fr3_lower(), fr3_upper(), curve_of(fr3_speed_limits()), 0.8); });
  contains(what, "FR3 joint 3");
  contains(what, "of the joint speed curve, above the share 0.8");
}

void a_joint_range_past_the_curve_range_is_refused() {
  Eigen::VectorXd upper = fr3_upper();
  upper(3) = fr3_speed_limits().upper(3) + 1e-6;
  const std::string what = envelope_error([&] {
    checked_reference_envelope(fr3_speed_limits(), fr3_lower(), upper, curve_of(fr3_speed_limits()), 0.8);
  });
  contains(what, "FR3 joint 4");
  contains(what, "is not inside it");
}

void the_grid_spacing_is_at_most_half_the_least_inset_of_the_joint_range() {
  check(positronic_franka::envelope_points(fr3_speed_limits(), fr3_lower(), fr3_upper()) ==
            positronic_franka::ENVELOPE_LEAST_POINTS,
        "the FR3 table, 3.6 mrad or more outside the FR3 range, needs more than the least grid");
  sk::JointSpeedLimits near = fr3_speed_limits();
  near.upper(2) = fr3_upper()(2) + 4e-5;
  const int points = positronic_franka::envelope_points(near, fr3_lower(), fr3_upper());
  const double spacing = (fr3_upper() - fr3_lower()).maxCoeff() / (points - 1);
  check(spacing <= 2e-5, "a spacing of " + std::to_string(spacing) + " rad is above half of a 0.04 mrad inset");
  check(points < 400000, "the grid of a 0.04 mrad inset has " + std::to_string(points) + " points");
}

void a_joint_range_too_near_a_curve_side_for_a_grid_is_refused() {
  sk::JointSpeedLimits near = fr3_speed_limits();
  near.lower(5) = fr3_lower()(5) - 1e-7;
  contains(envelope_error([&] { positronic_franka::envelope_points(near, fr3_lower(), fr3_upper()); }),
           "FR3 joint 6");
}

void a_curve_that_falls_with_the_distance_to_a_side_is_refused() {
  const sk::JointSpeedLimits table = fr3_speed_limits();
  const auto mirrored = [&](const Eigen::VectorXd& q, Eigen::VectorXd& down, Eigen::VectorXd& up) {
    sk::speed_limits_at(table, fr3_lower() + fr3_upper() - q, down, up);
  };
  contains(envelope_error([&] { checked_reference_envelope(table, fr3_lower(), fr3_upper(), mirrored, 0.8); }),
           "falls with the distance to a side");
}

// A robot whose curve has other numbers than the table: larger offsets, a wider range, and joint 3 0.04 mrad outside
// the FR3 range.
void a_robot_curve_with_its_own_numbers_passes_on_a_grid_of_its_least_inset() {
  sk::JointSpeedLimits robot = fr3_speed_limits();
  robot.brake.offset << 0.25, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65;
  robot.lower = fr3_lower().array() - 0.15;
  robot.upper = fr3_upper().array() + 0.15;
  robot.upper(2) = fr3_upper()(2) + 4e-5;
  const auto start = std::chrono::steady_clock::now();
  checked_reference_envelope(robot, fr3_lower(), fr3_upper(), curve_of(robot), 0.8);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::cout << "a check on a 0.04 mrad inset took " << seconds << " s\n";
  check(seconds < 10.0, "a check on a 0.04 mrad inset took " + std::to_string(seconds) + " s");
}

void a_share_outside_0_to_0_8_is_refused() {
  check(positronic_franka::checked_reference_share(0.8) == 0.8, "a share of 0.8 is refused");
  check(positronic_franka::checked_reference_share(0.5) == 0.5, "a share of 0.5 is refused");
  for (const double share : {0.81, 1.0, 0.0, -0.5, std::numeric_limits<double>::quiet_NaN()}) {
    try {
      positronic_franka::checked_reference_share(share);
    } catch (const std::invalid_argument&) {
      continue;
    }
    throw Failure{"a share of " + std::to_string(share) + " is not refused"};
  }
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_fr3_table_at_0_8_gives_its_envelope_and_fits_its_curve",
       the_fr3_table_at_0_8_gives_its_envelope_and_fits_its_curve},
      {"a_brake_faster_than_the_curve_is_refused_with_the_joint_and_side",
       a_brake_faster_than_the_curve_is_refused_with_the_joint_and_side},
      {"a_joint_range_past_the_curve_range_is_refused", a_joint_range_past_the_curve_range_is_refused},
      {"the_grid_spacing_is_at_most_half_the_least_inset_of_the_joint_range",
       the_grid_spacing_is_at_most_half_the_least_inset_of_the_joint_range},
      {"a_joint_range_too_near_a_curve_side_for_a_grid_is_refused",
       a_joint_range_too_near_a_curve_side_for_a_grid_is_refused},
      {"a_curve_that_falls_with_the_distance_to_a_side_is_refused",
       a_curve_that_falls_with_the_distance_to_a_side_is_refused},
      {"a_robot_curve_with_its_own_numbers_passes_on_a_grid_of_its_least_inset",
       a_robot_curve_with_its_own_numbers_passes_on_a_grid_of_its_least_inset},
      {"a_share_outside_0_to_0_8_is_refused", a_share_outside_0_to_0_8_is_refused},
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
