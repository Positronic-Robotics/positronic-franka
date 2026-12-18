// Checks franka_speed_curve.hpp, the one file that reads the FR3 joint speed curve from libfranka, against the linked
// libfranka, and the FR3 reference envelope against its header curve. Needs a libfranka install, Eigen, and the
// headers and tests of the shared kinematics core. The build job of .github/workflows/tests.yaml builds it against
// each supported libfranka.

#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "franka_speed_curve.hpp"
#include "fr3_arm.hpp"
#include "fr3_robot_model.hpp"
#include "fr3_speed_limits.hpp"
#include "reference_envelope.hpp"

namespace {

namespace sk = shared_kinematics;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

// A robot whose robot model is `model`; it counts the reads.
struct ModelOnly {
  std::string model;
  int reads = 0;
  std::string getRobotModel() {
    ++reads;
    return model;
  }
};

// The most difference of `curve` from the curve of the FR3 table, rad/s, on 20001 points from 0.1 rad below to 0.1 rad
// above the table range of each joint.
double most_difference_from_the_table(
    const std::function<void(const Eigen::VectorXd&, Eigen::VectorXd&, Eigen::VectorXd&)>& curve) {
  const sk::JointSpeedLimits table = fr3_speed_limits();
  const Eigen::VectorXd from = table.lower.array() - 0.1, to = table.upper.array() + 0.1;
  Eigen::VectorXd down(7), up(7), table_down(7), table_up(7);
  double most = 0.0;
  for (int i = 0; i <= 20000; ++i) {
    const Eigen::VectorXd q = from + (to - from) * (i / 20000.0);
    curve(q, down, up);
    sk::speed_limits_at(table, q, table_down, table_up);
    most = std::max({most, (down - table_down).cwiseAbs().maxCoeff(), (up - table_up).cwiseAbs().maxCoeff()});
  }
  return most;
}

void the_libfranka_header_curve_is_the_curve_of_the_shared_kinematics_fr3_table() {
  const double most = most_difference_from_the_table(positronic_franka::header_speed_curve);
  check(most <= 1e-12, "the header curve differs from the table curve by " + std::to_string(most) + " rad/s");
}

void the_fr3_reference_envelope_at_0_8_fits_the_libfranka_header_curve() {
  const sk::Chain chain = positronic_franka::fr3_chain();
  positronic_franka::checked_reference_envelope(fr3_speed_limits(), chain.lower_limits(), chain.upper_limits(),
                                                positronic_franka::header_speed_curve, 0.8);
}

#ifdef POSITRONIC_FRANKA_ROBOT_SPEED_CURVE
void a_robot_model_with_a_curve_gives_its_numbers_and_libfranka_computes_that_curve() {
  ModelOnly robot{fr3_robot_model(fr3_speed_limits())};
  const std::optional<sk::JointSpeedLimits> read = positronic_franka::robot_speed_limits(robot);
  check(read.has_value(), "a robot model with a curve gives none");
  const sk::JointSpeedLimits table = fr3_speed_limits();
  check(read->max_speed == table.max_speed && read->brake.accel == table.brake.accel &&
            read->brake.offset == table.brake.offset && read->lower == table.lower && read->upper == table.upper &&
            read->tolerance == table.tolerance,
        "the numbers read from the robot model are not those it holds");
  const franka::JointVelocityLimitsConfig config(robot.model);
  const double most = most_difference_from_the_table([&](const Eigen::VectorXd& q, Eigen::VectorXd& down,
                                                         Eigen::VectorXd& up) {
    std::array<double, 7> joints;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(joints.data()) = q;
    const std::array<double, 7> lower = config.getLowerJointVelocityLimits(joints);
    const std::array<double, 7> upper = config.getUpperJointVelocityLimits(joints);
    down = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(lower.data());
    up = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(upper.data());
  });
  check(most <= 1e-12, "libfranka's curve of the read numbers differs by " + std::to_string(most) + " rad/s");
}

void a_robot_model_with_no_curve_gives_none() {
  ModelOnly robot{fr3_robot_model(std::nullopt)};
  check(!positronic_franka::robot_speed_limits(robot).has_value(), "a robot model with no curve gives one");
}
#else
void libfranka_0_15_reads_no_curve_from_the_robot() {
  ModelOnly robot{fr3_robot_model(fr3_speed_limits())};
  check(!positronic_franka::robot_speed_limits(robot).has_value(), "libfranka 0.15 gives a robot curve");
  check(robot.reads == 0, "libfranka 0.15 reads the robot model");
}
#endif

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_libfranka_header_curve_is_the_curve_of_the_shared_kinematics_fr3_table",
       the_libfranka_header_curve_is_the_curve_of_the_shared_kinematics_fr3_table},
      {"the_fr3_reference_envelope_at_0_8_fits_the_libfranka_header_curve",
       the_fr3_reference_envelope_at_0_8_fits_the_libfranka_header_curve},
#ifdef POSITRONIC_FRANKA_ROBOT_SPEED_CURVE
      {"a_robot_model_with_a_curve_gives_its_numbers_and_libfranka_computes_that_curve",
       a_robot_model_with_a_curve_gives_its_numbers_and_libfranka_computes_that_curve},
      {"a_robot_model_with_no_curve_gives_none", a_robot_model_with_no_curve_gives_none},
#else
      {"libfranka_0_15_reads_no_curve_from_the_robot", libfranka_0_15_reads_no_curve_from_the_robot},
#endif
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
