// Checks joint_speed_limits_from in joint_speed_limits_from.hpp on the FR3 joint speed table of the shared-kinematics
// package. Needs Eigen, the headers and tests of the shared kinematics core, the vendored pybind11, and a Python with
// the shared-kinematics package of the same core. The arm-model job of .github/workflows/tests.yaml builds it.

#include <cstdlib>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <pybind11/embed.h>

#include "fr3_speed_limits.hpp"
#include "joint_speed_limits_from.hpp"

namespace {

namespace py = pybind11;
namespace sk = shared_kinematics;
using positronic_franka::joint_speed_limits_from;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

bool same(const sk::JointSpeedLimits& a, const sk::JointSpeedLimits& b) {
  return a.max_speed == b.max_speed && a.brake.accel == b.brake.accel && a.brake.offset == b.brake.offset &&
         a.tolerance == b.tolerance && a.lower == b.lower && a.upper == b.upper;
}

py::object evaluated(const char* expression) {
  py::dict scope;
  py::exec(std::string("import types\nimport shared_kinematics as sk\nresult = ") + expression, scope);
  return scope["result"];
}

void the_fr3_table_of_the_package_reads_as_the_fr3_table_of_the_core() {
  const sk::JointSpeedLimits read = joint_speed_limits_from(evaluated("sk.arm_table('fr3').joint_speed.limits()"));
  check(same(read, fr3_speed_limits()), "the FR3 table of the package reads as other limits");
}

void an_object_with_the_attributes_of_joint_speed_limits_reads_as_one() {
  const sk::JointSpeedLimits read = joint_speed_limits_from(evaluated(R"(types.SimpleNamespace(
    max_speed=[2.62] * 7, brake=types.SimpleNamespace(accel=[6.0] * 7, offset=[0.3] * 7), tolerance=0.001,
    lower=[-2.0] * 7, upper=[2.0] * 7))"));
  check(read.max_speed == Eigen::VectorXd::Constant(7, 2.62) && read.brake.accel == Eigen::VectorXd::Constant(7, 6.0) &&
            read.brake.offset == Eigen::VectorXd::Constant(7, 0.3) && read.tolerance == 0.001 &&
            read.lower == Eigen::VectorXd::Constant(7, -2.0) && read.upper == Eigen::VectorXd::Constant(7, 2.0),
        "the attributes read as other limits");
}

void an_object_without_a_brake_is_refused() {
  try {
    joint_speed_limits_from(evaluated(
        "types.SimpleNamespace(max_speed=[2.62] * 7, tolerance=0.001, lower=[-2.0] * 7, upper=[2.0] * 7)"));
  } catch (const py::error_already_set& e) {
    if (e.matches(PyExc_AttributeError)) return;
    throw;
  }
  throw Failure{"an object without a brake reads as limits"};
}

}  // namespace

int main() {
  py::scoped_interpreter python;
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"the_fr3_table_of_the_package_reads_as_the_fr3_table_of_the_core",
       the_fr3_table_of_the_package_reads_as_the_fr3_table_of_the_core},
      {"an_object_with_the_attributes_of_joint_speed_limits_reads_as_one",
       an_object_with_the_attributes_of_joint_speed_limits_reads_as_one},
      {"an_object_without_a_brake_is_refused", an_object_without_a_brake_is_refused},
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
