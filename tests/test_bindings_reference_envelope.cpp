// Checks the Python surface of the torque loop reference: the joint_speed_limits and reference_share arguments of
// Robot, ReferenceEnvelopeError, reference_travel_s and the reference counts of the state. The test embeds Python and
// builds the _franka module on the fake libfranka in tests/fake_franka. The bindings-gil job of
// .github/workflows/tests.yaml builds it.

#include <pybind11/embed.h>

#include <cstdlib>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "bindings.cpp"
#include "fr3_speed_limits.hpp"

// Python sets the curve of the fake robot model and reads the FR3 table through this module.
PYBIND11_EMBEDDED_MODULE(fake_link, m) {
  m.def("reset", [] { franka::fake::link().reset(); });
  m.def("report_joint_3_range_inside_the_fr3_range", [] {
    sk::JointSpeedLimits curve = fr3_speed_limits();
    curve.upper(2) = positronic_franka::FR3_JOINT_UPPER_LIMITS[2] - 1e-6;
    franka::fake::link().report_speed_curve(curve);
  });
  m.def("fr3_speed_limits", [] {
    const sk::JointSpeedLimits t = fr3_speed_limits();
    const py::object ns = py::module_::import("types").attr("SimpleNamespace");
    return ns(py::arg("max_speed") = t.max_speed, py::arg("brake") = ns(py::arg("accel") = t.brake.accel,
                                                                        py::arg("offset") = t.brake.offset),
              py::arg("tolerance") = t.tolerance, py::arg("lower") = t.lower, py::arg("upper") = t.upper);
  });
}

namespace {

constexpr const char* kPrelude = R"(
import _franka
import fake_link
fake_link.reset()
limits = fake_link.fr3_speed_limits()
)";

const std::vector<std::pair<std::string, std::string>> kCases = {
    {"a_reference_share_above_0_8_raises_value_error", R"(
try:
    _franka.Robot('fake', joint_speed_limits=limits, reference_share=0.81)
except ValueError:
    pass
else:
    raise AssertionError('a share of 0.81 is not refused')
)"},
    {"a_mode_that_does_not_fit_the_robot_curve_raises_reference_envelope_error_not_runtime_error", R"(
assert not issubclass(_franka.ReferenceEnvelopeError, RuntimeError)
fake_link.report_joint_3_range_inside_the_fr3_range()
robot = _franka.Robot('fake', joint_speed_limits=limits)
try:
    robot.set_control_mode(_franka.SoftwareImpedance())
except _franka.ReferenceEnvelopeError as e:
    assert 'FR3 joint 3' in str(e), str(e)
else:
    raise AssertionError('the torque loop mode is not refused')
assert robot.control_mode == _franka.InternalImpedance(), robot.control_mode
)"},
    {"a_mode_that_fits_the_robot_curve_is_in_force", R"(
robot = _franka.Robot('fake', joint_speed_limits=limits)
robot.set_control_mode(_franka.SoftwareImpedance())
assert isinstance(robot.control_mode, _franka.SoftwareImpedance), robot.control_mode
)"},
    {"the_travel_time_of_a_mode_and_the_reference_counts_reach_python", R"(
robot = _franka.Robot('fake', joint_speed_limits=limits)
q = robot.state().q
target = q.copy()
target[0] -= 0.3
fast = robot.reference_travel_s(q, target, _franka.SoftwareImpedance())
slow = robot.reference_travel_s(q, target, _franka.SoftwareImpedance(max_reference_speed=[1.0] * 7))
assert abs(fast - 0.2) < 1.5e-3 and abs(slow - 0.3) < 1.5e-3, (fast, slow)
st = robot.state()
assert list(st.reference_braked_ticks) == [0] * 7 and list(st.reference_band_clamps) == [0] * 7
)"},
};

}  // namespace

int main() {
  PyImport_AppendInittab("_franka", &PyInit__franka);
  py::scoped_interpreter python;
  int failed = 0;
  for (const auto& [name, body] : kCases) {
    try {
      py::dict scope;
      py::exec(std::string(kPrelude) + body, scope);
      std::cout << "PASS " << name << "\n";
    } catch (const std::exception& e) {
      std::cout << "FAIL " << name << ": " << e.what() << "\n";
      ++failed;
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
