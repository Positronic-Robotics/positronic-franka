// Checks that a binding which waits for the control box or for the arm releases the GIL, so that the other Python
// threads run on. The test embeds Python, builds the _franka module on the fake libfranka in tests/fake_franka, and
// holds a recovery inside the call. A watchdog ends the hold after kHoldLimit, so a binding that keeps the GIL fails the
// test and does not hang it.

#include <pybind11/embed.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>

#include "bindings.cpp"

// Python reads and ends the hold through this module.
PYBIND11_EMBEDDED_MODULE(fake_link, m) {
  m.def("recovery_waits", [] { return franka::fake::link().recovery_waits(); });
  m.def("release_recovery", [] { franka::fake::link().release_recovery(); });
  m.def("guide", [](const std::array<double, 7>& dq) { franka::fake::link().guide(dq); });
}

namespace {

constexpr auto kHoldLimit = std::chrono::seconds(5);

// A Python thread runs recover_from_errors while the fake holds the recovery. The main thread sees the recovery
// wait only where the binding released the GIL.
constexpr const char* kRecoveryLeavesOtherThreadsRunning = R"(
import threading
import time

import _franka
import fake_link

robot = _franka.Robot('fake')
answers = []
worker = threading.Thread(target=lambda: answers.append(robot.recover_from_errors()), daemon=True)
worker.start()
seen_waiting = False
until = time.monotonic() + 3.0
while worker.is_alive() and time.monotonic() < until:
    if fake_link.recovery_waits():
        seen_waiting = True
        break
    time.sleep(0.001)
fake_link.release_recovery()
worker.join(timeout=5.0)
assert seen_waiting, 'no other Python thread ran while recover_from_errors waited for the control box'
assert answers == [True], answers
)";

// A Python thread starts a position move while the arm moves. The main thread brings the arm to rest during the wait
// for rest only where the binding released the GIL; otherwise the wait runs out and the move aborts.
constexpr const char* kWaitForRestLeavesOtherThreadsRunning = R"(
import threading
import time

import _franka
import fake_link

robot = _franka.Robot('fake')
target = list(robot.state().q)
target[0] += 0.05
fake_link.guide([0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0])
worker = threading.Thread(target=lambda: robot.set_target_joints(target), daemon=True)
worker.start()
time.sleep(0.2)
seen_waiting = worker.is_alive()
fake_link.guide([0.0] * 7)
worker.join(timeout=5.0)
goal = robot.goal()
robot.stop()
assert seen_waiting, 'no other Python thread ran while set_target_joints waited for the arm to come to rest'
assert goal.status != _franka.GoalStatus.ABORTED, goal.reason
)";

}  // namespace

int main() {
  PyImport_AppendInittab("_franka", &PyInit__franka);
  franka::fake::link().reset();
  franka::fake::link().hold_recovery();
  std::atomic<bool> finished{false};
  std::thread watchdog([&finished] {
    const auto until = std::chrono::steady_clock::now() + kHoldLimit;
    while (!finished.load() && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    franka::fake::link().release_recovery();
  });
  int failures = 0;
  {
    py::scoped_interpreter python;
    try {
      py::exec(kRecoveryLeavesOtherThreadsRunning);
      std::printf("PASS recover_from_errors releases the GIL while it waits\n");
    } catch (const py::error_already_set& e) {
      std::fprintf(stderr, "FAIL recover_from_errors releases the GIL while it waits: %s\n", e.what());
      ++failures;
    }
    try {
      py::exec(kWaitForRestLeavesOtherThreadsRunning);
      std::printf("PASS set_target_joints releases the GIL while it waits for rest\n");
    } catch (const py::error_already_set& e) {
      std::fprintf(stderr, "FAIL set_target_joints releases the GIL while it waits for rest: %s\n", e.what());
      ++failures;
    }
    finished.store(true);
    watchdog.join();
  }
  return failures;
}
