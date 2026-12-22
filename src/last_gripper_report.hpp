#pragma once

#include <chrono>
#include <mutex>

#include <shared_kinematics/shared_kinematics.hpp>

namespace positronic_franka {

// The last report of the gripper, which a caller gives from its own thread while a control loop reads it. The shared
// GripperReport says what the guards take from it.
class LastGripperReport {
 public:
  // The time that a report is made and read at, in s.
  static double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // The fingers are at `measured` and move to `commanded`. Raises std::invalid_argument for a value outside 0 to 1.
  void set(double measured, double commanded) {
    const shared_kinematics::GripperReport report(measured, commanded, now());
    std::lock_guard<std::mutex> lk(mutex_);  // one copy of three numbers
    report_ = report;
  }

  shared_kinematics::GripperReport get() const {
    std::lock_guard<std::mutex> lk(mutex_);  // one copy of three numbers
    return report_;
  }

  // Each opening that the fingers pass from now on their way to the commanded one.
  shared_kinematics::Opening to_commanded() const { return get().to_commanded(now()); }

 private:
  mutable std::mutex mutex_;
  shared_kinematics::GripperReport report_;
};

}  // namespace positronic_franka
