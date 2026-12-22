#pragma once

#include <chrono>
#include <mutex>
#include <stdexcept>

#include <shared_kinematics/shared_kinematics.hpp>

namespace positronic_franka {

// A gripper report older than this says nothing about where the fingers are now.
constexpr std::chrono::milliseconds GRIPPER_REPORT_FRESH_FOR{250};

// The gripper opening for the guards, from 0 (closed) to 1 (open), as the caller last reported it. Before the first
// report, and once the last one is too old, it is every opening. The calls take a lock, so a caller may report while a
// control loop reads.
class GripperOpening {
 public:
  using Clock = std::chrono::steady_clock;

  // The fingers are at `measured` and move to `commanded`. Raises std::invalid_argument for a value outside 0 to 1.
  void report(double measured, double commanded, Clock::time_point now = Clock::now()) {
    for (const double opening : {measured, commanded})
      if (!(opening >= 0.0 && opening <= 1.0))
        throw std::invalid_argument("a gripper opening must be from 0 (closed) to 1 (open)");
    std::lock_guard<std::mutex> lk(mutex_);
    measured_ = measured;
    commanded_ = commanded;
    fresh_until_ = now + GRIPPER_REPORT_FRESH_FOR;
  }

  // Whether a report is in force.
  bool known(Clock::time_point now = Clock::now()) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return now < fresh_until_;
  }

  // Where the fingers are now.
  shared_kinematics::Opening measured(Clock::time_point now = Clock::now()) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return now < fresh_until_ ? shared_kinematics::Opening(measured_) : shared_kinematics::Opening();
  }

  // Each opening that the fingers pass on their way to the commanded one.
  shared_kinematics::Opening to_commanded(Clock::time_point now = Clock::now()) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return now < fresh_until_ ? shared_kinematics::Opening(measured_, commanded_) : shared_kinematics::Opening();
  }

 private:
  mutable std::mutex mutex_;
  double measured_ = 0.0;
  double commanded_ = 0.0;
  Clock::time_point fresh_until_ = Clock::time_point::min();
};

}  // namespace positronic_franka
