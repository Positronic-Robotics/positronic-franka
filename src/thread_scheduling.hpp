#pragma once

// The scheduling policy and priority of a thread, read and set on the calling thread.

#include <pthread.h>
#include <sched.h>

#include <cstring>
#include <iostream>
#include <sstream>
#include <string>

namespace positronic_franka {

// The SCHED_FIFO priority of the control thread. libfranka asks for 99, the top; 80 keeps the kernel's own realtime
// threads above the loop. A process takes it where its RLIMIT_RTPRIO is 80 or more, for example under LimitRTPRIO=80
// in a systemd unit.
constexpr int CONTROL_THREAD_PRIORITY = 80;

struct ThreadScheduling {
  int policy = SCHED_OTHER;
  int priority = 0;
};

inline bool operator==(const ThreadScheduling& a, const ThreadScheduling& b) {
  return a.policy == b.policy && a.priority == b.priority;
}
inline bool operator!=(const ThreadScheduling& a, const ThreadScheduling& b) { return !(a == b); }

inline ThreadScheduling current_thread_scheduling() {
  ThreadScheduling s;
  sched_param param{};
  if (pthread_getschedparam(pthread_self(), &s.policy, &param) == 0) s.priority = param.sched_priority;
  return s;
}

// Returns 0, or the error number when the kernel refuses the change.
inline int set_current_thread_scheduling(const ThreadScheduling& s) {
  sched_param param{};
  param.sched_priority = s.priority;
  return pthread_setschedparam(pthread_self(), s.policy, &param);
}

inline std::string control_thread_priority_refused_message(int error) {
  std::ostringstream m;
  m << "Control loop: the control thread runs at normal priority, because the kernel refused SCHED_FIFO "
    << CONTROL_THREAD_PRIORITY << " (" << std::strerror(error) << "). Allow it with an RLIMIT_RTPRIO of "
    << CONTROL_THREAD_PRIORITY << " or more, for example LimitRTPRIO=" << CONTROL_THREAD_PRIORITY
    << " in a systemd unit";
  return m.str();
}

// Puts the scheduling of the calling thread back as it was at construction, when it goes out of scope.
class KeepThreadScheduling {
 public:
  KeepThreadScheduling() : kept_(current_thread_scheduling()) {}
  ~KeepThreadScheduling() {
    if (current_thread_scheduling() == kept_) return;
    if (const int error = set_current_thread_scheduling(kept_); error != 0) {
      std::cerr << "Robot: the calling thread keeps the scheduling that libfranka gave it, because the kernel refused "
                << "its own scheduling back (" << std::strerror(error) << ")" << std::endl;
    }
  }
  KeepThreadScheduling(const KeepThreadScheduling&) = delete;
  KeepThreadScheduling& operator=(const KeepThreadScheduling&) = delete;

 private:
  ThreadScheduling kept_;
};

}  // namespace positronic_franka
