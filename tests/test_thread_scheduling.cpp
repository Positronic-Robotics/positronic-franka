// Checks the scheduling of the threads of Robot in robot.hpp, on the fake libfranka in tests/fake_franka. The fake
// raises the thread that builds its Robot to the top SCHED_FIFO priority where the process may, as libfranka 0.21
// does. Built as test_robot_control_link, and run once for each case of RLIMIT_RTPRIO:
//   ./test_thread_scheduling refused   # sets its own RLIMIT_RTPRIO to 0 first; fails as root
//   ./test_thread_scheduling allowed   # needs an RLIMIT_RTPRIO of 80 or more, for example after
//                                      # `sudo prlimit --pid $$ --rtprio=99:99` in the shell that runs it

#include <sys/resource.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot.hpp"
#include "thread_scheduling.hpp"

namespace {

using positronic_franka::CONTROL_THREAD_PRIORITY;
using positronic_franka::ControlMode;
using positronic_franka::InternalImpedance;
using positronic_franka::Robot;
using positronic_franka::SoftwareImpedance;
using positronic_franka::ThreadScheduling;
using positronic_franka::Vector7d;
using Clock = std::chrono::steady_clock;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

std::string text_of(const ThreadScheduling& s) {
  const std::string policy = s.policy == SCHED_FIFO ? "SCHED_FIFO" : s.policy == SCHED_OTHER ? "SCHED_OTHER" : "policy";
  return policy + " " + std::to_string(s.priority);
}

const ThreadScheduling CONTROL_THREAD{SCHED_FIFO, CONTROL_THREAD_PRIORITY};
const ThreadScheduling NORMAL{SCHED_OTHER, 0};
const std::string REFUSED_LINE = positronic_franka::control_thread_priority_refused_message(EPERM);

franka::fake::Link& link() { return franka::fake::link(); }

ThreadScheduling control_call_scheduling() {
  const auto [policy, priority] = link().control_call_scheduling();
  return {policy, priority};
}

// Whether a new thread of this process may take `s`. The calling thread keeps its own scheduling.
bool may_take(const ThreadScheduling& s) {
  int error = 0;
  std::thread([&] { error = positronic_franka::set_current_thread_scheduling(s); }).join();
  return error == 0;
}

ThreadScheduling scheduling_of_a_new_thread() {
  ThreadScheduling s;
  std::thread([&] { s = positronic_franka::current_thread_scheduling(); }).join();
  return s;
}

// What the Robot writes to std::cerr while this lives. Only the control threads write; each is joined before a read.
class CapturedErrors {
 public:
  CapturedErrors() : old_(std::cerr.rdbuf(text_.rdbuf())) {}
  ~CapturedErrors() { std::cerr.rdbuf(old_); }
  int count(const std::string& part) const {
    const std::string all = text_.str();
    int n = 0;
    for (auto at = all.find(part); at != std::string::npos; at = all.find(part, at + part.size())) ++n;
    return n;
  }

 private:
  std::ostringstream text_;
  std::streambuf* old_;
};

// Starts a loop with a move of joint 1, waits for its control call and stops the loop, which joins its thread. The fake
// torque loop does not move the joints, so no move is waited for.
void run_a_loop(Robot& robot, double rad) {
  const int returns = link().control_returns();
  Vector7d target = Eigen::Map<const Vector7d>(link().state().q.data());
  target(0) += rad;
  robot.set_target_joints(target);
  const auto give_up = Clock::now() + std::chrono::seconds(3);
  while (link().state().robot_mode != franka::RobotMode::kMove && Clock::now() < give_up) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  robot.stop();
  check(link().control_returns() == returns + 1, "the loop ran its control call: " + robot.goal().reason);
}

void the_thread_that_builds_the_robot_and_its_later_threads_keep_their_scheduling() {
  link().reset();
  const ThreadScheduling before = positronic_franka::current_thread_scheduling();
  Robot robot("fake");
  const ThreadScheduling after = positronic_franka::current_thread_scheduling();
  check(after == before, "the thread that builds the Robot keeps " + text_of(before) + ", not " + text_of(after));
  const ThreadScheduling later = scheduling_of_a_new_thread();
  check(later == before, "a thread that it starts later runs at " + text_of(before) + ", not " + text_of(later));
}

void check_each_loop_runs_at(const ThreadScheduling& want, int refusals_reported) {
  for (const ControlMode& mode : {ControlMode{InternalImpedance{}}, ControlMode{SoftwareImpedance{}}}) {
    const std::string loop = std::holds_alternative<InternalImpedance>(mode) ? "position loop" : "torque loop";
    link().reset();
    const CapturedErrors errors;
    {
      Robot robot("fake", franka::RealtimeConfig::kIgnore, 1.0, mode);
      run_a_loop(robot, 0.1);
      const ThreadScheduling first = control_call_scheduling();
      check(first == want, "the first " + loop + " runs at " + text_of(want) + ", not " + text_of(first));
      run_a_loop(robot, -0.1);
      const ThreadScheduling second = control_call_scheduling();
      check(second == want, "the second " + loop + " runs at " + text_of(want) + ", not " + text_of(second));
    }
    check(errors.count(REFUSED_LINE) == refusals_reported,
          "one Robot with two " + loop + "s reports a refused priority " + std::to_string(refusals_reported) +
              " times, not " + std::to_string(errors.count(REFUSED_LINE)));
  }
}

void with_realtime_priority_allowed_each_loop_runs_at_the_control_thread_priority() {
  check_each_loop_runs_at(CONTROL_THREAD, 0);
}

void with_realtime_priority_refused_each_loop_runs_on_at_normal_priority_and_the_refusal_is_reported_once() {
  check_each_loop_runs_at(NORMAL, 1);
}

int run(const std::vector<std::pair<std::string, std::function<void()>>>& tests) {
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      std::cout << "FAIL " << name << ": " << f.what << "\n";
      ++failed;
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string mode = argc == 2 ? argv[1] : "";
  if (mode == "refused") {
    const rlimit none{0, 0};
    setrlimit(RLIMIT_RTPRIO, &none);
    if (may_take({SCHED_FIFO, 1})) {
      std::cout << "FAIL the process may still take realtime priority with RLIMIT_RTPRIO 0; run it as an ordinary user\n";
      return EXIT_FAILURE;
    }
    return run({
        {"the_thread_that_builds_the_robot_and_its_later_threads_keep_their_scheduling",
         the_thread_that_builds_the_robot_and_its_later_threads_keep_their_scheduling},
        {"with_realtime_priority_refused_each_loop_runs_on_at_normal_priority_and_the_refusal_is_reported_once",
         with_realtime_priority_refused_each_loop_runs_on_at_normal_priority_and_the_refusal_is_reported_once},
    });
  }
  if (mode == "allowed") {
    if (!may_take(CONTROL_THREAD)) {
      std::cout << "FAIL the process may not take " << text_of(CONTROL_THREAD) << "; raise its RLIMIT_RTPRIO to "
                << CONTROL_THREAD_PRIORITY << " or more\n";
      return EXIT_FAILURE;
    }
    return run({
        {"the_thread_that_builds_the_robot_and_its_later_threads_keep_their_scheduling",
         the_thread_that_builds_the_robot_and_its_later_threads_keep_their_scheduling},
        {"with_realtime_priority_allowed_each_loop_runs_at_the_control_thread_priority",
         with_realtime_priority_allowed_each_loop_runs_at_the_control_thread_priority},
    });
  }
  std::cout << "usage: test_thread_scheduling refused|allowed\n";
  return 2;
}
