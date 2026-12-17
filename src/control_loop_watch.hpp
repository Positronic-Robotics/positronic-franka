#pragma once

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <iomanip>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>

namespace positronic_franka {

// libfranka must read the state and write the command of a 1 ms cycle within 0.5 ms. A control tick that takes
// longer leaves no time for that, and the arm can stop with a discontinuity.
constexpr std::chrono::microseconds TICK_BUDGET{500};
// The watch reports the ticks over TICK_BUDGET at most once in this time.
constexpr std::chrono::seconds SLOW_TICK_REPORT_PERIOD{1};

// The ticks over TICK_BUDGET in a time.
struct SlowTicks {
  int count = 0;
  std::chrono::steady_clock::duration slowest{};
  // The time since the last report, or since the watch started.
  std::chrono::steady_clock::duration over{};
};

// The log line of `slow`.
inline std::string slow_ticks_message(const SlowTicks& slow) {
  using Ms = std::chrono::duration<double, std::milli>;
  std::ostringstream m;
  m << std::fixed << std::setprecision(2) << "Control loop: " << slow.count << " of the ticks in the last "
    << std::chrono::duration<double>(slow.over).count() << " s took more than " << Ms(TICK_BUDGET).count()
    << " ms; the slowest took " << Ms(slow.slowest).count() << " ms";
  return m.str();
}

// How a wait for a control loop ended.
enum class LoopEnd { EXITED, STOPPED_TICKING };

// When one control loop last ticked, and whether it exited. libfranka calls the control callback every
// 1 ms while the link to the robot works, so a loop with no tick for `timeout` is stuck inside libfranka.
// Such a loop neither ticks nor exits, and nothing can end it from outside.
class ControlLoopWatch {
 public:
  using Clock = std::chrono::steady_clock;

  explicit ControlLoopWatch(Clock::duration timeout) : timeout_(timeout) {}

  // A new loop starts. It gets one timeout for its first tick.
  void start() {
    std::lock_guard<std::mutex> lk(mutex_);
    last_tick_ = Clock::now();
    exited_ = false;
    ticked_ = false;
  }

  void tick() {
    std::lock_guard<std::mutex> lk(mutex_);
    last_tick_ = Clock::now();
    ticked_ = true;
  }

  // The tick that started at the last tick() ends now.
  void tick_ended() {
    std::lock_guard<std::mutex> lk(mutex_);
    const Clock::duration took = Clock::now() - last_tick_;
    if (took <= TICK_BUDGET) return;
    ++slow_.count;
    slow_.slowest = std::max(slow_.slowest, took);
  }

  // One tick of the loop, from its construction to its end.
  class Tick {
   public:
    explicit Tick(ControlLoopWatch& watch) : watch_(watch) { watch_.tick(); }
    ~Tick() { watch_.tick_ended(); }
    Tick(const Tick&) = delete;
    Tick& operator=(const Tick&) = delete;

   private:
    ControlLoopWatch& watch_;
  };

  // The ticks over TICK_BUDGET since the last report, at most once in SLOW_TICK_REPORT_PERIOD. Empty when no tick was
  // over, or when the last report is more recent.
  std::optional<SlowTicks> take_slow_ticks() {
    std::lock_guard<std::mutex> lk(mutex_);
    const Clock::time_point now = Clock::now();
    if (slow_.count == 0 || (last_report_ && now - *last_report_ < SLOW_TICK_REPORT_PERIOD)) return std::nullopt;
    SlowTicks out = slow_;
    out.over = now - last_report_.value_or(created_);
    slow_ = SlowTicks{};
    last_report_ = now;
    return out;
  }

  // Call it last in the loop thread: a waiter joins the thread as soon as this returns.
  void exited() {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      exited_ = true;
    }
    exit_cv_.notify_all();
  }

  // A loop runs and has not ticked for the timeout.
  bool stopped_ticking() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return !exited_ && Clock::now() - last_tick_ >= timeout_;
  }

  // A loop runs, has ticked, and has not ticked for `silence`.
  bool silent_after_a_tick(Clock::duration silence) const {
    std::lock_guard<std::mutex> lk(mutex_);
    return !exited_ && ticked_ && Clock::now() - last_tick_ >= silence;
  }

  // Waits while the loop ticks, until it exits or stops ticking.
  LoopEnd wait_for_exit() {
    std::unique_lock<std::mutex> lk(mutex_);
    while (!exited_) {
      const Clock::time_point give_up = last_tick_ + timeout_;
      if (Clock::now() >= give_up) return LoopEnd::STOPPED_TICKING;
      exit_cv_.wait_until(lk, give_up);
    }
    return LoopEnd::EXITED;
  }

 private:
  const Clock::duration timeout_;
  mutable std::mutex mutex_;
  std::condition_variable exit_cv_;
  Clock::time_point last_tick_{};
  bool exited_ = true;
  // The loop has ticked since its start.
  bool ticked_ = false;
  const Clock::time_point created_ = Clock::now();
  std::optional<Clock::time_point> last_report_;
  SlowTicks slow_;
};

}  // namespace positronic_franka
