// Checks the pace that plan_ahead.hpp gives a plan. The trajectory-generator job of .github/workflows/tests.yaml
// builds it.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "plan_ahead.hpp"

namespace {

using positronic_franka::PlanAhead;
using positronic_franka::TrajectoryGenerator;
using positronic_franka::Vector7d;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

constexpr double DT = 1e-3;
constexpr double DYNAMICS_FACTOR = 0.2;
// Lower than ZONE, m, the point goes down at most at SLOW, m/s.
constexpr double ZONE = 0.025;
constexpr double SLOW = 0.02;
// The height of the point is half of joint 0, m.
const Vector7d HEIGHT = 0.5 * Vector7d::Unit(0);

double slow_in_the_zone(double height) { return height < ZONE ? SLOW : std::numeric_limits<double>::infinity(); }

TrajectoryGenerator at_height(double height) {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  std::array<double, 7> q{};
  q[0] = 2.0 * height;
  traj.start_at_rest(q);
  return traj;
}

// The joints with the point at `height` and the last joint, which does not move the point, at `turn` rad.
Vector7d joints(double height, double turn) {
  Vector7d q = Vector7d::Zero();
  q(0) = 2.0 * height;
  q(6) = turn;
  return q;
}

// Plays `traj` for `ticks` ticks at the pace of PlanAhead, and returns the fastest that the point goes down in the
// zone, m/s.
double play(TrajectoryGenerator& traj, int ticks) {
  PlanAhead ahead;
  double fastest = 0.0;
  for (int i = 0; i < ticks; ++i) {
    ahead.read(traj);
    traj.step(DT, ahead.pace(HEIGHT, 0.5 * traj.position()[0], slow_in_the_zone));
    if (0.5 * traj.position()[0] < ZONE) fastest = std::max(fastest, -0.5 * traj.velocity()[0]);
  }
  return fastest;
}

void a_point_enters_the_zone_slowly_and_reaches_its_target() {
  TrajectoryGenerator traj = at_height(0.2);
  check(traj.set_target(joints(-0.02, 0.0)), "the plan is refused");
  const double fastest = play(traj, 5000);
  check(fastest < 1.05 * SLOW, "the point goes down at " + std::to_string(fastest) + " m/s");
  check(std::abs(0.5 * traj.position()[0] + 0.02) < 1e-9, "the point does not reach its target");
}

// The new target turns back the last joint, which moves at its full speed, and takes the point into the zone. From just
// over the zone the pace cannot fall as fast as the point speeds up, so the point is a little over SLOW.
void a_point_enters_the_zone_slowly_while_another_joint_is_fast() {
  for (const double height : {0.03, 0.05, 0.1}) {
    TrajectoryGenerator traj = at_height(height);
    check(traj.set_target(joints(height, 2.0)), "the first plan is refused");
    play(traj, 700);
    check(traj.velocity()[6] > 0.99, "the last joint is not fast");
    check(traj.set_target(joints(-0.02, 1.0)), "the plan down is refused");
    const double fastest = play(traj, 6000);
    check(fastest < (height < 0.04 ? 1.6 : 1.1) * SLOW,
          "from " + std::to_string(height) + " m the point goes down at " + std::to_string(fastest) + " m/s");
  }
}

// A plan that goes lower than both of its ends is slow in the zone too.
void a_plan_that_goes_lower_than_its_ends_is_slow_in_the_zone() {
  TrajectoryGenerator traj = at_height(0.12);
  check(traj.set_target(joints(-0.3, 1.0)), "the plan down is refused");
  while (0.5 * traj.position()[0] > 0.055) traj.step(DT);
  const double from = 0.5 * traj.position()[0];
  check(traj.set_target(joints(from, 0.0)), "the plan back is refused");
  double lowest = from;
  for (double t = 0.0; t < traj.duration(); t += DT) lowest = std::min(lowest, 0.5 * traj.position_at(t)[0]);
  check(lowest < ZONE - 0.001, "the plan does not enter the zone, but goes to " + std::to_string(lowest) + " m");
  const double fastest = play(traj, 4000);
  check(fastest < 1.1 * SLOW, "the point goes down at " + std::to_string(fastest) + " m/s");
}

void a_plan_out_of_the_zone_keeps_its_full_pace() {
  TrajectoryGenerator traj = at_height(0.3);
  check(traj.set_target(joints(0.1, 1.0)), "the plan is refused");
  PlanAhead ahead;
  while (traj.active()) {
    ahead.read(traj);
    check(ahead.pace(HEIGHT, 0.5 * traj.position()[0], slow_in_the_zone) == 1.0, "the pace falls out of the zone");
    traj.step(DT);
  }
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"a_point_enters_the_zone_slowly_and_reaches_its_target", a_point_enters_the_zone_slowly_and_reaches_its_target},
      {"a_point_enters_the_zone_slowly_while_another_joint_is_fast",
       a_point_enters_the_zone_slowly_while_another_joint_is_fast},
      {"a_plan_that_goes_lower_than_its_ends_is_slow_in_the_zone",
       a_plan_that_goes_lower_than_its_ends_is_slow_in_the_zone},
      {"a_plan_out_of_the_zone_keeps_its_full_pace", a_plan_out_of_the_zone_keeps_its_full_pace},
  };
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
