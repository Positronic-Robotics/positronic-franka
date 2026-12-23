// Checks the joint trajectory generator in trajectory_generator.hpp. Needs Eigen and the vendored Ruckig, not libfranka.
// Ruckig needs C++20. Build it once, then this test:
//   for f in $(ls external/ruckig/src/ruckig/*.cpp | grep -v -e cloud_client -e python); do
//     g++ -std=c++20 -O2 -I external/ruckig/include -c $f -o $(basename $f .cpp).o; done
//   g++ -std=c++20 -I src -I external/ruckig/include $(pkg-config --cflags eigen3) tests/test_trajectory_generator.cpp *.o
//   ./a.out

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <functional>
#include <random>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "trajectory_generator.hpp"

namespace {

using positronic_franka::JointRange;
using positronic_franka::PANDA_BASE_ACCELERATION_LIMITS;
using positronic_franka::PANDA_BASE_JERK_LIMITS;
using positronic_franka::PANDA_BASE_VELOCITY_LIMITS;
using positronic_franka::TrajectoryGenerator;
using positronic_franka::Vector7d;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

constexpr double DYNAMICS_FACTOR = 0.2;
constexpr std::array<double, 7> PARK = {0.0, -0.31, 0.0, -1.65, 0.0, 1.522, 0.0};

Vector7d park_plus(double d) {
  Vector7d target = Eigen::Map<const Vector7d>(PARK.data());
  target.array() += d;
  return target;
}

double max_offset(const std::array<double, 7>& a, const std::array<double, 7>& b) {
  double worst = 0.0;
  for (size_t i = 0; i < 7; ++i) worst = std::max(worst, std::abs(a[i] - b[i]));
  return worst;
}

// libfranka passes a zero period on the first tick; that command must equal the start position.
void the_first_tick_of_a_move_commands_the_start_position() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  check(traj.set_target(park_plus(0.4)), "plan refused");
  check(max_offset(traj.step(0.0), PARK) == 0.0, "the zero-period tick moved off the start position");
}

// A move starts at rest, so the first 1 ms covers at most jerk * t^3 / 6 on each joint.
void the_first_millisecond_of_a_move_is_jerk_limited_from_rest() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  check(traj.set_target(park_plus(0.4)), "plan refused");
  traj.step(0.0);
  const double dt = 0.001;
  const auto pos = traj.step(dt);
  for (size_t i = 0; i < 7; ++i) {
    const double bound = PANDA_BASE_JERK_LIMITS[i] * DYNAMICS_FACTOR * dt * dt * dt / 6.0 + 1e-12;
    check(std::abs(pos[i] - PARK[i]) <= bound, "joint " + std::to_string(i + 1) + " moved faster than from rest");
  }
}

void a_move_from_rest_reaches_its_target_and_ends() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  const Vector7d target = park_plus(0.4);
  check(traj.set_target(target), "plan refused");
  std::array<double, 7> pos = traj.step(0.0);
  for (int tick = 0; tick < 100000 && traj.active(); ++tick) pos = traj.step(0.001);
  check(!traj.active(), "the move did not end");
  for (size_t i = 0; i < 7; ++i) check(std::abs(pos[i] - target[i]) < 1e-9, "the move ended off its target");
}

void a_target_at_the_start_position_plans_and_holds() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  check(traj.set_target(park_plus(0.0)), "plan refused");
  check(max_offset(traj.step(0.001), PARK) == 0.0, "the arm moved on a target at the start position");
}

Vector7d random_target(std::mt19937& rng) {
  std::uniform_real_distribution<> offset(-0.8, 0.8);
  Vector7d target = Eigen::Map<const Vector7d>(PARK.data());
  for (int i = 0; i < 7; ++i) target[i] += offset(rng);
  return target;
}

// Plays the current plan to its end and returns where it stops.
std::array<double, 7> play_out(TrajectoryGenerator& traj) {
  std::array<double, 7> pos = traj.step(0.0);
  for (int tick = 0; tick < 100000 && traj.active(); ++tick) pos = traj.step(0.001);
  check(!traj.active(), "the plan did not end");
  return pos;
}

// The time a joint needs to stop from top speed: down the acceleration at the acceleration limit, plus one jerk ramp.
double longest_brake_s() {
  double worst = 0.0;
  for (size_t i = 0; i < 7; ++i) {
    worst = std::max(worst, PANDA_BASE_VELOCITY_LIMITS[i] / PANDA_BASE_ACCELERATION_LIMITS[i] +
                                PANDA_BASE_ACCELERATION_LIMITS[i] / PANDA_BASE_JERK_LIMITS[i]);
  }
  return worst;
}

// A refused brake leaves the old plan playing, so the arm goes on to the old target for seconds.
void a_brake_mid_move_brings_the_arm_to_rest_in_a_brake_time() {
  std::mt19937 rng(7);
  std::uniform_int_distribution<> brake_tick(1, 1500);
  for (int k = 0; k < 200; ++k) {
    TrajectoryGenerator traj(DYNAMICS_FACTOR);
    traj.start_at_rest(PARK);
    check(traj.set_target(random_target(rng)), "plan refused");
    traj.step(0.0);
    for (int i = brake_tick(rng); i > 0 && traj.active(); --i) traj.step(0.001);
    traj.brake_to_rest();
    check(traj.duration() <= longest_brake_s(), "the brake runs longer than a stop from top speed");
    const auto rest = play_out(traj);
    check(max_offset(traj.step(0.001), rest) == 0.0, "the arm moved after the brake ended");
  }
}

void a_brake_after_a_move_ends_holds_the_arm_where_it_is() {
  std::mt19937 rng(11);
  for (int k = 0; k < 200; ++k) {
    TrajectoryGenerator traj(DYNAMICS_FACTOR);
    traj.start_at_rest(PARK);
    check(traj.set_target(random_target(rng)), "plan refused");
    const auto end = play_out(traj);
    traj.brake_to_rest();
    check(max_offset(play_out(traj), end) < 1e-9, "the brake moved a resting arm");
  }
}

void a_repeated_target_mid_move_keeps_the_plan_that_plays() {
  std::mt19937 rng(13);
  for (int k = 0; k < 20; ++k) {
    TrajectoryGenerator traj(DYNAMICS_FACTOR);
    traj.start_at_rest(PARK);
    const Vector7d target = random_target(rng);
    check(traj.set_target(target), "plan refused");
    traj.step(0.0);
    for (int tick = 1; traj.active(); ++tick) {
      traj.step(0.001);
      if (tick % 50 != 0) continue;
      TrajectoryGenerator repeated = traj;
      check(repeated.set_target(target), "the repeated target was refused mid-move");
      TrajectoryGenerator kept = traj;
      while (kept.active() || repeated.active()) {
        check(max_offset(repeated.step(0.001), kept.step(0.001)) == 0.0, "the repeated target changed the plan");
      }
    }
  }
}

void a_repeated_target_after_the_plan_ends_holds_the_arm() {
  std::mt19937 rng(17);
  for (int k = 0; k < 40; ++k) {
    TrajectoryGenerator traj(DYNAMICS_FACTOR);
    traj.start_at_rest(PARK);
    const Vector7d target = random_target(rng);
    check(traj.set_target(target), "plan refused");
    const auto end = play_out(traj);
    check(traj.set_target(target), "the repeated target was refused after the plan ended");
    check(max_offset(play_out(traj), end) == 0.0, "the repeated target moved the arm");
  }
}

void a_new_target_mid_move_plans_a_move_to_it() {
  std::mt19937 rng(19);
  std::uniform_int_distribution<> retarget_tick(1, 1500);
  for (int k = 0; k < 50; ++k) {
    TrajectoryGenerator traj(DYNAMICS_FACTOR);
    traj.start_at_rest(PARK);
    check(traj.set_target(random_target(rng)), "plan refused");
    traj.step(0.0);
    for (int i = retarget_tick(rng); i > 0 && traj.active(); --i) traj.step(0.001);
    const Vector7d next = random_target(rng);
    check(traj.set_target(next), "the new target was refused mid-move");
    const auto end = play_out(traj);
    for (size_t i = 0; i < 7; ++i) check(std::abs(end[i] - next[i]) < 1e-9, "the move ended off the new target");
  }
}

// A brake leaves the target of the move it stopped in place, and the arm short of it.
void a_repeated_target_after_a_brake_plans_a_move_to_it() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  const Vector7d target = park_plus(0.4);
  check(traj.set_target(target), "plan refused");
  traj.step(0.0);
  for (int tick = 0; tick < 300; ++tick) traj.step(0.001);
  check(traj.active(), "the brake must come mid-move");
  traj.brake_to_rest();
  play_out(traj);
  check(traj.set_target(target), "the target after the brake was refused");
  const auto end = play_out(traj);
  for (size_t i = 0; i < 7; ++i) check(std::abs(end[i] - target[i]) < 1e-9, "the arm stayed where the brake left it");
}

// The FR3 joint range, rad.
const JointRange FR3_RANGE = {{-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159},
                              {2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159}};

// A move that takes joint 6 down to its lower limit, and 0.545 s into it a retarget that turns joint 6 back, with time
// synchronization.
TrajectoryGenerator retarget_near_the_joint_6_limit(std::optional<JointRange> range) {
  Vector7d first, second;
  first << 0.71439290486236651, -0.72659131991400328, 0.19262623579636418, -2.6027110975402961, -0.38373697842587606,
      0.54449999999999998, 0.017178662508795517;
  second << 1.1664411145268085, -0.25813255587386796, -0.83235172588105466, -0.15179999999999999, -2.7251308863510566,
      0.82696673479345151, -0.24886092958487505;
  TrajectoryGenerator traj(1.0, range);
  traj.start_at_rest({0.0, 0.0, 0.0, -1.5, 0.0, 1.5, 0.0});
  traj.step(0.0);
  check(traj.set_target(first), "the first plan is refused");
  for (int i = 0; i < 545; ++i) traj.step(0.001);
  check(traj.set_target(second), "the retarget is refused");
  return traj;
}

// How far the poses go past FR3_RANGE, rad; 0 inside it.
double past_the_range(const std::vector<std::array<double, 7>>& poses) {
  double past = 0.0;
  for (const auto& q : poses)
    for (size_t i = 0; i < 7; ++i)
      past = std::max({past, q[i] - FR3_RANGE.upper[i], FR3_RANGE.lower[i] - q[i]});
  return past;
}

// With all joints stopping together, a brake 0.07 s into the retarget takes joint 6 0.023 rad past its limit. With a
// joint range, each joint stops on its own there and stays inside the range.
void a_brake_keeps_each_joint_inside_the_joint_range() {
  const auto together = retarget_near_the_joint_6_limit(std::nullopt).brake_poses_at(0.07, 0.001);
  check(together && past_the_range(*together) > 0.02, "the brake of all joints together stays inside the range");
  TrajectoryGenerator traj = retarget_near_the_joint_6_limit(FR3_RANGE);
  const auto poses = traj.brake_poses_at(0.07, 0.001);
  check(poses && past_the_range(*poses) < 1e-9,
        "the brake goes " + std::to_string(poses ? past_the_range(*poses) : -1.0) + " rad past the range");
  for (int i = 0; i < 70; ++i) traj.step(0.001);
  check(traj.brake_to_rest(), "the brake is refused");
  std::vector<std::array<double, 7>> played;
  while (traj.active()) played.push_back(traj.step(0.001));
  check(past_the_range(played) < 1e-9, "the played brake goes " + std::to_string(past_the_range(played)) +
                                           " rad past the range");
  check(max_offset(played.back(), poses->back()) < 1e-9, "the played brake does not rest where the check read it");
}

// A brake whose joints stop together inside the range is the same brake with a range or without one.
void a_brake_inside_the_range_is_the_brake_of_all_joints_together() {
  std::mt19937 rng(7);
  std::uniform_int_distribution<> brake_tick(1, 1500);
  for (int k = 0; k < 200; ++k) {
    const Vector7d target = random_target(rng);
    const int ticks = brake_tick(rng);
    std::array<std::vector<std::array<double, 7>>, 2> played;
    for (int with_range = 0; with_range < 2; ++with_range) {
      TrajectoryGenerator traj(DYNAMICS_FACTOR, with_range ? std::optional<JointRange>(FR3_RANGE) : std::nullopt);
      traj.start_at_rest(PARK);
      check(traj.set_target(target), "plan refused");
      traj.step(0.0);
      for (int i = ticks; i > 0 && traj.active(); --i) traj.step(0.001);
      check(traj.brake_to_rest(), "the brake is refused");
      while (traj.active()) played[with_range].push_back(traj.step(0.001));
    }
    check(past_the_range(played[0]) == 0.0, "a brake from a move near the park pose leaves the range");
    check(played[0] == played[1], "a joint range changes a brake that stays inside it");
  }
}

// A random brake from a state near the FR3 joint range, at times past the velocity or the acceleration limit, or with
// a velocity near 0, so that a joint can turn back within a segment.
ruckig::Trajectory<7> random_brake(std::mt19937& rng, ruckig::Synchronization sync, std::array<double, 7>& start) {
  std::uniform_real_distribution<> unit(0.0, 1.0);
  ruckig::InputParameter<7> input;
  input.control_interface = ruckig::ControlInterface::Velocity;
  input.synchronization = sync;
  const bool slow = unit(rng) < 0.5;
  for (size_t i = 0; i < 7; ++i) {
    const double span = FR3_RANGE.upper[i] - FR3_RANGE.lower[i];
    const double speed = slow ? std::pow(unit(rng), 4) : unit(rng);
    input.current_position[i] = FR3_RANGE.lower[i] - 0.05 * span + 1.1 * span * unit(rng);
    input.current_velocity[i] = (unit(rng) < 0.5 ? -1.2 : 1.2) * speed * PANDA_BASE_VELOCITY_LIMITS[i];
    input.current_acceleration[i] = (5.0 * unit(rng) - 2.5) * PANDA_BASE_ACCELERATION_LIMITS[i];
    input.max_velocity[i] = PANDA_BASE_VELOCITY_LIMITS[i];
    input.max_acceleration[i] = PANDA_BASE_ACCELERATION_LIMITS[i];
    input.max_jerk[i] = PANDA_BASE_JERK_LIMITS[i];
  }
  start = input.current_position;
  ruckig::Ruckig<7> otg{TrajectoryGenerator::NOMINAL_DT};
  ruckig::Trajectory<7> brake;
  if (otg.calculate(input, brake) < 0) brake = ruckig::Trajectory<7>();
  return brake;
}

// brake_stays_inside holds a brake only when brake_leaves_range_by_points finds no point of it outside the range.
void a_brake_inside_by_its_segments_has_no_point_outside_the_range() {
  std::mt19937 rng(23);
  const ruckig::Synchronization syncs[] = {ruckig::Synchronization::Time, ruckig::Synchronization::Phase,
                                           ruckig::Synchronization::None};
  const JointRange wide = {{-1e3, -1e3, -1e3, -1e3, -1e3, -1e3, -1e3}, {1e3, 1e3, 1e3, 1e3, 1e3, 1e3, 1e3}};
  int planned = 0, inside = 0;
  for (int k = 0; k < 1000; ++k) {
    std::array<double, 7> start;
    const ruckig::Trajectory<7> brake = random_brake(rng, syncs[k % 3], start);
    if (!(brake.get_duration() > 0.0)) continue;
    ++planned;
    // The least and the most position of each joint at the points that brake_leaves_range_by_points reads.
    std::array<double, 7> lowest, highest, pos, vel, acc;
    lowest.fill(std::numeric_limits<double>::infinity());
    highest.fill(-std::numeric_limits<double>::infinity());
    for (double t = TrajectoryGenerator::NOMINAL_DT;; t += TrajectoryGenerator::NOMINAL_DT) {
      brake.at_time(std::min(t, brake.get_duration()), pos, vel, acc);
      for (size_t i = 0; i < 7; ++i) {
        lowest[i] = std::min(lowest[i], pos[i]);
        highest[i] = std::max(highest[i], pos[i]);
      }
      if (t >= brake.get_duration()) break;
    }
    for (size_t i = 0; i < 7; ++i) {
      JointRange below = wide, above = wide;
      below.upper[i] = highest[i] - 2 * TrajectoryGenerator::BRAKE_RANGE_TOLERANCE;
      above.lower[i] = lowest[i] + 2 * TrajectoryGenerator::BRAKE_RANGE_TOLERANCE;
      check(TrajectoryGenerator::brake_leaves_range_by_points(brake, below) &&
                TrajectoryGenerator::brake_leaves_range_by_points(brake, above),
            "the points of a brake stay inside a range just inside them");
      check(!TrajectoryGenerator::brake_stays_inside(brake, below) &&
                !TrajectoryGenerator::brake_stays_inside(brake, above),
            "a brake stays inside a range by its segments, and a point of joint " + std::to_string(i) +
                " leaves it, at brake " + std::to_string(k));
    }
    JointRange holding;
    for (size_t i = 0; i < 7; ++i) {
      holding.lower[i] = std::min(lowest[i], start[i]) - 1e-3;
      holding.upper[i] = std::max(highest[i], start[i]) + 1e-3;
    }
    inside += TrajectoryGenerator::brake_stays_inside(brake, holding) ? 1 : 0;
  }
  check(planned > 800 && inside == planned, std::to_string(inside) + " of " + std::to_string(planned) +
                                                 " brakes stay inside a range 1 mrad past their start and points");
}

// Plays `traj` for `ticks` ticks of 1 ms at `pace`, and checks that no tick changes the speed of a joint by more than
// `most_change` rad/s, and that the velocity is the change of the position.
void play_at_pace(TrajectoryGenerator& traj, int ticks, double pace, double most_change) {
  for (int i = 0; i < ticks; ++i) {
    const std::array<double, 7> from = traj.position(), before = traj.velocity();
    const std::array<double, 7> to = traj.step(1e-3, pace);
    for (size_t j = 0; j < 7; ++j) {
      check(std::abs(traj.velocity()[j] - before[j]) <= most_change, "a tick steps the speed of a joint");
      check(std::abs((to[j] - from[j]) / 1e-3 - traj.velocity()[j]) <= 2.0 * most_change,
            "the velocity is not the change of the position");
    }
  }
}

// A tick changes the speed of a joint at most by twice the acceleration limit.
constexpr double MOST_CHANGE = 2.0 * 10.0 * DYNAMICS_FACTOR * 1e-3 + 1e-9;

double fastest_joint(const std::array<double, 7>& v) {
  double fastest = 0.0;
  for (double x : v) fastest = std::max(fastest, std::abs(x));
  return fastest;
}

// A pace of 0 brings the plan to rest within the acceleration limit, and it stays there. Then the plan goes on to its
// target.
void a_plan_at_pace_0_comes_to_rest_and_goes_on_later() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  check(traj.set_target(park_plus(0.4)), "plan refused");
  play_at_pace(traj, 400, 1.0, MOST_CHANGE);
  check(fastest_joint(traj.velocity()) > 0.4, "the plan does not move fast");
  play_at_pace(traj, 400, 0.0, MOST_CHANGE);
  check(fastest_joint(traj.velocity()) == 0.0, "the plan still moves");
  const std::array<double, 7> held = traj.position();
  play_at_pace(traj, 100, 0.0, MOST_CHANGE);
  check(max_offset(traj.position(), held) == 0.0, "the plan leaves its hold");
  check(traj.active(), "a held plan reads as ended");
  play_at_pace(traj, 4000, 1.0, MOST_CHANGE);
  const Vector7d target = park_plus(0.4);
  for (size_t j = 0; j < 7; ++j) check(std::abs(traj.position()[j] - target[j]) < 1e-9, "the plan misses its target");
}

// A new target at each tick starts a new plan at each tick. Pace 0 still brings the arm to rest and holds it.
void a_new_target_at_each_tick_does_not_move_a_plan_at_pace_0() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  check(traj.set_target(park_plus(0.4)), "plan refused");
  play_at_pace(traj, 400, 1.0, MOST_CHANGE);
  std::array<double, 7> held{};
  for (int i = 0; i < 800; ++i) {
    if (i == 400) held = traj.position();
    check(traj.set_target(park_plus(0.4 + 1e-5 * (i + 1))), "plan refused");
    play_at_pace(traj, 1, 0.0, MOST_CHANGE);
  }
  check(max_offset(traj.position(), held) < 1e-6,
        "the arm moves " + std::to_string(max_offset(traj.position(), held)) + " rad in its hold");
}

// New targets and new paces at random ticks keep each joint to the bound. At pace 0 the arm then comes to rest.
void a_changing_pace_keeps_each_joint_to_twice_the_acceleration_limit() {
  std::mt19937 rng(23);
  std::uniform_int_distribution<> ticks(1, 200);
  std::uniform_real_distribution<> pace(-0.5, 1.5);
  for (int k = 0; k < 20; ++k) {
    TrajectoryGenerator traj(DYNAMICS_FACTOR);
    traj.start_at_rest(PARK);
    for (int change = 0; change < 20; ++change) {
      if (change % 2 == 0) check(traj.set_target(random_target(rng)), "plan refused");
      play_at_pace(traj, ticks(rng), std::clamp(pace(rng), 0.0, 1.0), MOST_CHANGE);
    }
    play_at_pace(traj, 400, 0.0, MOST_CHANGE);
    check(fastest_joint(traj.velocity()) == 0.0, "the arm still moves at pace 0");
  }
}

// A step with no pace plays the plan as it is, bit for bit.
void each_target_brake_and_hold_is_a_new_command() {
  TrajectoryGenerator traj(0.2);
  traj.start_at_rest(PARK);
  check(traj.brakes(), "a hold has a target");
  const auto counts = [&](const std::string& what, bool counted, const std::function<void()>& command) {
    const std::uint64_t before = traj.command_number();
    command();
    check((traj.command_number() != before) == counted, what);
  };
  counts("a target does not count", true, [&] { traj.set_target(park_plus(0.4)); });
  check(!traj.brakes(), "a plan to a target is a brake");
  counts("a repeated target does not count", true, [&] { traj.set_target(park_plus(0.4)); });
  counts("a new velocity scale counts", false, [&] { traj.set_velocity_scale(0.5); });
  counts("a refused target does not count", true, [&] { traj.set_target(park_plus(std::nan(""))); });
  counts("a brake does not count", true, [&] { traj.brake_to_rest(); });
  check(traj.brakes(), "a brake has a target");
}

void a_step_at_full_pace_is_the_plan() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest(PARK);
  check(traj.set_target(park_plus(0.4)), "plan refused");
  for (int i = 0; i < 1000; ++i) {
    const std::array<double, 7> planned = traj.position_at(traj.elapsed() + 1e-3);
    check(max_offset(traj.step(1e-3), planned) == 0.0, "a tick leaves the plan");
  }
}

}  // namespace

int main() {
  const std::vector<std::pair<const char*, std::function<void()>>> tests = {
      {"the_first_tick_of_a_move_commands_the_start_position", the_first_tick_of_a_move_commands_the_start_position},
      {"the_first_millisecond_of_a_move_is_jerk_limited_from_rest",
       the_first_millisecond_of_a_move_is_jerk_limited_from_rest},
      {"a_move_from_rest_reaches_its_target_and_ends", a_move_from_rest_reaches_its_target_and_ends},
      {"a_target_at_the_start_position_plans_and_holds", a_target_at_the_start_position_plans_and_holds},
      {"a_brake_mid_move_brings_the_arm_to_rest_in_a_brake_time",
       a_brake_mid_move_brings_the_arm_to_rest_in_a_brake_time},
      {"a_brake_after_a_move_ends_holds_the_arm_where_it_is", a_brake_after_a_move_ends_holds_the_arm_where_it_is},
      {"a_repeated_target_mid_move_keeps_the_plan_that_plays", a_repeated_target_mid_move_keeps_the_plan_that_plays},
      {"a_repeated_target_after_the_plan_ends_holds_the_arm", a_repeated_target_after_the_plan_ends_holds_the_arm},
      {"a_new_target_mid_move_plans_a_move_to_it", a_new_target_mid_move_plans_a_move_to_it},
      {"a_repeated_target_after_a_brake_plans_a_move_to_it", a_repeated_target_after_a_brake_plans_a_move_to_it},
      {"a_brake_keeps_each_joint_inside_the_joint_range", a_brake_keeps_each_joint_inside_the_joint_range},
      {"a_brake_inside_the_range_is_the_brake_of_all_joints_together",
       a_brake_inside_the_range_is_the_brake_of_all_joints_together},
      {"a_brake_inside_by_its_segments_has_no_point_outside_the_range",
       a_brake_inside_by_its_segments_has_no_point_outside_the_range},
      {"a_plan_at_pace_0_comes_to_rest_and_goes_on_later", a_plan_at_pace_0_comes_to_rest_and_goes_on_later},
      {"a_new_target_at_each_tick_does_not_move_a_plan_at_pace_0",
       a_new_target_at_each_tick_does_not_move_a_plan_at_pace_0},
      {"a_changing_pace_keeps_each_joint_to_twice_the_acceleration_limit",
       a_changing_pace_keeps_each_joint_to_twice_the_acceleration_limit},
      {"each_target_brake_and_hold_is_a_new_command", each_target_brake_and_hold_is_a_new_command},
      {"a_step_at_full_pace_is_the_plan", a_step_at_full_pace_is_the_plan},
  };
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      ++failed;
      std::cout << "FAIL " << name << ": " << f.what << "\n";
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
