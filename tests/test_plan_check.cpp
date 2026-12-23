// Checks the position-loop plan check in plan_check.hpp. Needs Eigen, the vendored Ruckig and the shared kinematics
// core, not libfranka. The plan-check job of .github/workflows/tests.yaml builds it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "arm_guards.hpp"
#include "fr3_with_gripper.hpp"
#include "plan_check.hpp"
#include "teleop_joint_targets.hpp"
#include "trajectory_generator.hpp"
#include "workspace_bounds.hpp"

namespace {

using positronic_franka::SideKind;
using positronic_franka::TrajectoryGenerator;
using positronic_franka::Vector7d;
using positronic_franka::WorkspaceBounds;
namespace sk = shared_kinematics;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

constexpr double DYNAMICS_FACTOR = 0.5;
constexpr double DT = TrajectoryGenerator::NOMINAL_DT;
// The start of the fake libfranka. The pad point is 0.32 m ahead of the base.
constexpr std::array<double, 7> START = {0.0, -0.8, 0.0, -2.3, 0.0, 1.6, 0.8};

Vector7d start_q() { return Eigen::Map<const Vector7d>(START.data()); }

Vector7d leaning_forward() {
  Vector7d q = start_q();
  q(1) += 0.8;
  q(3) += 0.4;
  return q;
}

// The move from the start to here brings two links closer than the clearance.
Vector7d into_the_arm() {
  Vector7d q;
  q << 0.085685566353384424, -0.38185236011868895, -0.56080959107845052, -3.0, -0.014548021326547866,
      1.4355515400008243, 0.86063895399797863;
  return q;
}

// A front wall `x` ahead of the base.
WorkspaceBounds a_front_wall(double x) {
  return WorkspaceBounds({{"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), x, 0.0, -0.005}});
}

sk::Guard box_guard(const WorkspaceBounds& bounds) {
  sk::ArmModel model = fr3_with_gripper();
  model.self.pairs.clear();
  return sk::Guard(model, bounds.sides(), positronic_franka::fr3_guard_params());
}

double pad_x(const Vector7d& q) {
  const sk::ArmModel model = fr3_with_gripper();
  const sk::Body& pads = model.bodies.back();
  return (model.chain.frames(q)[pads.capsule.link] * pads.capsule.a).x();
}

Vector7d as_vector(const std::array<double, 7>& a) { return Eigen::Map<const Vector7d>(a.data()); }

TrajectoryGenerator from_rest(bool phase) {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.set_phase_synchronization(phase);
  traj.start_at_rest(START);
  traj.step(0.0);
  return traj;
}

// The largest distance of a plan point from the straight joint line of the plan.
double off_the_line(const TrajectoryGenerator& traj, const Vector7d& from, const Vector7d& to) {
  const Vector7d u = (to - from).normalized();
  double worst = 0.0;
  for (double t = 0.0; t <= traj.duration(); t += DT) {
    const Vector7d d = as_vector(traj.position_at(t)) - from;
    worst = std::max(worst, (d - d.dot(u) * u).norm());
  }
  return worst;
}

// A PlanPass with its own copy of the side, so it stays valid after the check that found it ends.
struct FoundPass {
  std::string side;
  bool on_a_brake = false;

  positronic_franka::PlanPass view() const { return {side, on_a_brake}; }
};

// The first pass that the check of the whole rest of the plan finds, as the position loop checks it.
std::optional<FoundPass> first_pass(const sk::Guard& box, const TrajectoryGenerator& traj) {
  positronic_franka::PlanCheck plan_check;
  std::optional<positronic_franka::PlanPass> pass = plan_check.start(box, traj);
  while (!pass && plan_check.pending(traj)) pass = plan_check.step(box, traj);
  if (!pass) return std::nullopt;
  return FoundPass{std::string(pass->side), pass->on_a_brake};
}

std::optional<std::string> plan_side(const sk::Guard& box, const TrajectoryGenerator& traj) {
  const std::optional<FoundPass> pass = first_pass(box, traj);
  return pass ? std::optional<std::string>(pass->side) : std::nullopt;
}

// The least, over the plan points at `times`, of a part's distance past its floor.
double least_past_floor(const sk::Guard& box, const TrajectoryGenerator& traj, const std::vector<double>& times) {
  double least = std::numeric_limits<double>::infinity();
  for (double t : times)
    for (const auto& row : box.distances(as_vector(traj.position_at(t))).planes)
      least = std::min(least, row.distance - row.floor);
  return least;
}

void a_plan_that_stays_inside_the_box_passes() {
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  check(!plan_side(box_guard(a_front_wall(1.0)), traj), "a plan far from the wall is reported");
}

void a_plan_past_a_side_is_found() {
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  check(pad_x(leaning_forward()) > 0.45, "the target does not take the pad point past 0.45 m");
  const auto side = plan_side(box_guard(a_front_wall(0.42)), traj);
  check(side && *side == "front", "the plan past the front wall is not found");
}

// The floor of a part that the plan starts past is its distance at the start, so a plan away from the side passes.
void a_plan_that_starts_past_a_floor_and_moves_away_passes() {
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.start_at_rest({START[0], START[1] + 0.8, START[2], START[3] + 0.4, START[4], START[5], START[6]});
  traj.step(0.0);
  check(traj.set_target(start_q()), "the plan is refused");
  check(!plan_side(box_guard(a_front_wall(0.42)), traj), "a plan away from the wall is reported");
}

// The check reads the plan from where it plays: a plan that already passed the side and comes back passes.
void the_check_reads_the_rest_of_the_plan() {
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  const sk::Guard box = box_guard(a_front_wall(0.42));
  while (traj.active()) traj.step(DT);
  check(traj.elapsed() >= traj.duration(), "the plan does not end");
  check(!plan_side(box, traj), "the played part of the plan is checked");
}

void with_phase_synchronization_a_plan_from_rest_follows_the_joint_line() {
  TrajectoryGenerator traj = from_rest(true);
  Vector7d target = leaning_forward();
  target(6) -= 0.3;
  check(traj.set_target(target), "the plan is refused");
  const double off = off_the_line(traj, start_q(), target);
  check(off < 1e-6, "the plan leaves the joint line by " + std::to_string(off) + " rad");
}

// The default, time synchronization, can leave the joint line: the reason the loop checks the plan, not the line.
void with_time_synchronization_a_plan_from_rest_can_leave_the_joint_line() {
  TrajectoryGenerator traj = from_rest(false);
  Vector7d target = leaning_forward();
  target(6) -= 0.3;
  check(traj.set_target(target), "the plan is refused");
  const double off = off_the_line(traj, start_q(), target);
  check(off > 1e-3, "the plan stays on the joint line, off by " + std::to_string(off) + " rad");
}

// A fast move toward the wall that gets a new target where it is now goes past that target before it stops. With the
// wall just past the new target, the check finds the overshoot.
void a_retarget_during_a_fast_move_overshoots_and_the_check_finds_it() {
  TrajectoryGenerator traj = from_rest(false);
  check(traj.set_target(leaning_forward()), "the first plan is refused");
  for (double t = 0.0; t < 0.4 * traj.duration(); t += DT) traj.step(DT);
  const Vector7d now = as_vector(traj.step(DT));
  check(traj.set_target(now), "the retarget is refused");
  const sk::Guard box = box_guard(a_front_wall(pad_x(now) + 0.005));
  double furthest = -std::numeric_limits<double>::infinity();
  for (double t = 0.0; t <= traj.duration(); t += DT)
    furthest = std::max(furthest, pad_x(as_vector(traj.position_at(t))));
  check(furthest > pad_x(now) + 0.01, "the retarget does not overshoot");
  const auto side = plan_side(box, traj);
  check(side && *side == "front", "the overshoot past the wall is not found");
}

// A long plan from rest that a side cuts between 16 evenly spaced points, but not at 10 ms spacing, is found.
void a_pass_between_the_points_of_a_long_plan_is_found() {
  const Eigen::Vector3d n =
      Eigen::Vector3d(-0.75136641891253586, -0.62447579934362674, -0.21325684177697679).normalized();
  Vector7d move;
  move << 0.65984006027525333, 1.0720002528910009, 0.7087466278476825, -1.0388597792839911, -0.24866080884892469,
      -0.24865692807376893, -0.42492166889711741;
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(start_q() + move), "the plan is refused");
  const double duration = traj.duration();
  std::vector<double> every_ms, sixteen;
  for (double t = 0.0; t <= duration; t += DT) every_ms.push_back(t);
  for (int i = 0; i <= 16; ++i) sixteen.push_back(duration * i / 16);
  const auto wall_at = [&](double d) { return WorkspaceBounds({{"cut", SideKind::kSurface, n, d, 0.0, -0.005}}); };
  const double tolerance = positronic_franka::fr3_guard_params().path_tolerance;
  // Move the wall so that the plan passes it by 0.7 mm more than the path tolerance.
  const double d = 2.0 - least_past_floor(box_guard(wall_at(2.0)), traj, every_ms) - tolerance - 0.0007;
  const sk::Guard box = box_guard(wall_at(d));
  check(least_past_floor(box, traj, {0.0}) > 0.0, "the plan does not start inside the wall");
  check(least_past_floor(box, traj, sixteen) >= -tolerance, "16 points of the plan find the pass");
  const auto side = plan_side(box, traj);
  check(side && *side == "cut", "the pass between the points of a long plan is not found");
}

// A retarget during a fast move gets a plan that leaves the joint line that the clip checked. With the self pairs in
// the guard, the check finds the plan where it brings two links closer than the clearance.
void a_retarget_plan_that_brings_two_links_too_close_is_found() {
  const Vector7d first = into_the_arm();
  Vector7d second;
  second << 0.82167226687014905, -0.62046024570859526, -0.46798736401990615, -1.9897270822297473, 0.45099503027404242,
      0.63539928011235092, 1.334850696122557;
  const sk::Guard& self = positronic_franka::fr3_self_guard();
  TrajectoryGenerator traj(1.0);
  traj.set_phase_synchronization(true);
  traj.start_at_rest(START);
  traj.step(0.0);
  check(traj.set_target(self.clip(start_q(), first).q), "the first plan is refused");
  std::array<double, 7> now{};
  for (int i = 0; i < 258; ++i) now = traj.step(DT);
  check(traj.set_target(self.clip(as_vector(now), second).q), "the retarget is refused");
  const auto side = plan_side(self, traj);
  check(side && *side == positronic_franka::SELF_COLLISION_KEY,
        "the plan that brings two links too close is not found");
}

void a_brake_reports_that_it_is_planned() {
  TrajectoryGenerator traj = from_rest(false);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  for (int i = 0; i < 200; ++i) traj.step(DT);
  check(traj.brake_to_rest(), "the brake is refused");
  while (traj.active()) traj.step(DT);
  check(traj.elapsed() > 0.0, "the brake does not play");
}

// The check runs in the 1 kHz loop: PLAN_CHECK_SAMPLES points and PLAN_CHECK_BRAKES brakes when a plan starts, then at
// each tick one more point and the path of a brake from one more point, ahead of the arm. A new plan ends the check of the old one.
void the_check_of_a_long_plan_reads_its_first_points_and_brakes_then_one_of_each_a_tick() {
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  const int points = static_cast<int>(std::ceil(traj.duration() / positronic_franka::PLAN_CHECK_SPACING_S));
  check(points > 2 * positronic_franka::PLAN_CHECK_SAMPLES, "the plan is too short to test the first points");
  const sk::Guard box = box_guard(a_front_wall(1.0));
  constexpr int kRuns = 100;
  positronic_franka::PlanCheck plan_check;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < kRuns; ++i) check(!plan_check.start(box, traj), "a plan far from the wall is reported");
  const auto t1 = std::chrono::steady_clock::now();
  int ticks = 0;
  while (plan_check.pending(traj)) {
    check(!plan_check.step(box, traj), "a plan far from the wall is reported");
    traj.step(DT);
    ++ticks;
  }
  const auto t2 = std::chrono::steady_clock::now();
  const int after_start = points - positronic_franka::PLAN_CHECK_BRAKES;
  check(ticks == after_start,
        "the check reads the rest of its points and brakes in " + std::to_string(ticks) + " ticks, not " +
            std::to_string(after_start));
  std::cout << "  plan check: start " << std::chrono::duration<double, std::micro>(t1 - t0).count() / kRuns
            << " us, tick " << std::chrono::duration<double, std::micro>(t2 - t1).count() / ticks << " us\n";
  TrajectoryGenerator braked = from_rest(true);
  check(braked.set_target(leaning_forward()), "the plan is refused");
  check(!plan_check.start(box, braked) && plan_check.pending(braked), "the check reads the whole plan at its start");
  for (int i = 0; i < 100; ++i) braked.step(DT);
  check(braked.brake_to_rest(), "the brake is refused");
  check(!plan_check.pending(braked), "the check of the old plan goes on after the brake");
}

// The least clearance of a self pair over the straight move from `from` to `to`, less the clearance.
double least_above_the_clearance(const sk::Guard& self, const Vector7d& from, const Vector7d& to) {
  double least = std::numeric_limits<double>::infinity();
  for (int i = 0; i <= 1000; ++i)
    for (const auto& pair : self.distances(from + i / 1000.0 * (to - from)).pairs)
      least = std::min(least, pair.clearance - self.model().self.clearance);
  return least;
}

// The check of a move into the arm ends it at its last point above the clearance, a few points a tick, and keeps a
// point further on to that point.
void the_check_of_a_move_into_the_arm_ends_it_before_the_clearance() {
  const sk::Guard& self = positronic_franka::fr3_self_guard();
  const double tolerance = positronic_franka::fr3_guard_params().path_tolerance;
  check(least_above_the_clearance(self, start_q(), into_the_arm()) < -0.01, "the move does not go into the arm");
  positronic_franka::LineCheck line(self);
  line.start(start_q(), into_the_arm());
  check(line.within_checked(into_the_arm()) == start_q(), "an unchecked point is let through");
  bool found = false;
  int ticks = 0;
  while (!found && line.pending()) {
    found = line.step(positronic_franka::PLAN_CHECK_SAMPLES);
    ++ticks;
  }
  check(found && !line.pending(), "the move into the arm is not found");
  check(ticks > 1, "the check reads the whole move in one tick");
  const Vector7d stop = line.checked_point();
  check(least_above_the_clearance(self, start_q(), stop) >= -tolerance, "the move to the stop goes into the arm");
  check(line.within_checked(into_the_arm()) == stop, "a point past the stop is not kept to the stop");
  const Vector7d halfway = start_q() + 0.5 * (stop - start_q());
  check(line.within_checked(halfway) == halfway, "a checked point is moved");
}

// A check of a gripper that opens from 0.4 to 1 reads each opening of that move, and none past it.
void a_check_covers_the_openings_of_its_gripper_move_only() {
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  positronic_franka::PlanCheck plan_check;
  plan_check.start(box_guard(a_front_wall(1.0)), traj, {0.4, 1.0});
  for (const sk::Opening& inside : {sk::Opening(0.4, 1.0), sk::Opening(1.0, 0.7), sk::Opening(0.39)})
    check(plan_check.covers(inside), "the check does not cover " + std::to_string(inside.start));
  for (const sk::Opening& past : {sk::Opening(1.0, 0.0), sk::Opening(0.3), sk::Opening()})
    check(!plan_check.covers(past), "the check covers " + std::to_string(past.start));
}

void the_check_of_a_clear_move_reaches_its_target() {
  const sk::Guard& self = positronic_franka::fr3_self_guard();
  positronic_franka::LineCheck line(self);
  line.start(start_q(), leaning_forward());
  while (line.pending()) check(!line.step(positronic_franka::PLAN_CHECK_SAMPLES), "a clear move is reported");
  check(line.checked_point() == leaning_forward() && line.within_checked(leaning_forward()) == leaning_forward(),
        "the checked move does not reach its target");
  check(positronic_franka::LineCheck(self).within_checked(leaning_forward()) == leaning_forward(),
        "with no check, a point is moved");
}

// Near the clearance, a step further into the arm is not clear, and the step back is. From a point past the clearance,
// a step that keeps the pair where it is is clear.
void a_step_that_brings_two_links_closer_than_the_clearance_is_not_clear() {
  const sk::Guard& self = positronic_franka::fr3_self_guard();
  positronic_franka::LineCheck line(self);
  line.start(start_q(), into_the_arm());
  while (line.pending() && !line.step(positronic_franka::PLAN_CHECK_SAMPLES)) {
  }
  const Vector7d near = line.checked_point();
  const Vector7d past = near + 0.05 * (into_the_arm() - start_q());
  check(!line.clear_step(near, past), "a step into the arm is clear");
  check(line.clear_step(past, near), "a step out of the arm is not clear");
  check(line.clear_step(past, past), "a hold past the clearance is not clear");
  check(!line.pending() && line.within_checked(into_the_arm()) == into_the_arm(), "the check of the move goes on");
}

// Plays moves on one LineCheck, and compares each answer with that of a guard with sides and bodies that reads every
// self pair at every point.
class EachPointRead {
 public:
  // The least clearance of a self pair above its limit at `q`.
  double least_above(const Vector7d& q) const {
    const std::vector<double> clearances = clearances_at(q);
    double least = std::numeric_limits<double>::infinity();
    for (int k = 0; k < pairs(); ++k) least = std::min(least, clearances[k] - guard_.self_pair_limit(k));
    return least;
  }

  bool step(const Vector7d& from, const Vector7d& to) {
    const bool clear = !below_a_floor(clearances_at(from), to);
    check(line_.clear_step(from, to) == clear, "a step is " + std::string(clear ? "not " : "") + "clear");
    refused += !clear;
    count(from);
    return clear;
  }

  // The check of the move for at most `ticks` ticks.
  void move(const Vector7d& from, const Vector7d& to, int ticks) {
    line_.start(from, to);
    const std::vector<double> start = clearances_at(from);
    const double change = guard_.self_rate_bounds().dot((to - from).cwiseAbs());
    const int points = std::max(guard_.params().least_samples,
                                static_cast<int>(std::ceil(change / (2 * guard_.params().path_tolerance))));
    const auto point = [&](int i) { return i >= points ? to : Vector7d(from + (to - from) * i / points); };
    count(from);
    int checked = 0;
    for (int tick = 0; tick < ticks && checked < points; ++tick) {
      bool found = false;
      for (int i = 0; i < positronic_franka::PLAN_CHECK_SAMPLES && checked < points && !found; ++i) {
        found = below_a_floor(start, point(checked + 1));
        checked += !found;
      }
      check(line_.step(positronic_franka::PLAN_CHECK_SAMPLES) == found, "a tick finds another answer");
      check(line_.checked_point() == point(checked), "the move is checked to another point");
      check(line_.pending() == (!found && checked < points), "the check ends at another point");
      ended += found;
      if (found) return;
    }
  }

  // The moves that end before a pass, the steps that are not clear, and the moves and steps from a pose less than 2 mm
  // above a limit, or below one.
  int ended = 0, refused = 0, near_above = 0, below = 0;

 private:
  static sk::ArmModel model() {
    sk::ArmModel model = fr3_with_gripper_self_pairs();
    model.bodies = fr3_with_gripper().bodies;
    return model;
  }
  int pairs() const { return static_cast<int>(guard_.model().self.pairs.size()); }
  std::vector<double> clearances_at(const Vector7d& q) const { return guard_.check_values(q); }
  bool below_a_floor(const std::vector<double>& start, const Vector7d& q) const {
    const std::vector<double> clearances = clearances_at(q);
    for (int k = 0; k < pairs(); ++k)
      if (clearances[k] < std::min(guard_.self_pair_limit(k), start[k])) return true;
    return false;
  }
  void count(const Vector7d& from) {
    const double least = least_above(from);
    near_above += least >= 0.0 && least < 0.002;
    below += least < 0.0;
  }

  const sk::Guard guard_{model(), a_front_wall(0.5).sides(), positronic_franka::fr3_guard_params()};
  positronic_franka::LineCheck line_{positronic_franka::self_guard(model(), true)};
};

class RandomPoses {
 public:
  Vector7d pose() {
    const sk::Chain chain = positronic_franka::fr3_chain();
    return chain.lower_limits() + (0.5 * (direction() + Vector7d::Ones())).cwiseProduct(
                                      Vector7d(chain.upper_limits() - chain.lower_limits()));
  }
  // Each joint from -1 to 1.
  Vector7d direction() {
    return Vector7d::NullaryExpr([this] { return std::uniform_real_distribution<double>(-1.0, 1.0)(random_); });
  }

 private:
  std::mt19937 random_{1};
};

// A slide goes on from `from` to `to` with small steps off the line, and each step starts the check of the rest again.
void compare_a_slide(EachPointRead& compared, RandomPoses& random, Vector7d from, const Vector7d& to, int steps) {
  for (int i = 0; i < steps; ++i) {
    const Vector7d slid = from + 0.002 * (random.direction() + (to - from).normalized());
    if (compared.step(from, slid)) from = slid;
    compared.move(from, to, 1);
  }
}

void on_a_recorded_stream_the_line_check_answers_as_a_check_that_reads_each_point() {
  EachPointRead compared;
  RandomPoses random;
  const std::vector<TimedTarget> targets = teleop_joint_targets();
  for (std::size_t i = 20; i < targets.size(); i += 20) {
    compared.move(targets[i - 20].q, targets[i].q, 1000);
    compare_a_slide(compared, random, targets[i - 20].q, targets[i].q, 10);
  }
}

void on_random_moves_the_line_check_answers_as_a_check_that_reads_each_point() {
  EachPointRead compared;
  RandomPoses random;
  for (int i = 0; i < 300; ++i) {
    const Vector7d from = random.pose(), to = random.pose();
    compared.move(from, to, 1000);
    compare_a_slide(compared, random, from, to, 10);
  }
  check(compared.ended > 30 && compared.refused > 30, "too few moves bring two links too close");
}

// Each slide starts less than 1 mm above or below the limit of a pair, and goes further into the arm or out of it.
void near_the_clearance_limit_the_line_check_answers_as_a_check_that_reads_each_point() {
  EachPointRead compared;
  RandomPoses random;
  for (int slides = 0; slides < 100;) {
    Vector7d above = random.pose(), below = random.pose();
    if (!(compared.least_above(above) > 0.0 && compared.least_above(below) < 0.0)) continue;
    const Vector7d out = above, into = below;
    while (compared.least_above(above) - compared.least_above(below) > 0.001) {
      const Vector7d middle = 0.5 * (above + below);
      (compared.least_above(middle) > 0.0 ? above : below) = middle;
    }
    for (const Vector7d& from : {above, below})
      for (const Vector7d& to : {into, out}) {
        compared.move(from, to, 1000);
        compare_a_slide(compared, random, from, to, 10);
        ++slides;
      }
  }
  check(compared.near_above > 300 && compared.below > 300, "too few moves start near the limit, on each side of it");
  check(compared.ended > 30 && compared.refused > 100, "too few moves bring two links too close");
}

// The normal of a wall that the plan of retarget_near_a_wall() comes near.
const Eigen::Vector3d NEAR_WALL_NORMAL = Eigen::Vector3d(-0.31894565166092725, -0.91076013913642195, 0.26227779213420205);

sk::Guard near_wall_at(double d) {
  return box_guard(WorkspaceBounds({{"w", SideKind::kSurface, NEAR_WALL_NORMAL, d, 0.0, -0.005}}));
}

// A retarget during a move, whose plan points stay inside near_wall_at(near_wall_distance(traj)), while a brake from
// a point 0.21 s to 0.25 s on comes to rest past that wall.
TrajectoryGenerator retarget_near_a_wall() {
  Vector7d first, second;
  first << 0.62520429145453038, -0.49309262370878515, -0.70054643723407484, -0.2978195229997187, 0.63361187432811483,
      -0.7112821776950311, 0.56662463703887034;
  second << -0.011708323274295364, -0.97876905691563443, 0.16897163302506948, -2.50491550438946,
      -0.062359280806135273, 1.7664248013955854, 0.85755696103433554;
  TrajectoryGenerator traj(1.0);
  traj.set_phase_synchronization(true);
  traj.start_at_rest(START);
  traj.step(0.0);
  check(traj.set_target(start_q() + first), "the first plan is refused");
  for (int i = 0; i < 62; ++i) traj.step(DT);
  check(traj.set_target(second), "the retarget is refused");
  return traj;
}

std::vector<double> every_ms_of(const TrajectoryGenerator& traj) {
  std::vector<double> every_ms;
  for (double t = 0.0; t <= traj.duration(); t += DT) every_ms.push_back(t);
  return every_ms;
}

// The wall 3 mm below the least distance of the plan to its floor.
double near_wall_distance(const TrajectoryGenerator& traj) {
  return 3.0 - least_past_floor(near_wall_at(3.0), traj, every_ms_of(traj)) + 0.003;
}

// The check finds the brake from a later point that comes to rest past the wall, while a brake from where the plan is
// now stays inside.
void a_brake_from_a_later_point_that_rests_past_a_side_is_found() {
  TrajectoryGenerator traj = retarget_near_a_wall();
  const double d = near_wall_distance(traj);
  const sk::Guard box = near_wall_at(d);
  const double tolerance = positronic_franka::fr3_guard_params().path_tolerance;
  check(least_past_floor(box, traj, every_ms_of(traj)) >= -tolerance, "a point of the plan passes the wall");
  const std::optional<FoundPass> pass = first_pass(box, traj);
  check(pass && pass->side == "w" && pass->on_a_brake, "the rest of the brake past the wall is not found");
  positronic_franka::PlanCheck plan_check;
  check(!plan_check.start(box, traj), "the first points of the plan or their brakes pass the wall");
  check(plan_check.brakes_at(pass->view(), box, traj), "a brake from where the plan is now passes the wall");
  check(!plan_check.brakes_at(pass->view(), near_wall_at(d - 0.03), traj),
        "a brake from where the plan is now stays inside a wall 3 cm nearer");
}

// A check that starts 0.18 s into the plan finds the brake past the wall at its start, from the brakes of its first
// points, so a target at each tick does not outrun it.
void the_start_of_a_check_reads_the_brakes_from_its_first_points() {
  TrajectoryGenerator traj = retarget_near_a_wall();
  const sk::Guard box = near_wall_at(near_wall_distance(traj));
  for (int i = 0; i < 180; ++i) traj.step(DT);
  positronic_franka::PlanCheck plan_check;
  const std::optional<positronic_franka::PlanPass> pass = plan_check.start(box, traj);
  check(pass && pass->side == "w" && pass->on_a_brake, "the start does not find the brake past the wall");
}

// After a tick that plays 0.2 s of the plan, the next brake the check reads is from ahead of the arm.
void after_a_long_tick_the_check_reads_the_brake_ahead_of_the_arm() {
  TrajectoryGenerator traj = retarget_near_a_wall();
  const sk::Guard box = near_wall_at(near_wall_distance(traj));
  positronic_franka::PlanCheck plan_check;
  check(!plan_check.start(box, traj), "the first points of the plan or their brakes pass the wall");
  traj.step(0.2);
  const std::optional<positronic_franka::PlanPass> pass = plan_check.step(box, traj);
  check(pass && pass->side == "w" && pass->on_a_brake, "the check reads a brake from behind the arm");
}

// The least distance of a bounded part to its floor at the wall of `box`, at `q`.
double least_to_floor(const sk::Guard& box, const std::array<double, 7>& q) {
  double least = std::numeric_limits<double>::infinity();
  for (const auto& row : box.distances(as_vector(q)).planes) least = std::min(least, row.distance - row.floor);
  return least;
}

// 0.64 s into the plan of a retarget, a brake goes 6 mm nearer to a wall than the plan and the rest of the brake. With
// the wall 3 mm below the nearer of where the brake starts and where it rests, the brake passes the wall on its way.
void a_brake_that_passes_a_side_on_its_way_to_rest_is_found() {
  Vector7d first, second;
  first << -0.37128516367420261, 0.15414960479555831, 0.020194122779536097, -0.62510562064245756, 0.62059733011558016,
      -0.64643602118329868, 0.24216851150545615;
  second << 0.47688647906165066, -1.3522170130632829, 0.41860530453725603, -2.4349390713296351, -0.65080614803555104,
      2.2293056906695607, 0.75169446110188387;
  const Eigen::Vector3d n(-0.97102257662044344, -0.1027313373289855, -0.21578097233999444);
  TrajectoryGenerator traj(1.0);
  traj.set_phase_synchronization(true);
  traj.start_at_rest(START);
  traj.step(0.0);
  check(traj.set_target(start_q() + first), "the first plan is refused");
  for (int i = 0; i < 246; ++i) traj.step(DT);
  check(traj.set_target(second), "the retarget is refused");
  for (int i = 0; i < 640; ++i) traj.step(DT);
  const auto wall_at = [&](double d) { return box_guard(WorkspaceBounds({{"w", SideKind::kSurface, n, d, 0.0, -0.005}})); };
  const std::optional<std::vector<std::array<double, 7>>> brake =
      traj.brake_poses_at(traj.elapsed(), positronic_franka::PLAN_CHECK_SPACING_S);
  check(brake.has_value(), "the brake is refused");
  const sk::Guard far = wall_at(3.0);
  const double ends = std::min(least_to_floor(far, traj.position_at(traj.elapsed())), least_to_floor(far, brake->back()));
  const sk::Guard box = wall_at(3.0 - ends + 0.003);
  positronic_franka::PlanCheck plan_check;
  plan_check.start(box, traj);
  check(least_to_floor(box, brake->back()) >= 0.0, "the brake comes to rest past the wall");
  check(!plan_check.brakes_at(positronic_franka::PlanPass{"w", true}, box, traj),
        "the brake that passes the wall on its way is let through");
}

// Near a side the plan plays at a velocity scale that steps in halves, down to LEAST_VELOCITY_SCALE, so that no part
// moves toward a side faster than twice the approach rate while it is more than 5 mm above its floor. The plan still
// ends at its target.
void near_a_side_the_velocity_scale_steps_in_halves_and_the_plan_ends_at_its_target() {
  const sk::Guard box = box_guard(a_front_wall(0.42));
  const Vector7d target = box.clip(start_q(), leaning_forward()).q;
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(target), "the plan is refused");
  int steps = 0, fast = 0, ticks = 0;
  sk::Guard::Scratch scratch;
  while (traj.active() && ticks < 20000) {
    const positronic_franka::VelocityStep step = positronic_franka::velocity_step_near(box, traj, DT, scratch);
    if (step.scale != traj.velocity_scale()) {
      ++steps;
      const double halvings = -std::log2(step.scale);
      check(halvings >= 0.0 && halvings <= 6.0 && halvings == std::round(halvings),
            "the scale " + std::to_string(step.scale) + " is not 1 over a power of 2 up to 64");
      check(step.scale > traj.velocity_scale() || (step.slowest && *step.slowest == "front"),
            "a step down does not name the front wall");
      check(traj.set_velocity_scale(step.scale), "the plan at the new scale is refused");
    }
    const Vector7d q = as_vector(traj.position());
    double gap = std::numeric_limits<double>::infinity();
    for (const auto& row : box.distances(q).planes) gap = std::min(gap, row.distance - row.floor);
    if (gap > 0.005 && box.speed_scale(q, as_vector(traj.velocity()) * DT, DT).s < 0.5) ++fast;
    traj.step(DT);
    ++ticks;
  }
  check(steps > 0 && steps <= 8, "the scale changes " + std::to_string(steps) + " times");
  check(fast == 0, std::to_string(fast) + " ticks move toward the wall faster than twice the approach rate");
  check((as_vector(traj.position()) - target).cwiseAbs().maxCoeff() < 1e-9, "the plan does not end at its target");
}

void far_from_the_sides_the_velocity_scale_stays_1() {
  const sk::Guard box = box_guard(a_front_wall(1.0));
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  sk::Guard::Scratch scratch;
  while (traj.active()) {
    const positronic_franka::VelocityStep step = positronic_franka::velocity_step_near(box, traj, DT, scratch);
    check(step.scale == 1.0 && !step.slowest, "the scale steps far from the wall");
    traj.step(DT);
  }
}

// A trajectory whose planner refuses each brake.
struct RefusesBrakes {
  bool brake_to_rest() { return false; }
};

// A plan and a line from the arm's home pose to the fold of fr3_gripper_near_link1() keep every gripper pair above the
// gripper clearance and every arm pair above the arm clearance, so neither check stops it.
void a_move_that_keeps_a_gripper_pair_above_the_gripper_clearance_passes() {
  const sk::Guard guard(fr3_with_gripper_self_pairs(), {}, positronic_franka::fr3_guard_params());
  Vector7d home;
  home << 0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785;
  const Vector7d fold = fr3_gripper_near_link1();
  TrajectoryGenerator traj(DYNAMICS_FACTOR);
  traj.set_phase_synchronization(true);
  traj.start_at_rest({home(0), home(1), home(2), home(3), home(4), home(5), home(6)});
  traj.step(0.0);
  check(traj.set_target(fold), "the plan is refused");
  const std::optional<FoundPass> pass = first_pass(guard, traj);
  check(!pass, "the plan check stops the move at " + (pass ? pass->side : std::string()));
  positronic_franka::LineCheck line(guard);
  line.start(home, fold);
  bool found = false;
  while (!found && line.pending()) found = line.step(positronic_franka::PLAN_CHECK_SAMPLES);
  check(!found, "the line check stops the move");
}

// A plan whose brake from where it is now the planner refuses.
struct RefusesABrakeNow {
  double elapsed() const { return 0.0; }
  template <typename Visit>
  bool for_each_brake_pose(double, double, Visit&&) const {
    return false;
  }
};

// A refused brake now is no stop that passes a floor, so the loop brakes, and brake_before raises.
void a_brake_from_a_later_point_past_a_side_brakes_when_the_planner_refuses_a_brake_now() {
  const sk::Guard box = box_guard(a_front_wall(1.0));
  positronic_franka::PlanCheck plan_check;
  check(plan_check.brakes_at(positronic_franka::PlanPass{"front", true}, box, RefusesABrakeNow{}),
        "a later brake past a side with a refused brake now keeps the plan");
  check(plan_check.brakes_at(positronic_franka::PlanPass{"front", false}, box, RefusesABrakeNow{}),
        "a point of the plan past a side keeps the plan");
}

void a_refused_brake_before_a_side_raises() {
  RefusesBrakes traj;
  try {
    positronic_franka::brake_before(traj, "front");
  } catch (const std::runtime_error& e) {
    check(std::string(e.what()).find("front") != std::string::npos, "the error does not name the side");
    return;
  }
  check(false, "a refused brake does not raise");
}

// A part keeps a side at its hull, also where the margin inside the side is wider than PLAN_CHECK_HULL_BAND: here the
// capsule enters the margin, and the hull stays 1 cm clear of it.
void a_plan_whose_hull_stays_outside_a_wide_margin_passes() {
  constexpr double kMargin = 0.04, kCapsuleRadius = 0.05;
  sk::ArmModel model = fr3_with_gripper();
  model.self.pairs.clear();
  for (sk::Body& body : model.bodies) body.in_planes = false;
  sk::Body& pads = model.bodies.back();
  pads.in_planes = true;
  pads.capsule.radius = kCapsuleRadius;
  pads.hull = pads.capsule.a.transpose();
  TrajectoryGenerator traj = from_rest(true);
  check(traj.set_target(leaning_forward()), "the plan is refused");
  double furthest = pad_x(start_q());
  for (double t = 0.0; t <= traj.duration(); t += DT)
    furthest = std::max(furthest, pad_x(as_vector(traj.position_at(t))));
  const auto side_at = [&](double wall) {
    const WorkspaceBounds bounds({{"front", SideKind::kSurface, -Eigen::Vector3d::UnitX(), wall, -kMargin, -kMargin}});
    return plan_side(sk::Guard(model, bounds.sides(), positronic_franka::fr3_guard_params()), traj);
  };
  check(!side_at(furthest + kMargin + 0.01), "a plan whose hull stays outside the margin is reported");
  const auto side = side_at(furthest + kMargin - 0.01);
  check(side && *side == "front", "a plan whose hull enters the margin is not found");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"a_plan_that_stays_inside_the_box_passes", a_plan_that_stays_inside_the_box_passes},
      {"a_plan_past_a_side_is_found", a_plan_past_a_side_is_found},
      {"a_plan_whose_hull_stays_outside_a_wide_margin_passes",
       a_plan_whose_hull_stays_outside_a_wide_margin_passes},
      {"a_plan_that_starts_past_a_floor_and_moves_away_passes", a_plan_that_starts_past_a_floor_and_moves_away_passes},
      {"the_check_reads_the_rest_of_the_plan", the_check_reads_the_rest_of_the_plan},
      {"with_phase_synchronization_a_plan_from_rest_follows_the_joint_line",
       with_phase_synchronization_a_plan_from_rest_follows_the_joint_line},
      {"with_time_synchronization_a_plan_from_rest_can_leave_the_joint_line",
       with_time_synchronization_a_plan_from_rest_can_leave_the_joint_line},
      {"a_retarget_during_a_fast_move_overshoots_and_the_check_finds_it",
       a_retarget_during_a_fast_move_overshoots_and_the_check_finds_it},
      {"a_pass_between_the_points_of_a_long_plan_is_found", a_pass_between_the_points_of_a_long_plan_is_found},
      {"a_retarget_plan_that_brings_two_links_too_close_is_found",
       a_retarget_plan_that_brings_two_links_too_close_is_found},
      {"a_brake_reports_that_it_is_planned", a_brake_reports_that_it_is_planned},
      {"the_check_of_a_long_plan_reads_its_first_points_and_brakes_then_one_of_each_a_tick",
       the_check_of_a_long_plan_reads_its_first_points_and_brakes_then_one_of_each_a_tick},
      {"a_brake_from_a_later_point_that_rests_past_a_side_is_found",
       a_brake_from_a_later_point_that_rests_past_a_side_is_found},
      {"the_start_of_a_check_reads_the_brakes_from_its_first_points",
       the_start_of_a_check_reads_the_brakes_from_its_first_points},
      {"after_a_long_tick_the_check_reads_the_brake_ahead_of_the_arm",
       after_a_long_tick_the_check_reads_the_brake_ahead_of_the_arm},
      {"a_brake_that_passes_a_side_on_its_way_to_rest_is_found", a_brake_that_passes_a_side_on_its_way_to_rest_is_found},
      {"near_a_side_the_velocity_scale_steps_in_halves_and_the_plan_ends_at_its_target",
       near_a_side_the_velocity_scale_steps_in_halves_and_the_plan_ends_at_its_target},
      {"far_from_the_sides_the_velocity_scale_stays_1", far_from_the_sides_the_velocity_scale_stays_1},
      {"a_brake_from_a_later_point_past_a_side_brakes_when_the_planner_refuses_a_brake_now",
       a_brake_from_a_later_point_past_a_side_brakes_when_the_planner_refuses_a_brake_now},
      {"a_move_that_keeps_a_gripper_pair_above_the_gripper_clearance_passes",
       a_move_that_keeps_a_gripper_pair_above_the_gripper_clearance_passes},
      {"a_refused_brake_before_a_side_raises", a_refused_brake_before_a_side_raises},
      {"the_check_of_a_move_into_the_arm_ends_it_before_the_clearance",
       the_check_of_a_move_into_the_arm_ends_it_before_the_clearance},
      {"a_check_covers_the_openings_of_its_gripper_move_only", a_check_covers_the_openings_of_its_gripper_move_only},
      {"the_check_of_a_clear_move_reaches_its_target", the_check_of_a_clear_move_reaches_its_target},
      {"a_step_that_brings_two_links_closer_than_the_clearance_is_not_clear",
       a_step_that_brings_two_links_closer_than_the_clearance_is_not_clear},
      {"on_a_recorded_stream_the_line_check_answers_as_a_check_that_reads_each_point",
       on_a_recorded_stream_the_line_check_answers_as_a_check_that_reads_each_point},
      {"on_random_moves_the_line_check_answers_as_a_check_that_reads_each_point",
       on_random_moves_the_line_check_answers_as_a_check_that_reads_each_point},
      {"near_the_clearance_limit_the_line_check_answers_as_a_check_that_reads_each_point",
       near_the_clearance_limit_the_line_check_answers_as_a_check_that_reads_each_point},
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
  std::cout << (tests.size() - failed) << "/" << tests.size() << " passed\n";
  return failed == 0 ? 0 : 1;
}
