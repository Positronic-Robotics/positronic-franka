#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include <ruckig/ruckig.hpp>

#include "impedance_law.hpp"

namespace positronic_franka {

// Panda joint limits (rad/s, rad/s^2, rad/s^3)
constexpr std::array<double, 7> PANDA_BASE_VELOCITY_LIMITS = {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
constexpr std::array<double, 7> PANDA_BASE_ACCELERATION_LIMITS = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0};
constexpr std::array<double, 7> PANDA_BASE_JERK_LIMITS = {5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0};

// The joint position range that a brake keeps to, rad.
struct JointRange {
  std::array<double, 7> lower;
  std::array<double, 7> upper;
};

// The least and the most position of one joint of a brake over `duration` s: the two ends of each jerk segment of its
// profile, and each time in a segment where its velocity is 0. Ruckig's own extrema also hold the target position,
// which a velocity brake does not have.
inline std::pair<double, double> brake_position_extrema(const ruckig::Profile& p, double duration) {
  double lowest = std::numeric_limits<double>::infinity();
  double highest = -lowest;
  const auto hold = [&](double t, double p0, double v0, double a0, double j) {
    const double at = std::get<0>(ruckig::integrate(t, p0, v0, a0, j));
    lowest = std::min(lowest, at);
    highest = std::max(highest, at);
  };
  // The joint moves by p0 + v0 t + a0 t^2 / 2 + j t^3 / 6 on a segment of `length` s.
  const auto segment = [&](double length, double p0, double v0, double a0, double j) {
    hold(0.0, p0, v0, a0, j);
    hold(length, p0, v0, a0, j);
    const double d = a0 * a0 - 2.0 * j * v0;
    std::array<double, 2> stops = {-1.0, -1.0};
    if (j != 0.0 && d >= 0.0)
      stops = {(-a0 - std::sqrt(d)) / j, (-a0 + std::sqrt(d)) / j};
    else if (j == 0.0 && a0 != 0.0)
      stops[0] = -v0 / a0;
    for (double stop : stops)
      if (stop > 0.0 && stop < length) hold(stop, p0, v0, a0, j);
  };
  // A brake profile of the start state leaves the rest of its two segments at 0.
  for (size_t k = 0; k < 2; ++k)
    if (p.brake.t[k] > 0.0) segment(p.brake.t[k], p.brake.p[k], p.brake.v[k], p.brake.a[k], p.brake.j[k]);
  for (size_t k = 0; k < 7; ++k) segment(p.t[k], p.p[k], p.v[k], p.a[k], p.j[k]);
  // After its last segment the joint keeps its acceleration up to the end of the brake.
  segment(std::max(0.0, duration - p.brake.duration - p.t_sum.back()), p.p.back(), p.v.back(), p.a.back(), 0.0);
  return {lowest, highest};
}

// Ruckig trajectory generator, evaluated at libfranka's measured period: fixed 1 ms steps produce
// velocity and acceleration discontinuities under non-RT scheduling.
class TrajectoryGenerator {
 public:
  static constexpr double NOMINAL_DT = 1.0 / 1000.0;

  // How far a brake may take a joint past its range, rad.
  static constexpr double BRAKE_RANGE_TOLERANCE = 1e-9;

  // Whether `brake`, read every NOMINAL_DT and at its end, takes a joint more than BRAKE_RANGE_TOLERANCE past `range`.
  static bool brake_leaves_range_by_points(const ruckig::Trajectory<7>& brake, const JointRange& range) {
    std::array<double, 7> pos, vel, acc;
    const double duration = brake.get_duration();
    for (double t = NOMINAL_DT;; t += NOMINAL_DT) {
      brake.at_time(std::min(t, duration), pos, vel, acc);
      for (size_t i = 0; i < 7; ++i)
        if (pos[i] > range.upper[i] + BRAKE_RANGE_TOLERANCE || pos[i] < range.lower[i] - BRAKE_RANGE_TOLERANCE)
          return true;
      if (t >= duration) return false;
    }
  }

  // Whether each joint of `brake` stays inside `range` over all of its duration, by brake_position_extrema. A brake of
  // more than one section returns false.
  static bool brake_stays_inside(const ruckig::Trajectory<7>& brake, const JointRange& range) {
    const auto sections = brake.get_profiles();
    if (sections.size() != 1) return false;
    for (size_t i = 0; i < 7; ++i) {
      const auto [lowest, highest] = brake_position_extrema(sections[0][i], brake.get_duration());
      if (lowest < range.lower[i] || highest > range.upper[i]) return false;
    }
    return true;
  }

  explicit TrajectoryGenerator(double dynamics_factor, std::optional<JointRange> brake_range = std::nullopt)
      : brake_range_(brake_range) {
    input_.synchronization = ruckig::Synchronization::Time;
    input_.target_velocity.fill(0.0);
    input_.target_acceleration.fill(0.0);
    for (size_t i = 0; i < 7; ++i) {
      velocity_limit_[i] = PANDA_BASE_VELOCITY_LIMITS[i] * dynamics_factor;
      input_.max_velocity[i] = velocity_limit_[i];
      input_.max_acceleration[i] = PANDA_BASE_ACCELERATION_LIMITS[i] * dynamics_factor;
      input_.max_jerk[i] = PANDA_BASE_JERK_LIMITS[i] * dynamics_factor;
    }
  }

  // libfranka's joint motion generator starts at rest at q_d. A plan seeded with the measured velocity
  // commands a velocity step on the first tick, and the robot stops with an acceleration discontinuity.
  void start_at_rest(const std::array<double, 7>& q_d) {
    ++command_number_;
    input_.control_interface = ruckig::ControlInterface::Position;
    input_.current_position = q_d;
    input_.current_velocity.fill(0.0);
    input_.current_acceleration.fill(0.0);
    input_.target_position = q_d;
    playing_plan_target_.reset();
    replan_();
  }

  // Returns whether the plan to the new target was accepted; on failure the previous plan keeps playing.
  // A target equal to the target of the playing plan keeps that plan, also after the plan ends. A new plan re-times
  // every joint, and Ruckig often refuses one from the rounding residue at the end of a plan (error -111).
  bool set_target(const Vector7d& target) {
    ++command_number_;
    std::array<double, 7> position;
    for (size_t i = 0; i < 7; ++i) position[i] = target[i];
    if (playing_plan_target_ == position) return true;
    input_.control_interface = ruckig::ControlInterface::Position;
    input_.target_position = position;
    if (!replan_()) return false;
    playing_plan_target_ = position;
    return true;
  }

  // Brakes every joint to zero speed, and the arm rests where the brake ends. A plan back to the position
  // at the stop call is refused often, and a refused plan keeps the arm going to the old target.
  // Returns whether the brake was planned.
  bool brake_to_rest() {
    ++command_number_;
    input_.control_interface = ruckig::ControlInterface::Velocity;
    ruckig::Trajectory<7> brake;
    if (!plan_brake_(input_, brake)) {
      std::cerr << "Ruckig brake planning failed" << std::endl;
      return false;
    }
    play_(brake);
    playing_plan_target_.reset();
    return true;
  }

  // With phase synchronization a plan from rest follows the straight joint line to its target. The default is time
  // synchronization, whose plans can leave that line.
  void set_phase_synchronization(bool phase) {
    input_.synchronization = phase ? ruckig::Synchronization::Phase : ruckig::Synchronization::Time;
  }

  // The position of the playing plan `t` seconds after it was planned.
  std::array<double, 7> position_at(double t) const {
    if (!planned_) return input_.current_position;
    std::array<double, 7> pos;
    trajectory_.at_time(std::clamp(t, 0.0, duration_), pos);
    return pos;
  }

  // The velocity of the plan at its full pace `t` seconds after it was planned, rad/s.
  std::array<double, 7> velocity_at(double t) const {
    std::array<double, 7> pos, vel{}, acc;
    if (planned_) trajectory_.at_time(std::clamp(t, 0.0, duration_), pos, vel, acc);
    return vel;
  }

  // Advances the trajectory by `dt_s` seconds and returns the position. libfranka reports a zero period
  // on the first tick, and that tick must command the start position.
  // `pace`, in [0, 1], is the share of its speed at which the plan plays: the arm stays on the path of the plan, and at
  // 0 it rests on it. Plan and pace together change the speed of a joint at most at twice the acceleration limit.
  std::array<double, 7> step(double dt_s, double pace = 1.0) {
    if (!planned_) return input_.current_position;

    const double dt = std::max(dt_s, 0.0);
    const double share = pace >= 1.0 && share_ == 1.0 ? 1.0 : share_within_acceleration_(dt, pace);
    cumulative_time_ += share * dt;

    double t = std::min(cumulative_time_, duration_);
    std::array<double, 7> pos, vel, acc;
    trajectory_.at_time(t, pos, vel, acc);
    if (share < 1.0 || share_ < 1.0) {
      for (size_t i = 0; i < 7; ++i) {
        vel[i] *= share;
        acc[i] = dt > 0.0 ? (vel[i] - input_.current_velocity[i]) / dt : 0.0;
      }
    }
    share_ = share;

    input_.current_position = pos;
    input_.current_velocity = vel;
    input_.current_acceleration = acc;

    if (cumulative_time_ >= duration_) active_ = false;
    return pos;
  }

  bool active() const { return active_; }

  // How long the playing plan has played, in seconds.
  double elapsed() const { return cumulative_time_; }

  // Where the plan is now, and how fast it moves, rad/s.
  const std::array<double, 7>& position() const { return input_.current_position; }
  const std::array<double, 7>& velocity() const { return input_.current_velocity; }

  // The velocity limit of each joint at a velocity scale of 1, rad/s.
  const std::array<double, 7>& velocity_limit() const { return velocity_limit_; }

  // The acceleration limit of each joint, rad/s^2.
  double acceleration_limit() const { return input_.max_acceleration[0]; }

  // The share of velocity_limit() that the plans keep to, in (0, 1].
  double velocity_scale() const { return velocity_scale_; }

  // Sets the velocity scale, and plans again to the target of the playing plan with it. Returns whether that plan was
  // accepted; on a refusal the old plan and the old scale stay. With no plan to a target playing, the next plan takes
  // the scale.
  bool set_velocity_scale(double scale) {
    const double old_scale = std::exchange(velocity_scale_, scale);
    set_max_velocity_();
    if (!playing_plan_target_ || !active_) return true;
    input_.control_interface = ruckig::ControlInterface::Position;
    input_.target_position = *playing_plan_target_;
    if (replan_()) return true;
    velocity_scale_ = old_scale;
    set_max_velocity_();
    return false;
  }

  // The poses of a brake from the plan `t` seconds after it was planned: `spacing` seconds apart, and where it comes to
  // rest. Empty when the planner refuses it.
  std::optional<std::vector<std::array<double, 7>>> brake_poses_at(double t, double spacing) const {
    std::vector<std::array<double, 7>> poses;
    const auto keep = [&poses](const std::array<double, 7>& pose) {
      poses.push_back(pose);
      return true;
    };
    if (!for_each_brake_pose(t, spacing, keep)) return std::nullopt;
    return poses;
  }

  // Gives each pose of brake_poses_at, in order, to `visit` until it returns false, and keeps none of them. Returns
  // false when the planner refuses the brake.
  template <typename Visit>
  bool for_each_brake_pose(double t, double spacing, Visit&& visit) const {
    if (!planned_) {
      visit(input_.current_position);
      return true;
    }
    ruckig::InputParameter<7> brake_input = input_;
    trajectory_.at_time(std::clamp(t, 0.0, duration_), brake_input.current_position, brake_input.current_velocity,
                        brake_input.current_acceleration);
    ruckig::Trajectory<7> brake;
    if (!plan_brake_(brake_input, brake)) return false;
    std::array<double, 7> pos, vel, acc;
    for (double s = spacing; s < brake.get_duration(); s += spacing) {
      brake.at_time(s, pos, vel, acc);
      if (!visit(std::as_const(pos))) return true;
    }
    brake.at_time(brake.get_duration(), pos, vel, acc);
    visit(std::as_const(pos));
    return true;
  }

  // Counts the plans; each accepted plan or brake gets the next number.
  std::uint64_t plan_number() const { return plan_number_; }

  // Counts the targets, brakes and holds asked for, also a refused or repeated one. A velocity scale does not count.
  std::uint64_t command_number() const { return command_number_; }

  // Whether the playing plan is a brake or a hold, with no target.
  bool brakes() const { return !playing_plan_target_; }

  // How long the planned trajectory runs, in seconds. The move deadline adds it to the settle
  // budget, so a slow `relative_dynamics_factor` (down to 0.0001) is not cut off by a flat constant.
  double duration() const { return duration_; }

 private:
  // The share of its speed nearest to `pace` that changes the speed of no joint in `dt` by more than twice the
  // acceleration limit. The plan alone changes it by up to the limit, so the share now always keeps to that.
  double share_within_acceleration_(double dt, double pace) const {
    const double change = 2.0 * input_.max_acceleration[0] * dt;  // the limit is the same on each joint
    const auto keeps = [&](double share) {
      std::array<double, 7> pos, vel, acc;
      trajectory_.at_time(std::min(cumulative_time_ + share * dt, duration_), pos, vel, acc);
      for (size_t i = 0; i < 7; ++i)
        if (std::abs(share * vel[i] - input_.current_velocity[i]) > change) return false;
      return true;
    };
    double wanted = std::clamp(pace, 0.0, 1.0);
    if (keeps(wanted)) return wanted;
    double kept = share_;
    for (int i = 0; i < 12; ++i) {
      const double middle = 0.5 * (kept + wanted);
      (keeps(middle) ? kept : wanted) = middle;
    }
    return kept;
  }

  void set_max_velocity_() {
    for (size_t i = 0; i < 7; ++i) input_.max_velocity[i] = velocity_limit_[i] * velocity_scale_;
  }

  // A brake of every joint to zero speed from the state in `from`. The joints stop together, unless that takes a
  // joint past brake_range_: then each joint stops as soon as it can, which keeps it in the range that the plan kept.
  bool plan_brake_(ruckig::InputParameter<7> from, ruckig::Trajectory<7>& brake) const {
    from.control_interface = ruckig::ControlInterface::Velocity;
    ruckig::Ruckig<7> otg{NOMINAL_DT};
    if (otg.calculate(from, brake) < 0) return false;
    if (!brake_range_ || !leaves_brake_range_(brake, from.current_position)) return true;
    from.synchronization = ruckig::Synchronization::None;
    ruckig::Trajectory<7> alone;
    if (otg.calculate(from, alone) < 0) {
      // A brake past a limit still stops the arm, where no brake does not.
      std::cerr << "Ruckig per-joint brake planning failed: the brake goes past the joint range" << std::endl;
      return true;
    }
    brake = alone;
    return true;
  }

  // Whether `brake`, read every NOMINAL_DT and at its end, takes a joint past brake_range_, or farther past it than
  // `start`. Ruckig's position extrema of a velocity brake are wrong, so the brake is read point by point, unless the
  // extrema of its segments keep each joint inside.
  bool leaves_brake_range_(const ruckig::Trajectory<7>& brake, const std::array<double, 7>& start) const {
    JointRange range;
    for (size_t i = 0; i < 7; ++i) {
      range.lower[i] = std::min(brake_range_->lower[i], start[i]);
      range.upper[i] = std::max(brake_range_->upper[i], start[i]);
    }
    if (brake_stays_inside(brake, range)) return false;
    return brake_leaves_range_by_points(brake, range);
  }

  void play_(const ruckig::Trajectory<7>& next) {
    trajectory_ = next;
    planned_ = true;
    cumulative_time_ = 0.0;
    duration_ = trajectory_.get_duration();
    active_ = true;
    share_ = 1.0;
    ++plan_number_;
  }

  bool replan_() {
    // Swap only on success: evaluating a default-constructed trajectory feeds NaN into libfranka and
    // kills the control thread. On failure the previous plan keeps playing.
    ruckig::Trajectory<7> next;
    auto result = otg_.calculate(input_, next);
    if (result < 0) {
      std::cerr << "Ruckig trajectory planning failed (error " << static_cast<int>(result) << ")" << std::endl;
      return false;
    }
    play_(next);
    return true;
  }

  ruckig::Ruckig<7> otg_{NOMINAL_DT};
  ruckig::InputParameter<7> input_;
  ruckig::Trajectory<7> trajectory_;
  // Where the playing plan ends; empty while it is a brake or the hold of `start_at_rest`.
  std::optional<std::array<double, 7>> playing_plan_target_;
  double cumulative_time_ = 0.0;
  double duration_ = 0.0;
  bool active_ = false;
  bool planned_ = false;
  std::uint64_t plan_number_ = 0;
  std::uint64_t command_number_ = 0;
  std::optional<JointRange> brake_range_;
  std::array<double, 7> velocity_limit_{};
  double velocity_scale_ = 1.0;
  // The share of the speed of the plan at which the last step played it.
  double share_ = 1.0;
};

}  // namespace positronic_franka
