#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <shared_kinematics/shared_kinematics.hpp>

#include "fr3_arm.hpp"
#include "impedance_law.hpp"
#include "trajectory_generator.hpp"
#include "workspace_bounds.hpp"

namespace positronic_franka {

// The position loop checks a plan at points this far apart in time, and the path of a brake from each of them:
// PLAN_CHECK_SAMPLES points and PLAN_CHECK_BRAKES brakes when the plan starts, then one more of each at each tick, so
// the check stays ahead of the arm.
constexpr double PLAN_CHECK_SPACING_S = 0.01;
constexpr int PLAN_CHECK_SAMPLES = 16;
constexpr int PLAN_CHECK_BRAKES = 4;
// The measured opening of a gripper that stands still moves by less than this.
constexpr double OPENING_TOLERANCE = 0.02;
// The check reads the hull of a part only nearer than this to a side, or to the widest margin inside a side, m, and
// the capsule that holds it farther away.
constexpr double PLAN_CHECK_HULL_BAND = 0.02;

// Where the plan check finds a bounded part past its floor at a side, or two links closer than the clearance.
struct PlanPass {
  // The side, or SELF_COLLISION_KEY. It views a name in the storage of the check that found it, valid until the next
  // start or step of that check, or its end. brakes_at keeps it valid.
  std::string_view side;
  // Whether it is on a brake from a point of the plan, not at a point of the plan.
  bool on_a_brake = false;
};

// The check of the playing plan against the sides and the self pairs of a guard: its points, and the path of a brake
// from each of them. The floor of each check is its floor, or its value where the check started when that is
// less, less the path tolerance. Its calls keep their work in the check, so a call after the first with the same
// guard takes no heap memory.
class PlanCheck {
 public:
  // Starts the check of the plan that `traj` plays now, from where it is, and checks its first points and brakes, with
  // the gripper at `opening` all the while.
  std::optional<PlanPass> start(const shared_kinematics::Guard& guard, const TrajectoryGenerator& traj,
                                const shared_kinematics::Opening& opening = {}) {
    plan_ = traj.plan_number();
    opening_ = opening;
    next_point_ = traj.elapsed();
    next_brake_ = traj.elapsed();
    distances_at_(guard, traj.position_at(next_point_), start_);
    floors_of_(guard, start_);
    values_.reserve(floors_.size());
    std::optional<PlanPass> pass;
    for (int i = 0; i < PLAN_CHECK_SAMPLES && !pass && next_point_ < traj.duration(); ++i)
      pass = check_next_point_(guard, traj);
    for (int i = 0; i < PLAN_CHECK_BRAKES && !pass && next_brake_ < traj.duration(); ++i)
      pass = check_next_brake_(guard, traj);
    return pass;
  }

  // Whether points of the plan that the check started on, or brakes from them, are left to check.
  bool pending(const TrajectoryGenerator& traj) const {
    return plan_ != 0 && traj.plan_number() == plan_ &&
           (next_point_ < traj.duration() || next_brake_ < traj.duration());
  }

  // Whether the check reads each opening of `opening`, up to OPENING_TOLERANCE.
  bool covers(const shared_kinematics::Opening& opening) const {
    const auto [low, high] = std::minmax(opening_.start, opening_.end);
    const auto [least, most] = std::minmax(opening.start, opening.end);
    return least >= low - OPENING_TOLERANCE && most <= high + OPENING_TOLERANCE;
  }

  // Checks the next point of the plan, and the path of a brake from the next point whose brake is not checked. A brake
  // that the planner refuses passes the nearest floor.
  std::optional<PlanPass> step(const shared_kinematics::Guard& guard, const TrajectoryGenerator& traj) {
    if (next_point_ < traj.duration())
      if (std::optional<PlanPass> pass = check_next_point_(guard, traj)) return pass;
    if (next_brake_ >= traj.duration()) return std::nullopt;
    return check_next_brake_(guard, traj);
  }

  // Whether the loop brakes at `pass`. On a brake from a later point, it keeps the plan only when a brake now passes a
  // floor too. A brake now that the planner refuses brakes, so the loop stops with an error.
  template <typename Trajectory>
  bool brakes_at(const PlanPass& pass, const shared_kinematics::Guard& guard, const Trajectory& traj) {
    if (!pass.on_a_brake) return true;
    const BrakeCheck now = check_brake_(guard, traj, traj.elapsed());
    return !now.planned || !now.side;
  }

 private:
  // What the check of the path of a brake finds: whether the planner gave the brake, and the side of the first pose
  // past a floor.
  struct BrakeCheck {
    bool planned = true;
    std::optional<std::string_view> side;
  };

  // Checks the path of a brake from the next point after the brake last checked, and not before where the plan is now.
  std::optional<PlanPass> check_next_brake_(const shared_kinematics::Guard& guard, const TrajectoryGenerator& traj) {
    next_brake_ = std::min(std::max(next_brake_, traj.elapsed()) + PLAN_CHECK_SPACING_S, traj.duration());
    const BrakeCheck brake = check_brake_(guard, traj, next_brake_);
    if (!brake.planned) {
      distances_at_(guard, traj.position_at(next_brake_), rows_);
      return PlanPass{nearest_floor_(guard, rows_), false};
    }
    if (brake.side) return PlanPass{*brake.side, true};
    return std::nullopt;
  }

  // The check of the poses of a brake from `t`, up to the first past a floor. A check changes by at most the rate
  // bounds of the guard times the joint change. A pose is clear, and the check does not read it, when it is nearer to
  // the last read pose than the least margin of that pose allows.
  template <typename Trajectory>
  BrakeCheck check_brake_(const shared_kinematics::Guard& guard, const Trajectory& traj, double t) {
    const Vector7d rate = guard.self_rate_bounds().cwiseMax(guard.plane_rate_bounds());
    std::optional<Vector7d> read;
    double margin = 0.0;
    BrakeCheck out;
    out.planned = traj.for_each_brake_pose(t, PLAN_CHECK_SPACING_S, [&](const std::array<double, 7>& pose) {
      const Vector7d q = Eigen::Map<const Vector7d>(pose.data());
      if (read && rate.dot((q - *read).cwiseAbs()) < margin) return true;
      guard.check_values(q, scratch_, values_, {}, opening_, hull_below_);
      out.side = floor_passed_(values_);
      if (out.side) return false;
      read = q;
      margin = least_margin_(values_);
      return true;
    });
    return out;
  }

  std::optional<PlanPass> check_next_point_(const shared_kinematics::Guard& guard, const TrajectoryGenerator& traj) {
    next_point_ = std::min(next_point_ + PLAN_CHECK_SPACING_S, traj.duration());
    const std::array<double, 7> point = traj.position_at(next_point_);
    guard.check_values(Eigen::Map<const Vector7d>(point.data()), scratch_, values_, {}, opening_, hull_below_);
    if (std::optional<std::string_view> side = floor_passed_(values_)) return PlanPass{*side, false};
    return std::nullopt;
  }

  // The floor of each check of `start`, in the order of Guard::check_values: its floor, or its value at `start` when
  // that is less, less the path tolerance. Sets the distance below which a check reads the hull of a part.
  void floors_of_(const shared_kinematics::Guard& guard, const shared_kinematics::Distances& start) {
    const double tolerance = guard.params().path_tolerance;
    floors_.clear();
    for (std::size_t k = 0; k < start.pairs.size(); ++k)
      floors_.push_back(std::min(guard.self_pair_limit(static_cast<int>(k)), start.pairs[k].clearance) - tolerance);
    double highest = 0.0;
    for (const shared_kinematics::PlaneDistance& row : start.planes) {
      floors_.push_back(std::min(row.floor, row.distance) - tolerance);
      highest = std::max(highest, floors_.back());
    }
    // Above each floor, so that a capsule alone never fails a check.
    hull_below_ = highest + PLAN_CHECK_HULL_BAND;
  }

  // The side of the first plane check of `values` past its floor, else SELF_COLLISION_KEY for a self pair past its
  // floor. The check reads values with no gradient, because the brakes of a fast plan hold tens of poses.
  std::optional<std::string_view> floor_passed_(const std::vector<double>& values) const {
    const std::size_t pairs = start_.pairs.size();
    for (std::size_t k = 0; k < start_.planes.size(); ++k)
      if (values[pairs + k] < floors_[pairs + k]) return start_.planes[k].side;
    for (std::size_t k = 0; k < pairs; ++k)
      if (values[k] < floors_[k]) return SELF_COLLISION_KEY;
    return std::nullopt;
  }

  // The least distance of a check of `values` above its floor.
  double least_margin_(const std::vector<double>& values) const {
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k < floors_.size(); ++k) least = std::min(least, values[k] - floors_[k]);
    return least;
  }

  static std::string_view nearest_floor_(const shared_kinematics::Guard& guard,
                                         const shared_kinematics::Distances& rows) {
    std::string_view nearest = SELF_COLLISION_KEY;
    double least = std::numeric_limits<double>::infinity();
    for (const shared_kinematics::PlaneDistance& row : rows.planes)
      if (row.distance - row.floor < least) {
        least = row.distance - row.floor;
        nearest = row.side;
      }
    for (std::size_t k = 0; k < rows.pairs.size(); ++k) {
      const double margin = rows.pairs[k].clearance - guard.self_pair_limit(static_cast<int>(k));
      if (margin < least) {
        least = margin;
        nearest = SELF_COLLISION_KEY;
      }
    }
    return nearest;
  }

  void distances_at_(const shared_kinematics::Guard& guard, const std::array<double, 7>& q,
                     shared_kinematics::Distances& out) {
    guard.distances(Eigen::Map<const Vector7d>(q.data()), scratch_, out, {}, opening_);
  }

  std::uint64_t plan_ = 0;
  shared_kinematics::Opening opening_;
  double next_point_ = 0.0;
  double next_brake_ = 0.0;
  shared_kinematics::Distances start_;
  std::vector<double> floors_;
  double hull_below_ = PLAN_CHECK_HULL_BAND;
  // The work storage of the calls.
  shared_kinematics::Guard::Scratch scratch_;
  shared_kinematics::Distances rows_;
  std::vector<double> values_;
};

// The check of a straight joint move against the self pairs of a guard, as the clip checks them: at points close
// enough that a pair falls at most the path tolerance below its floor between two of them, and at least the least
// samples of the guard. The torque loop checks PLAN_CHECK_SAMPLES points at each tick, and moves its reference only on
// the checked part of the move. The speed scale of the box keeps the reference off the sides. With no self pair each
// move is clear.
//
// The check reads the clearances at a point only when the last read pose does not prove that point clear. That is
// safe: a joint change dq changes no clearance by more than self_rate_bounds() . |dq|, the bound that also sets the
// distance between the points. So where that is less than the least clearance above its limit at the read pose, each
// pair is above its limit. A read pose with a pair at or below its limit proves nothing.
class LineCheck {
 public:
  // `self` holds the self pairs. A side or a body in it only adds time to each read. The storage is sized here, so no
  // later call takes heap memory.
  explicit LineCheck(shared_kinematics::Guard self) : self_(std::move(self)) {
    limits_.resize(self_.model().self.pairs.size());
    for (std::size_t k = 0; k < limits_.size(); ++k) limits_[k] = self_.self_pair_limit(static_cast<int>(k));
    floors_ = limits_;
    read_(0.5 * (self_.joint_lower() + self_.joint_upper()));
  }

  // Starts the check of the move from `from` to `to`.
  void start(const Vector7d& from, const Vector7d& to) {
    clear();
    if (limits_.empty()) return;
    from_ = from;
    to_ = to;
    const double change = self_.self_rate_bounds().dot((to - from).cwiseAbs());
    samples_ = std::max(self_.params().least_samples,
                        static_cast<int>(std::ceil(change / (2 * self_.params().path_tolerance))));
    end_ = samples_;
    take_floors_(from);
  }

  // Ends the check, and keeps its storage for the next.
  void clear() {
    samples_ = 0;
    checked_ = 0;
    end_ = 0;
  }

  // Whether points of the move are left to check.
  bool pending() const { return checked_ < end_; }

  // Checks the next points of the move, up to `count`. Returns whether a point brings two links closer than the
  // clearance, or than at the start when that is less; the move then ends at the point before it.
  bool step(int count) {
    for (int i = 0; i < count && pending(); ++i) {
      if (!above_the_floors_(point_(checked_ + 1))) {
        end_ = checked_;
        return true;
      }
      ++checked_;
    }
    return false;
  }

  // Whether a step from `from` to `to` brings no two links closer than the clearance, or than at `from` when that is
  // less. It ends the check of the move.
  bool clear_step(const Vector7d& from, const Vector7d& to) {
    clear();
    take_floors_(from);
    return above_the_floors_(to);
  }

  // The last point of the move that the check let through.
  Vector7d checked_point() const { return point_(checked_); }

  // `next`, a point of the move, kept on its checked part. Any point with no check started.
  Vector7d within_checked(const Vector7d& next) const {
    if (samples_ == 0) return next;
    const Vector7d move = to_ - from_;
    const double squared = move.squaredNorm();
    if (!(squared > 0.0)) return next;
    const double along = (next - from_).dot(move) / squared;
    return along * samples_ > checked_ ? checked_point() : next;
  }

 private:
  Vector7d point_(int i) const { return i >= samples_ ? to_ : Vector7d(from_ + (to_ - from_) * i / samples_); }

  void read_(const Vector7d& q) {
    self_.check_values(q, scratch_, clearances_);
    read_at_ = q;
    least_above_ = std::numeric_limits<double>::infinity();
    for (std::size_t k = 0; k < limits_.size(); ++k)
      least_above_ = std::min(least_above_, clearances_[k] - limits_[k]);
  }

  // Whether the last read pose proves each pair above its limit at `q`.
  bool proved_clear_(const Vector7d& q) const {
    // Far above the rounding of a clearance and far below the path tolerance, m.
    constexpr double ROUNDING = 1e-9;
    return self_.self_rate_bounds().dot((q - read_at_).cwiseAbs()) < least_above_ - ROUNDING;
  }

  // The floor of each pair on a move from `from`: its limit, or its clearance at `from` when that is less.
  void take_floors_(const Vector7d& from) {
    floors_ = limits_;
    if (proved_clear_(from)) return;
    if (read_at_ != from) read_(from);
    for (std::size_t k = 0; k < floors_.size(); ++k) floors_[k] = std::min(limits_[k], clearances_[k]);
  }

  bool above_the_floors_(const Vector7d& q) {
    if (proved_clear_(q)) return true;
    if (read_at_ != q) read_(q);
    for (std::size_t k = 0; k < floors_.size(); ++k)
      if (clearances_[k] < floors_[k]) return false;
    return true;
  }

  shared_kinematics::Guard self_;
  // The limit of each self pair, in the order of Guard::check_values.
  std::vector<double> limits_;
  Vector7d from_ = Vector7d::Zero();
  Vector7d to_ = Vector7d::Zero();
  int samples_ = 0;
  int checked_ = 0;
  int end_ = 0;
  std::vector<double> floors_;
  // The last read pose, its clearances, and the least of them above its limit.
  Vector7d read_at_ = Vector7d::Zero();
  std::vector<double> clearances_;
  double least_above_ = 0.0;
  // The work storage of the reads.
  shared_kinematics::Guard::Scratch scratch_;
};

// Near a side the position loop plays its plan at a velocity scale of 1, 1/2, 1/4 and so on, down to this one.
constexpr double LEAST_VELOCITY_SCALE = 1.0 / 64.0;

// A velocity scale for the playing plan, and the side that set it when it is lower than the scale in force. The side
// views a name of the sides of the box.
struct VelocityStep {
  double scale = 1.0;
  std::optional<std::string_view> slowest;
};

// The side of `box` that set `bound`, or none when no side set it.
inline std::optional<std::string_view> side_of(const shared_kinematics::Guard& box,
                                               const shared_kinematics::ScaleBound& bound) {
  if (!bound.slowest || bound.slowest->kind != shared_kinematics::Slowest::Kind::kSide) return std::nullopt;
  return box.planes()[bound.slowest->index].name;
}

// The velocity scale for the next tick of `traj` near the sides of `box`, in steps of a factor 2 so that the plan
// changes only on a step. It steps down, to LEAST_VELOCITY_SCALE at the least, when a bounded part moves toward a side
// faster than the approach gain times its distance to the floor, and steps up when four times the scale keeps every
// part within that speed, with the gripper at `opening`. It works in `scratch`.
inline VelocityStep velocity_step_near(const shared_kinematics::Guard& box, const TrajectoryGenerator& traj, double dt,
                                       shared_kinematics::Guard::Scratch& scratch,
                                       const shared_kinematics::Opening& opening = {}) {
  const double scale = traj.velocity_scale();
  if (!traj.active()) return {scale, std::nullopt};
  const Vector7d q = Eigen::Map<const Vector7d>(traj.position().data());
  const Vector7d v = Eigen::Map<const Vector7d>(traj.velocity().data());
  // The share of its velocity limit at which the plan moves now.
  double share = 0.0;
  for (int j = 0; j < 7; ++j) share = std::max(share, std::abs(v[j]) / traj.velocity_limit()[j]);
  if (!(share > 0.0)) return {scale, std::nullopt};
  const Vector7d tick_step = v * dt;
  const shared_kinematics::ScaleBound now = box.speed_scale(q, tick_step, dt, scratch, {}, opening);
  if (now.s < 1.0) {
    double step = scale;
    while (step > LEAST_VELOCITY_SCALE && step > share * now.s) step /= 2.0;
    if (!(step < scale)) return {scale, std::nullopt};
    return {step, side_of(box, now)};
  }
  if (scale < 1.0) {
    const double up = std::min(1.0, 2.0 * scale);
    const Vector7d up_step = v * (2.0 * up / share) * dt;
    if (!(box.speed_scale(q, up_step, dt, scratch, {}, opening).s < 1.0)) return {up, std::nullopt};
  }
  return {scale, std::nullopt};
}

// Brakes `traj` before `side`. A brake that the planner refuses leaves the arm on a plan past the side, so it raises
// std::runtime_error, which stops the control loop.
template <typename Trajectory>
void brake_before(Trajectory& traj, std::string_view side) {
  if (!traj.brake_to_rest())
    throw std::runtime_error("the trajectory planner refused the brake before side " + std::string(side));
}

}  // namespace positronic_franka
