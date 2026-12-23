#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <shared_kinematics/shared_kinematics.hpp>

#include "impedance_law.hpp"
#include "joint_margin.hpp"
#include "plan_ahead.hpp"
#include "pose_ik.hpp"
#include "trajectory_generator.hpp"

namespace positronic_franka {

// When the limit acts. Lower over a side than needs_reading_below, a pad goes down only with a force reading. The IK
// stops the pads there with no limit.
inline const shared_kinematics::PressParams PRESS_PARAMS = [] {
  shared_kinematics::PressParams params;
  params.needs_reading_below = shared_kinematics::ReachParams{}.plane_push_band;
  return params;
}();
// The share of the cap that a pad gives up when it may not follow its plan down to a target that yielded.
constexpr double PRESS_EASE_SHARE = 0.1;
// How far over its measured height a pad goes up, m, when it may not follow its plan down to any other target.
constexpr double PRESS_LIFT = 1e-3;
// A raise that keeps the joint limit margin turns no joint more than this many times the most turn of the free raise.
constexpr double PRESS_MOST_TURN = 3.0;
// A plan that ends nearer to a joint target than this, rad, ends at it.
constexpr double PRESS_SAME_TARGET = 1e-6;
// An arm with no joint faster than this, rad/s, rests.
constexpr double PRESS_REST_SPEED = 1e-3;

// The force, N, with which the robot presses along -n, from O_F_ext_hat_K of libfranka, in which a force of the robot
// on its environment is positive. That wrench and `n` are in the base frame, not in the rig frame of the sides. Empty
// for a wrench that is not finite, and for the all-zero wrench that libfranka gives near a singularity.
inline std::optional<double> measured_press(const std::array<double, 6>& wrench, const Eigen::Vector3d& n) {
  const Eigen::Map<const Vector6d> w(wrench.data());
  if (!w.allFinite() || (w.array() == 0.0).all()) return std::nullopt;
  return -n.dot(w.head<3>());
}

// What the press limit finds in one tick.
struct PressTick {
  // The pace for the plan, and the side whose press lowers it.
  double pace = 1.0;
  std::optional<std::string_view> slowed_by;
  // The side that the joint springs press a pad toward with the most force, and that force, N.
  std::optional<std::string_view> side;
  double press = 0.0;
  // The target to take in place of the target of the plan, and the side where it yields.
  std::optional<Vector7d> yielded;
  std::string_view yields_at;
  // Whether `yielded` lifts a pad on the way to the target of the plan, or goes on to that target after the lift.
  bool on_the_way = false;
};

// Moves a pad up as PressLimit::raised does, and keeps each joint in a range: a joint at the end of the range stays
// there, and the other joints take its part.
class RaiseInRange {
 public:
  // Takes the memory of `raised` for `box`. After the first call for a box, neither takes heap memory.
  void size(const shared_kinematics::Guard& box) {
    frames_.resize(box.model().chain.links().size());
    jacobian_.resize(6, 7);
    heights_.reserve(box.model().self.pairs.size() + box.planes().size() * box.model().bodies.size());
  }

  // None when the pad does not get to the level of `to` in the range.
  std::optional<Vector7d> raised(const shared_kinematics::Guard& box, const MarginRange& range, const Vector7d& from,
                                 const shared_kinematics::PadRise& to, const shared_kinematics::PadPress& pad,
                                 shared_kinematics::Guard::Scratch& scratch,
                                 const shared_kinematics::Opening& opening) {
    const shared_kinematics::Chain& chain = box.model().chain;
    Vector7d q = from;
    double rise = to.rise;
    for (int i = 0; i < STEPS && std::abs(rise) > SAME_LEVEL; ++i) {
      chain.frames(q, frames_);
      chain.point_jacobian(frames_, pad.link, frames_[pad.link].translation(), jacobian_);
      q += step_in_range_(range, q, pad.normal, rise);
      box.check_values(q, scratch, heights_, {}, opening);
      rise = to.level - heights_.at(box.model().self.pairs.size() + pad.row);
    }
    if (std::abs(rise) > SAME_LEVEL) return std::nullopt;
    return q;
  }

 private:
  static constexpr int STEPS = 6;
  // The damping of the move of the link along the normal of the side, and of its other motions. The second lets the
  // hand turn and move aside a little, so that no joint makes a large turn to hold it.
  static constexpr double DAMPING = 1e-4, HAND_DAMPING = 1e-2;
  // Two heights nearer than this, m, are level.
  static constexpr double SAME_LEVEL = 1e-5;

  // The joint step from `q` that moves the link of jacobian_ by `rise`, m, along `normal`.
  Vector7d step_in_range_(const MarginRange& range, const Vector7d& q, const Eigen::Vector3d& normal, double rise) {
    Vector6d up = Vector6d::Zero();
    up.head<3>() = normal;
    for (;;) {
      Eigen::Matrix<double, 6, 6> gram = HAND_DAMPING * Eigen::Matrix<double, 6, 6>::Identity();
      gram += (DAMPING - HAND_DAMPING) * up * up.transpose();
      gram += jacobian_.lazyProduct(jacobian_.transpose());
      const Vector6d pull = rise * gram.ldlt().solve(up);
      const Vector7d step = jacobian_.transpose().lazyProduct(pull);
      bool whole = true;
      for (int j = 0; j < 7; ++j) {
        if (q(j) + step(j) >= range.lowest(j) && q(j) + step(j) <= range.highest(j)) continue;
        jacobian_.col(j).setZero();
        whole = false;
      }
      if (whole) return step;
    }
  }

  shared_kinematics::Frames frames_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_;
  std::vector<double> heights_;
};

// Limits the force with which the position loop presses a pad toward a side that the pad may pass. The robot holds the
// reference with the joint stiffness, so shared_kinematics::PressLimit gives the press, and the place of a target that
// is too deep. This class slows the plan while it takes a pad deeper, also when its target is higher: a plan that
// starts in motion can go lower than both of its ends. The arm still slides along the side, and gives way when the
// gripper closes against it. A plan to a target that yielded can dip too. When the limit stops the arm on it, the pad
// goes up from there. When the limit stops the arm on any other plan, it lifts the pad off the side, and the arm goes
// on to its target. Each move up keeps `joint_limit_margin`, unless the pad cannot go up inside it.
class PlanPressLimit {
 public:
  explicit PlanPressLimit(const std::array<double, 7>& stiffness, double joint_limit_margin = 0.0)
      : limit_(joints_(stiffness), PRESS_PARAMS), margin_(joint_limit_margin) {}

  // `rows` holds the distances of `box` at the measured joints `q` and the gripper `opening`.
  PressTick tick(const shared_kinematics::Guard& box, const std::vector<shared_kinematics::PlaneDistance>& rows,
                 const Vector7d& q, const std::array<double, 6>& wrench, double cap, const TrajectoryGenerator& traj,
                 shared_kinematics::Guard::Scratch& scratch, const shared_kinematics::Opening& opening) {
    PressTick out;
    raise_.size(box);
    const Vector7d ref = joints_(traj.position());
    const Vector7d end = joints_(traj.position_at(traj.duration()));
    ahead_.read(traj);
    const auto ends_at = [&](const std::optional<Vector7d>& target) {
      return target && (end - *target).cwiseAbs().maxCoeff() < PRESS_SAME_TARGET;
    };
    const bool rests = joints_(traj.velocity()).cwiseAbs().maxCoeff() < PRESS_REST_SPEED;
    const bool yielded = ends_at(yielded_);
    std::optional<shared_kinematics::PadRise> up;
    const auto force = [&](const Eigen::Vector3d& n) { return measured_press(wrench, n); };
    const std::vector<shared_kinematics::PadPress>& pads = limit_.read(box, rows, q, ref, force, opening);
    for (std::size_t i = 0; i < pads.size(); ++i) {
      const shared_kinematics::PadPress& pad = pads[i];
      const std::string_view side = rows[pad.row].side;
      const double pace = ahead_.pace(rows[pad.row].gradient, pad.height, [&](double height) {
        return limit_.most_speed(pad, height, cap, box.params().touch_speed);
      });
      out.pace = std::min(out.pace, pace);
      if (!limit_.in_zone(pad)) continue;
      if (pad.press > out.press) {
        out.press = pad.press;
        out.side = side;
      }
      if (pace < 1.0 && (limit_.blind(pad) || limit_.speed_share(pad, cap) < 1.0)) out.slowed_by = side;
      if (!(pace > 0.0) && rests && !traj.brakes()) {
        const double rise = yielded ? PRESS_EASE_SHARE * cap * pad.compliance
                                    : std::max(pad.distance - pad.height, 0.0) + PRESS_LIFT;
        if (!up || rise > up->rise) up = {i, pad.height + rise, rise};
      }
    }
    const std::optional<shared_kinematics::PadRise> yield = limit_.yield(box, end, cap, scratch);
    if (yield || !lifts(traj)) lift_.reset();
    if (yield || up) {
      const shared_kinematics::PadRise& to = yield ? *yield : *up;
      out.yields_at = rows[pads[to.pad].row].side;
      out.yielded = raised_(box, yield ? end : ref, to, pads[to.pad], scratch, opening);
      out.on_the_way = !yield && !yielded;
      if (out.on_the_way)
        lift_ = {lift_ ? lift_->then : end, traj.command_number() + 1};
      else
        yielded_ = out.yielded;
    } else if (lift_ && !traj.active()) {
      out.yielded = lift_->then;
      out.on_the_way = true;
      lift_.reset();
    }
    return out;
  }

  // Whether a lift plays, or ended with the plan to the target after it still to come.
  // Each new target, stop and brake of `traj` ends it.
  bool lifts(const TrajectoryGenerator& traj) const { return lift_ && lift_->command == traj.command_number(); }

 private:
  static Vector7d joints_(const std::array<double, 7>& q) { return Eigen::Map<const Vector7d>(q.data()); }

  // PressLimit::raised, and inside the joint limit margin when the pad gets to its level there with no large turn of a
  // joint. A joint past the margin is still inside its limit, so the pad goes up first of all.
  Vector7d raised_(const shared_kinematics::Guard& box, const Vector7d& from, const shared_kinematics::PadRise& to,
                   const shared_kinematics::PadPress& pad, shared_kinematics::Guard::Scratch& scratch,
                   const shared_kinematics::Opening& opening) {
    const Vector7d free = limit_.raised(box, from, to, scratch);
    if (!passes_margin(box.model().chain, margin_, from, free)) return free;
    const std::optional<Vector7d> inside =
        raise_.raised(box, MarginRange(box.model().chain, margin_, from), from, to, pad, scratch, opening);
    const auto turn = [&](const Vector7d& q) { return (q - from).cwiseAbs().maxCoeff(); };
    return inside && turn(*inside) <= PRESS_MOST_TURN * turn(free) ? *inside : free;
  }

  shared_kinematics::PressLimit limit_;
  double margin_;
  RaiseInRange raise_;
  PlanAhead ahead_;
  // The last target that yielded.
  std::optional<Vector7d> yielded_;
  // The target after a lift, and the command number of the plan that lifts.
  struct Lift {
    Vector7d then;
    std::uint64_t command;
  };
  std::optional<Lift> lift_;
};

}  // namespace positronic_franka
