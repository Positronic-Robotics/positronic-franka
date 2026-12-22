#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <shared_kinematics/shared_kinematics.hpp>

#include "impedance_law.hpp"
#include "plan_ahead.hpp"
#include "pose_ik.hpp"
#include "trajectory_generator.hpp"

namespace positronic_franka {

// The limit acts while the reference of a pad is lower than this over its side, m. A desk can stand above its saved
// side, and the tips of a gripper can end short of the pads of the model.
constexpr double PRESS_ZONE = 0.025;
// Lower than this over a side, m, a pad goes down only with a force reading. The IK stops the pads there with no limit.
constexpr double PRESS_NEEDS_READING_BELOW = IK_PLANE_PUSH_BAND;
// The shares of the cap at which a pad goes no deeper, at which a target yields, and with which the yielded target
// presses.
constexpr double PRESS_STOP_SHARE = 0.9;
constexpr double PRESS_YIELD_SHARE = 0.85;
constexpr double PRESS_HOLD_SHARE = 0.8;
// A press that yielded counts as one press until it falls under this share of the cap. Until then each new target
// yields at once.
constexpr double PRESS_RELEASE_SHARE = 0.5;
// A target that is lower than the reference by less than this, m, is level with it.
constexpr double PRESS_LEVEL_TOLERANCE = 1e-5;
// The share of the cap that a pad gives up when it may not follow its plan down to a target that yielded.
constexpr double PRESS_EASE_SHARE = 0.1;
// A plan that ends nearer to a joint target than this, rad, ends at it.
constexpr double PRESS_SAME_TARGET = 1e-6;
// An arm with no joint faster than this, rad/s, rests.
constexpr double PRESS_REST_SPEED = 1e-3;

// The force, N, with which the robot presses along -n, from O_F_ext_hat_K of libfranka, in which a force of the robot
// on its environment is positive. Empty for a wrench that is not finite, and for the all-zero wrench that libfranka
// gives near a singularity.
inline std::optional<double> measured_press(const std::array<double, 6>& wrench, const Eigen::Vector3d& n) {
  const Eigen::Map<const Vector6d> w(wrench.data());
  if (!w.allFinite() || (w.array() == 0.0).all()) return std::nullopt;
  return -n.dot(w.head<3>());
}

// The share of the touch speed at which a pad goes deeper under `press`: 1 up to half of `most`, then down to 0 there.
// It jumps to 0 from a tenth, so a pad does not creep to `most`.
inline double press_pace(double press, double most) {
  const double pace = 2.0 * (1.0 - press / most);
  return pace < 0.1 ? 0.0 : std::min(1.0, pace);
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
};

// Limits the force with which the position loop presses a pad toward a side that the pad may pass. The robot holds the
// reference with the joint stiffness K, so it presses the pad with k (g . (q - q_ref)), k = 1 / (g^T K^-1 g), and g the
// gradient of the pad distance. That spring press has no delay. The measured force checks it. The limit slows a plan
// while it takes the pad deeper, also when its target is higher: a plan that starts in motion can go lower than both of
// its ends. Near the cap it moves a deep target up along the normal of the side: the arm still slides along the side,
// and gives way when the gripper closes against it. A plan to a target that yielded can dip too. When the limit stops
// the arm on it, the pad goes up from there.
class PressLimit {
 public:
  explicit PressLimit(const std::array<double, 7>& stiffness)
      : softness_(Eigen::Map<const Vector7d>(stiffness.data()).cwiseInverse()) {}

  // `rows` holds the distances of `box` at the measured joints `q`. `jacobian` gives the flange Jacobian at joints.
  template <typename Jacobian>
  PressTick tick(const shared_kinematics::Guard& box, const std::vector<shared_kinematics::PlaneDistance>& rows,
                 const Vector7d& q, const std::array<double, 6>& wrench, double cap, const TrajectoryGenerator& traj,
                 shared_kinematics::Guard::Scratch& scratch, const Jacobian& jacobian) {
    values_.reserve(rows.size());
    PressTick out;
    const Vector7d ref = joints_(traj.position());
    const Vector7d end = joints_(traj.position_at(traj.duration()));
    ahead_.read(traj);
    const double touch = box.params().touch_speed;
    box.check_values(end, scratch, values_);
    const auto ends_at = [&](const std::optional<Vector7d>& target) {
      return target && (end - *target).cwiseAbs().maxCoeff() < PRESS_SAME_TARGET;
    };
    const bool rests = joints_(traj.velocity()).cwiseAbs().maxCoeff() < PRESS_REST_SPEED;
    const bool rests_on_the_way_to_a_yield = rests && ends_at(yielded_);
    Yield yield, ease;
    bool released = true;
    for (std::size_t i = 0; i < rows.size(); ++i) {
      const std::optional<Pad> pad = pad_(box, rows[i], q, ref, wrench);
      if (!pad) continue;
      const double by_press = press_pace(pad->most(), PRESS_STOP_SHARE * cap);
      const double pace = ahead_.pace(rows[i].gradient, pad->height, [&](double height) {
        if (!(height < PRESS_ZONE)) return std::numeric_limits<double>::infinity();
        return !pad->force && height < PRESS_NEEDS_READING_BELOW ? 0.0 : by_press * touch;
      });
      out.pace = std::min(out.pace, pace);
      if (!(pad->height < PRESS_ZONE)) continue;
      if (pad->press > out.press) {
        out.press = pad->press;
        out.side = rows[i].side;
      }
      if (pace < 1.0 && (pad->blind() || by_press < 1.0)) out.slowed_by = rows[i].side;
      if (!(pace > 0.0) && rests_on_the_way_to_a_yield) {
        const double raise = PRESS_EASE_SHARE * cap * pad->compliance;
        if (raise > ease.raise) ease = {raise, pad->height + raise, i};
      }
      released = released && !pad->blind() && pad->most() < PRESS_RELEASE_SHARE * cap;
      const double level = yield_level_(*pad, rows[i].distance, values_[i], cap);
      if (level - values_[i] > yield.raise) yield = {level - values_[i], level, i};
    }
    yielding_ = yield.raise > 0.0 || (yielding_ && !released);
    const auto yield_from = [&](const Vector7d& from, const Yield& to) {
      out.yields_at = rows[to.row].side;
      out.yielded = yielded_ = raised_(box, from, to, normal_(box, out.yields_at), scratch, jacobian);
    };
    if (yield.raise > 0.0)
      yield_from(end, yield);
    else if (ease.raise > 0.0)
      yield_from(ref, ease);
    return out;
  }

 private:
  // A pad near its side: its height over the side at the reference, m, the compliance of the joint springs there, m/N,
  // the spring press, the measured press, and whether it needs a force reading and has none.
  struct Pad {
    double height;
    double compliance;
    double press;
    std::optional<double> force;
    double most() const { return std::max(press, force.value_or(0.0)); }
    bool blind() const { return !force && height < PRESS_NEEDS_READING_BELOW; }
  };

  // How far the target goes up, the height that pad `row` then has, m, and the row.
  struct Yield {
    double raise = 0.0;
    double level = 0.0;
    std::size_t row = 0;
  };

  static Vector7d joints_(const std::array<double, 7>& q) { return Eigen::Map<const Vector7d>(q.data()); }

  // The normal of `side` in the base frame. A side that `box` does not have stops the loop with an error.
  static Eigen::Vector3d normal_(const shared_kinematics::Guard& box, std::string_view side) {
    for (const shared_kinematics::Plane& plane : box.planes())
      if (plane.name == side) return box.model().base_pose.linear().transpose() * plane.n;
    throw std::logic_error("the box has no side " + std::string(side));
  }

  // The pad of `row`. Empty for a part that may not pass its side.
  std::optional<Pad> pad_(const shared_kinematics::Guard& box, const shared_kinematics::PlaneDistance& row,
                          const Vector7d& q, const Vector7d& ref, const std::array<double, 6>& wrench) const {
    const Vector7d g = row.gradient;
    if (!(row.floor < 0.0)) return std::nullopt;
    const double lead = g.dot(q - ref);
    const double height = row.distance - lead;
    const double compliance = g.dot(softness_.cwiseProduct(g));
    return Pad{height, compliance, lead / compliance, measured_press(wrench, normal_(box, row.side))};
  }

  // The height that a target of `pad` at height `end` yields to, or `end` when it does not yield. The arm holds the pad
  // at `distance` now.
  double yield_level_(const Pad& pad, double distance, double end, double cap) const {
    if (!pad.blind() && pad.most() < (yielding_ ? PRESS_RELEASE_SHARE : PRESS_YIELD_SHARE) * cap) return end;
    const double least = distance - PRESS_YIELD_SHARE * cap * pad.compliance;
    const double hold = distance - PRESS_HOLD_SHARE * cap * pad.compliance;
    // With no reading, or a measured force near the cap, the reference goes no deeper than now.
    if (pad.blind() || pad.force.value_or(0.0) >= PRESS_YIELD_SHARE * cap)
      return end < std::max(least, pad.height - PRESS_LEVEL_TOLERANCE)
                 ? std::max(hold, pad.height + 2.0 * PRESS_LEVEL_TOLERANCE)
                 : end;
    return end < least ? hold : end;
  }

  // `end`, moved along `n` with the hand not turned, so that the pad of `yield` is at its level.
  template <typename Jacobian>
  Vector7d raised_(const shared_kinematics::Guard& box, const Vector7d& end, const Yield& yield,
                   const Eigen::Vector3d& n, shared_kinematics::Guard::Scratch& scratch, const Jacobian& jacobian) {
    constexpr int kSteps = 6;
    constexpr double kDamping = 1e-5;
    Vector7d q = end;
    double raise = yield.raise;
    for (int i = 0; i < kSteps && std::abs(raise) > 0.1 * PRESS_LEVEL_TOLERANCE; ++i) {
      const SpatialJacobian J = jacobian(q);
      Vector6d up = Vector6d::Zero();
      up.head<3>() = raise * n;
      const Eigen::Matrix<double, 6, 6> JJt = J * J.transpose() + kDamping * Eigen::Matrix<double, 6, 6>::Identity();
      q += J.transpose() * JJt.ldlt().solve(up);
      q = q.cwiseMax(box.model().chain.lower_limits()).cwiseMin(box.model().chain.upper_limits());
      box.check_values(q, scratch, values_);
      raise = yield.level - values_[yield.row];
    }
    return q;
  }

  Vector7d softness_;
  PlanAhead ahead_;
  std::vector<double> values_;
  bool yielding_ = false;
  // The last target that yielded.
  std::optional<Vector7d> yielded_;
};

}  // namespace positronic_franka
