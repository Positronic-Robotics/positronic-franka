#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <shared_kinematics/shared_kinematics.hpp>

#include "impedance_law.hpp"
#include "pose_ik.hpp"
#include "trajectory_generator.hpp"

namespace positronic_franka {

// The limit acts while the reference of a pad is lower than this over its side, m. A desk can stand above its saved
// side, and the tips of a gripper can end short of the pads of the model.
constexpr double PRESS_ZONE = 0.025;
// Lower than this over a side, m, a pad goes down only with a force reading. The IK stops the pads there with no limit.
constexpr double PRESS_NEEDS_READING_BELOW = IK_PLANE_PUSH_BAND;
// The share of the cap at which a target yields, and the share that the yielded target presses with.
constexpr double PRESS_YIELD_SHARE = 0.9;
constexpr double PRESS_HOLD_SHARE = 0.8;
// A press that yielded counts as one press until it falls under this share of the cap. Until then each new target
// yields at once.
constexpr double PRESS_RELEASE_SHARE = 0.5;
// A target that is lower than the reference by less than this, m, is level with it.
constexpr double PRESS_LEVEL_TOLERANCE = 1e-5;

// The force, N, with which the robot presses along -n, from O_F_ext_hat_K of libfranka, in which a force of the robot
// on its environment is positive. Empty for a wrench that is not finite, and for the all-zero wrench that libfranka
// gives near a singularity.
inline std::optional<double> measured_press(const std::array<double, 6>& wrench, const Eigen::Vector3d& n) {
  const Eigen::Map<const Vector6d> w(wrench.data());
  if (!w.allFinite() || (w.array() == 0.0).all()) return std::nullopt;
  return -n.dot(w.head<3>());
}

// The pace of a plan that goes deeper under `press`: 1 up to half of `cap`, then down to 0 at the cap.
inline double press_pace(double press, double cap) {
  return press < cap ? std::min(1.0, 2.0 * (1.0 - press / cap)) : 0.0;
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
// that goes deeper, at the touch speed at most. Near the cap it moves the target up along the normal of the side: the
// arm still slides along the side, and gives way when the gripper closes against it.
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
    const Vector7d ahead = joints_(traj.position_at(traj.elapsed() + TrajectoryGenerator::NOMINAL_DT));
    const double touch = box.params().touch_speed;
    box.check_values(end, scratch, values_);
    Yield yield;
    bool released = true;
    for (std::size_t i = 0; i < rows.size(); ++i) {
      const std::optional<Pad> pad = pad_(box, rows[i], q, ref, wrench);
      if (!pad) continue;
      if (pad->press > out.press) {
        out.press = pad->press;
        out.side = rows[i].side;
      }
      if (values_[i] < pad->height - PRESS_LEVEL_TOLERANCE) {
        const double by_press = pad->blind ? 0.0 : press_pace(pad->most(), cap);
        const double approach = -rows[i].gradient.dot(ahead - ref) / TrajectoryGenerator::NOMINAL_DT;
        if (by_press < 1.0) out.slowed_by = rows[i].side;
        out.pace = std::min({out.pace, by_press, approach > touch ? touch / approach : 1.0});
      }
      released = released && pad->most() < PRESS_RELEASE_SHARE * cap;
      const double level = yield_level_(*pad, rows[i].distance, values_[i], cap);
      if (level - values_[i] > yield.raise) yield = {level - values_[i], level, i};
    }
    yielding_ = yield.raise > 0.0 || (yielding_ && !released);
    if (yield.raise > 0.0) {
      out.yields_at = rows[yield.row].side;
      out.yielded = raised_(box, end, yield, normal_(box, out.yields_at), scratch, jacobian);
    }
    return out;
  }

 private:
  // A pad near its side: its height over the side at the reference, m, the compliance of the joint springs there, m/N,
  // the spring press, the measured press, and whether it needs a reading and has none.
  struct Pad {
    double height;
    double compliance;
    double press;
    double force;
    bool blind;
    double most() const { return std::max(press, force); }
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

  // The pad of `row`. Empty when the limit does not act on it.
  std::optional<Pad> pad_(const shared_kinematics::Guard& box, const shared_kinematics::PlaneDistance& row,
                          const Vector7d& q, const Vector7d& ref, const std::array<double, 6>& wrench) const {
    const Vector7d g = row.gradient;
    const double lead = g.dot(q - ref);
    const double height = row.distance - lead;
    if (!(row.floor < 0.0 && height < PRESS_ZONE)) return std::nullopt;
    const double compliance = g.dot(softness_.cwiseProduct(g));
    const std::optional<double> force = measured_press(wrench, normal_(box, row.side));
    const bool blind = !force && height < PRESS_NEEDS_READING_BELOW;
    return Pad{height, compliance, lead / compliance, force.value_or(0.0), blind};
  }

  // The height that a target of `pad` at height `end` yields to, or `end` when it does not yield. The arm holds the pad
  // at `distance` now.
  double yield_level_(const Pad& pad, double distance, double end, double cap) const {
    if (!pad.blind && pad.most() < (yielding_ ? PRESS_RELEASE_SHARE : PRESS_YIELD_SHARE) * cap) return end;
    const double least = distance - PRESS_YIELD_SHARE * cap * pad.compliance;
    const double hold = distance - PRESS_HOLD_SHARE * cap * pad.compliance;
    // With no reading, or a measured force near the cap, the reference goes no deeper than now.
    if (pad.blind || pad.force >= PRESS_YIELD_SHARE * cap)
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
  std::vector<double> values_;
  bool yielding_ = false;
};

}  // namespace positronic_franka
