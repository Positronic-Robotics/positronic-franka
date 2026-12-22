#pragma once

#include <algorithm>
#include <array>
#include <optional>
#include <string_view>
#include <vector>

#include <Eigen/Core>

#include <shared_kinematics/shared_kinematics.hpp>

#include "impedance_law.hpp"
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
};

// Limits the force with which the position loop presses a pad toward a side that the pad may pass. The robot holds the
// reference with the joint stiffness, so shared_kinematics::PressLimit gives the press, and the place of a target that
// is too deep. This class slows the plan while it takes a pad deeper, also when its target is higher: a plan that
// starts in motion can go lower than both of its ends. The arm still slides along the side, and gives way when the
// gripper closes against it. A plan to a target that yielded can dip too. When the limit stops the arm on it, the pad
// goes up from there.
class PlanPressLimit {
 public:
  explicit PlanPressLimit(const std::array<double, 7>& stiffness) : limit_(joints_(stiffness), PRESS_PARAMS) {}

  // `rows` holds the distances of `box` at the measured joints `q` and the gripper `opening`.
  PressTick tick(const shared_kinematics::Guard& box, const std::vector<shared_kinematics::PlaneDistance>& rows,
                 const Vector7d& q, const std::array<double, 6>& wrench, double cap, const TrajectoryGenerator& traj,
                 shared_kinematics::Guard::Scratch& scratch, const shared_kinematics::Opening& opening) {
    PressTick out;
    const Vector7d ref = joints_(traj.position());
    const Vector7d end = joints_(traj.position_at(traj.duration()));
    ahead_.read(traj);
    const auto ends_at = [&](const std::optional<Vector7d>& target) {
      return target && (end - *target).cwiseAbs().maxCoeff() < PRESS_SAME_TARGET;
    };
    const bool rests = joints_(traj.velocity()).cwiseAbs().maxCoeff() < PRESS_REST_SPEED;
    const bool rests_on_the_way_to_a_yield = rests && ends_at(yielded_);
    std::optional<shared_kinematics::PadRise> ease;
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
      if (!(pace > 0.0) && rests_on_the_way_to_a_yield) {
        const double rise = PRESS_EASE_SHARE * cap * pad.compliance;
        if (!ease || rise > ease->rise) ease = {i, pad.height + rise, rise};
      }
    }
    const std::optional<shared_kinematics::PadRise> yield = limit_.yield(box, end, cap, scratch);
    if (const auto& up = yield ? yield : ease) {
      out.yields_at = rows[pads[up->pad].row].side;
      out.yielded = yielded_ = limit_.raised(box, yield ? end : ref, *up, scratch);
    }
    return out;
  }

 private:
  static Vector7d joints_(const std::array<double, 7>& q) { return Eigen::Map<const Vector7d>(q.data()); }

  shared_kinematics::PressLimit limit_;
  PlanAhead ahead_;
  // The last target that yielded.
  std::optional<Vector7d> yielded_;
};

}  // namespace positronic_franka
