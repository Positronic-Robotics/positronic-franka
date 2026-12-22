#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

#include <franka/fake.h>

#include "impedance_law.hpp"

// A rigid surface that the pads of a SoftArm push on: the plane of `normal` at `offset` along it, m, with `stiffness`,
// N/m, and dry friction.
struct Surface {
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  double offset = 0.0;
  double stiffness = 2e4;
  double friction = 0.0;
};

// An FR3 that the joint torques of a control loop move, with its pads against surfaces. The inertia is a constant per
// joint, and gravity and Coriolis torques are 0, as the robot compensates them.
class SoftArm {
 public:
  // `pads`: the pad points in the flange frame.
  explicit SoftArm(std::vector<Eigen::Vector3d> pads) : pads_(std::move(pads)) {}

  void put(const Surface& surface) { surfaces_.push_back(surface); }

  // Moves the joints for one tick of 1 ms.
  void move(franka::RobotState& state, const std::array<double, 7>& torque) {
    using positronic_franka::Vector7d;
    Eigen::Map<Vector7d> q(state.q.data()), dq(state.dq.data());
    for (int i = 0; i < SUBSTEPS; ++i) {
      const auto flange = franka::fake::fr3_flange(state.q);
      const Eigen::Isometry3d T(Eigen::Map<const Eigen::Matrix4d>(flange.pose.data()));
      const Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(flange.zero_jacobian.data());
      Vector7d push = Eigen::Map<const Vector7d>(torque.data());
      forces_.assign(surfaces_.size(), 0.0);
      for (const Eigen::Vector3d& pad : pads_) {
        const Eigen::Vector3d arm = T.linear() * pad, at = T * pad;
        const Eigen::Vector3d speed = J.topRows<3>() * dq + (J.bottomRows<3>() * dq).cross(arm);
        for (std::size_t k = 0; k < surfaces_.size(); ++k) {
          const Eigen::Vector3d force = force_(surfaces_[k], at, speed);
          forces_[k] += force.dot(surfaces_[k].normal);
          push += J.topRows<3>().transpose() * force + J.bottomRows<3>().transpose() * arm.cross(force);
        }
      }
      dq += push.cwiseQuotient(INERTIA) * DT;
      q += dq * DT;
    }
    for (std::size_t k = 0; k < forces_.size(); ++k) most_ = std::max(most_, forces_[k]);
  }

  // The force of the pads on surface `k` at the last tick, N.
  double force(std::size_t k) const { return forces_.empty() ? 0.0 : forces_.at(k); }
  // The most force on any surface at a tick since the last call, N.
  double take_most() { return std::exchange(most_, 0.0); }

 private:
  static constexpr int SUBSTEPS = 20;
  static constexpr double DT = 1e-3 / SUBSTEPS;
  // About the inertia of the FR3 joints with the hand down, kg m^2.
  inline static const positronic_franka::Vector7d INERTIA =
      (positronic_franka::Vector7d() << 1.6, 1.6, 1.6, 1.6, 0.4, 0.4, 0.2).finished();
  // The mass that sets the damping of a surface, kg, and the speed where friction reaches its full force, m/s.
  static constexpr double CONTACT_MASS = 4.0;
  static constexpr double FRICTION_SPEED = 1e-3;

  static Eigen::Vector3d force_(const Surface& surface, const Eigen::Vector3d& at, const Eigen::Vector3d& speed) {
    const double depth = surface.offset - surface.normal.dot(at);
    if (depth <= 0.0) return Eigen::Vector3d::Zero();
    const double damping = 0.2 * std::sqrt(surface.stiffness * CONTACT_MASS);
    const double press = std::max(0.0, surface.stiffness * depth - damping * surface.normal.dot(speed));
    const Eigen::Vector3d along = speed - surface.normal.dot(speed) * surface.normal;
    return press * surface.normal - surface.friction * press * along / std::max(along.norm(), FRICTION_SPEED);
  }

  std::vector<Eigen::Vector3d> pads_;
  std::vector<Surface> surfaces_;
  std::vector<double> forces_;
  double most_ = 0.0;
};
