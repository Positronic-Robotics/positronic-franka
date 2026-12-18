#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

namespace positronic_franka {

using Vector7d = Eigen::Matrix<double, 7, 1>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;

// Caps how fast a step of the spring torque Kp (q_d - q) may come in, per joint, in Nm/s. The arm's own motion and a
// step of q_d within max_reference_speed change the spring torque in full. The rest ramps in at the cap: a jump of q_d,
// such as a stop that sets q_d = q, and a change of Kp. The first call starts from zero spring torque.
class SpringTorqueRateLimiter {
 public:
  explicit SpringTorqueRateLimiter(const std::array<double, 7>& max_rate) { set_max_rate(max_rate); }

  void set_max_rate(const std::array<double, 7>& max_rate) { max_rate_ = Eigen::Map<const Vector7d>(max_rate.data()); }

  Vector7d limit(const Matrix7d& Kp, const Vector7d& q_d, const Vector7d& q, const Vector7d& max_reference_speed,
                 double dt) {
    const Vector7d spring = Kp * (q_d - q);
    if (started_) {
      const Vector7d reference_step =
          (q_d - last_q_d_).cwiseMax(-max_reference_speed * dt).cwiseMin(max_reference_speed * dt);
      const Vector7d free = last_ + Kp * (reference_step - (q - last_q_));
      for (int i = 0; i < 7; ++i) {
        const double step = max_rate_(i) * dt;
        last_(i) = std::clamp(spring(i), free(i) - step, free(i) + step);
      }
    } else {
      last_ = spring.cwiseMax(-max_rate_ * dt).cwiseMin(max_rate_ * dt);
      started_ = true;
    }
    last_q_d_ = q_d;
    last_q_ = q;
    ramping_ = last_ != spring;
    return last_;
  }

  // True while the last call returned other than the spring torque Kp (q_d - q).
  bool ramping() const { return ramping_; }

 private:
  Vector7d max_rate_;
  Vector7d last_ = Vector7d::Zero();
  Vector7d last_q_d_ = Vector7d::Zero();
  Vector7d last_q_ = Vector7d::Zero();
  bool started_ = false;
  bool ramping_ = false;
};

// A stop is over once the arm is quiet and the ramp of the spring torque has ended; a still arm with spring torque left
// in the ramp would drop that torque at once when the loop ends.
inline bool stop_has_settled(const SpringTorqueRateLimiter& spring_limiter, const Vector7d& dq,
                             double velocity_tolerance) {
  return !spring_limiter.ramping() && dq.cwiseAbs().maxCoeff() < velocity_tolerance;
}

// Moves the spring reference q_d toward `target` in a straight line in joint space, as far as `max_speed`
// (rad/s, per joint) allows in `dt`. All joints arrive together. The result is `target` once it is within one step.
inline Vector7d move_reference_toward(const Vector7d& ref, const Vector7d& target, const Vector7d& max_speed,
                                      double dt) {
  const Vector7d remaining = target - ref;
  double fraction = 1.0;
  for (int i = 0; i < 7; ++i) {
    const double step = max_speed(i) * dt;
    if (std::abs(remaining(i)) > step) fraction = std::min(fraction, step / std::abs(remaining(i)));
  }
  return fraction == 1.0 ? target : Vector7d(ref + fraction * remaining);
}

// Shortens the step of q_d from `ref` to `next` so that a point on the tool moves at most `max_point_speed` (m/s)
// in `dt`. `J_point` is the point's translational zero Jacobian at `ref`. The step keeps its joint-space direction,
// so the joints still arrive together.
inline Vector7d limit_tool_point_speed(const Vector7d& ref, const Vector7d& next,
                                       const Eigen::Matrix<double, 3, 7>& J_point, double max_point_speed, double dt) {
  const Vector7d step = next - ref;
  const double point_step = (J_point * step).norm();
  const double allowed = max_point_speed * dt;
  return point_step > allowed ? Vector7d(ref + (allowed / point_step) * step) : next;
}

// The compliance g^T Kp^+ g of a spring stiffness Kp along a joint direction g. Kp is positive semidefinite: with the
// joint half of the gains off it is singular along the self-motion of the arm. A stiffness under a millionth of the
// stiffest counts as none, so a direction with only such stiffness has compliance 0.
class SpringCompliance {
 public:
  explicit SpringCompliance(const Eigen::Matrix<double, 7, 7>& Kp) : eig_(Kp) {
    floor_ = 1e-6 * eig_.eigenvalues().maxCoeff();
  }
  double along(const Eigen::Matrix<double, 7, 1>& g) const {
    double compliance = 0.0;
    for (int i = 0; i < 7; ++i) {
      const double stiffness = eig_.eigenvalues()(i);
      if (stiffness > floor_) compliance += std::pow(eig_.eigenvectors().col(i).dot(g), 2) / stiffness;
    }
    return compliance;
  }

 private:
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> eig_;
  double floor_;
};

// The software impedance law: tau = Kp (q_d - q) - Kd dq + coriolis. Only the spring term goes
// through the limiter; damping and Coriolis pass through as computed.
inline Vector7d impedance_torque(const Matrix7d& Kp, const Matrix7d& Kd, const Vector7d& q_d, const Vector7d& q,
                                 const Vector7d& dq, const Vector7d& coriolis, SpringTorqueRateLimiter& spring_limiter,
                                 const Vector7d& max_reference_speed, double dt) {
  return spring_limiter.limit(Kp, q_d, q, max_reference_speed, dt) - Kd * dq + coriolis;
}

}  // namespace positronic_franka
