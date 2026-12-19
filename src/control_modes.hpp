#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>

namespace positronic_franka {

// Control modes. InternalImpedance drives the robot's built-in joint impedance controller through the
// joint position motion generator with Ruckig-shaped references. SoftwareImpedance runs the impedance
// law here instead, over the torque interface, moving the reference to each target at a capped joint speed.
template <size_t N>
bool all_zero(const std::array<double, N>& v) {
  for (double x : v) {
    if (x != 0.0) return false;
  }
  return true;
}

template <size_t N>
bool all_positive(const std::array<double, N>& v) {
  for (double x : v) {
    if (!(x > 0.0) || !std::isfinite(x)) return false;  // NaN fails the comparison, inf fails isfinite
  }
  return true;
}

// A gain space is either disabled (stiffness and damping all zero) or a damped spring (both strictly
// positive); anything in between is a configuration error.
template <size_t N>
void validate_half(const std::array<double, N>& k, const std::array<double, N>& kd, const char* name) {
  if (all_zero(k) && all_zero(kd)) return;
  if (all_positive(k) && all_positive(kd)) return;
  throw std::invalid_argument(std::string(name) +
                              " stiffness and damping must be either all zero (half disabled) or strictly positive");
}

struct InternalImpedance {
  std::array<double, 7> k_theta{3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0};

  InternalImpedance() = default;
  explicit InternalImpedance(const std::array<double, 7>& k_theta_in) : k_theta(k_theta_in) {
    if (!all_positive(k_theta)) throw std::invalid_argument("k_theta must be finite and strictly positive");
  }
};

// Per-joint cap, Nm/s, on a step of the spring torque that the arm and the reference speed cap do not make.
constexpr std::array<double, 7> DEFAULT_MAX_SPRING_TORQUE_RATE = {130.0, 130.0, 130.0, 130.0, 85.0, 60.0, 35.0};
// Per-joint speed, rad/s, at which the spring reference q_d moves to a new target. Recorded policy motion stays
// below 1.3 rad/s on every joint over any 0.2 s. The FR3 limit on joints 1 to 4 is 2.62 rad/s.
constexpr std::array<double, 7> DEFAULT_MAX_REFERENCE_SPEED = {1.5, 1.5, 1.5, 1.5, 1.5, 1.5, 1.5};
// The point the SoftwareImpedance Cartesian terms act at, in flange axes from the flange origin, m: the flange.
constexpr std::array<double, 3> DEFAULT_STIFFNESS_POINT = {0.0, 0.0, 0.0};
// The tool point whose speed max_tool_point_speed caps, in flange axes from the flange origin, m: the flange.
constexpr std::array<double, 3> DEFAULT_TOOL_POINT = {0.0, 0.0, 0.0};

// Gain defaults are copied from fairo polymetis/conf/robot_client/franka_hardware.yaml, the
// configuration HybridJointImpedanceControl runs with in the DROID data-collection stack.
struct SoftwareImpedance {
  std::array<double, 7> kq{40.0, 30.0, 50.0, 25.0, 35.0, 25.0, 10.0};
  std::array<double, 7> kqd{4.0, 6.0, 5.0, 5.0, 3.0, 2.0, 1.0};
  std::array<double, 6> kx{750.0, 750.0, 750.0, 15.0, 15.0, 15.0};
  std::array<double, 6> kxd{37.0, 37.0, 37.0, 2.0, 2.0, 2.0};
  // Per-joint cap, Nm/s, on a step of the spring torque that the arm and the reference speed cap do not make.
  std::array<double, 7> max_spring_torque_rate = DEFAULT_MAX_SPRING_TORQUE_RATE;
  // Per-joint speed at which the spring reference q_d moves to a new target, rad/s.
  std::array<double, 7> max_reference_speed = DEFAULT_MAX_REFERENCE_SPEED;
  // The point the Cartesian terms act at, in flange axes from the flange origin, m. The default gains are tuned at
  // the flange.
  std::array<double, 3> stiffness_point = DEFAULT_STIFFNESS_POINT;
  // The most speed, m/s, at which q_d moves tool_point. Empty caps nothing.
  std::optional<double> max_tool_point_speed;
  // The point that max_tool_point_speed caps, in flange axes from the flange origin, m.
  std::array<double, 3> tool_point = DEFAULT_TOOL_POINT;

  SoftwareImpedance() = default;
  explicit SoftwareImpedance(const std::array<double, 7>& max_spring_torque_rate_in,
                             const std::array<double, 7>& max_reference_speed_in = DEFAULT_MAX_REFERENCE_SPEED,
                             const std::array<double, 3>& stiffness_point_in = DEFAULT_STIFFNESS_POINT,
                             const std::optional<double>& max_tool_point_speed_in = std::nullopt,
                             const std::array<double, 3>& tool_point_in = DEFAULT_TOOL_POINT)
      : max_spring_torque_rate(max_spring_torque_rate_in),
        max_reference_speed(max_reference_speed_in),
        stiffness_point(stiffness_point_in),
        max_tool_point_speed(max_tool_point_speed_in),
        tool_point(tool_point_in) {
    validate_guards_();
  }
  SoftwareImpedance(const std::array<double, 7>& kq_in, const std::array<double, 7>& kqd_in,
                    const std::array<double, 6>& kx_in, const std::array<double, 6>& kxd_in,
                    const std::array<double, 7>& max_spring_torque_rate_in = DEFAULT_MAX_SPRING_TORQUE_RATE,
                    const std::array<double, 7>& max_reference_speed_in = DEFAULT_MAX_REFERENCE_SPEED,
                    const std::array<double, 3>& stiffness_point_in = DEFAULT_STIFFNESS_POINT,
                    const std::optional<double>& max_tool_point_speed_in = std::nullopt,
                    const std::array<double, 3>& tool_point_in = DEFAULT_TOOL_POINT)
      : kq(kq_in),
        kqd(kqd_in),
        kx(kx_in),
        kxd(kxd_in),
        max_spring_torque_rate(max_spring_torque_rate_in),
        max_reference_speed(max_reference_speed_in),
        stiffness_point(stiffness_point_in),
        max_tool_point_speed(max_tool_point_speed_in),
        tool_point(tool_point_in) {
    validate_half(kq, kqd, "joint (kq/kqd)");
    validate_half(kx, kxd, "Cartesian (kx/kxd)");
    if (all_zero(kq) && all_zero(kx)) {
      throw std::invalid_argument("at least one of the joint or Cartesian halves must be active");
    }
    validate_guards_();
  }

 private:
  void validate_guards_() const {
    if (!all_positive(max_spring_torque_rate)) {
      throw std::invalid_argument("max_spring_torque_rate must be finite and strictly positive");
    }
    if (!all_positive(max_reference_speed)) {
      throw std::invalid_argument("max_reference_speed must be finite and strictly positive");
    }
    if (!std::all_of(stiffness_point.begin(), stiffness_point.end(), [](double v) { return std::isfinite(v); })) {
      throw std::invalid_argument("stiffness_point must be finite");
    }
    if (max_tool_point_speed && !(std::isfinite(*max_tool_point_speed) && *max_tool_point_speed > 0.0)) {
      throw std::invalid_argument("max_tool_point_speed must be finite and strictly positive");
    }
    if (!std::all_of(tool_point.begin(), tool_point.end(), [](double v) { return std::isfinite(v); })) {
      throw std::invalid_argument("tool_point must be finite");
    }
  }
};

inline bool operator==(const InternalImpedance& a, const InternalImpedance& b) {
  return a.k_theta == b.k_theta;
}

inline bool operator==(const SoftwareImpedance& a, const SoftwareImpedance& b) {
  return a.kq == b.kq && a.kqd == b.kqd && a.kx == b.kx && a.kxd == b.kxd &&
         a.max_spring_torque_rate == b.max_spring_torque_rate && a.max_reference_speed == b.max_reference_speed &&
         a.stiffness_point == b.stiffness_point && a.max_tool_point_speed == b.max_tool_point_speed &&
         a.tool_point == b.tool_point;
}

using ControlMode = std::variant<InternalImpedance, SoftwareImpedance>;

}  // namespace positronic_franka
