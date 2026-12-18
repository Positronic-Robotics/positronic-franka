#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <shared_kinematics/speed_limits.hpp>

namespace positronic_franka {

namespace sk = shared_kinematics;

// The most share of the maker's joint speed curve at which the torque loop may move its reference, and the default.
constexpr double MAX_REFERENCE_SHARE = 0.8;
// The most time that one step of the torque loop reference counts, s: a late tick of up to 10 ms still catches up.
constexpr double REFERENCE_MAX_DT = 0.01;
// The envelope check has from ENVELOPE_LEAST_POINTS to ENVELOPE_MOST_POINTS grid points over each joint range.
constexpr int ENVELOPE_LEAST_POINTS = 20001;
constexpr int ENVELOPE_MOST_POINTS = 1000001;

// The reference envelope of the torque loop does not fit the joint speed curve of the robot, so SoftwareImpedance
// does not start.
class ReferenceEnvelopeError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Refuses a share outside (0, MAX_REFERENCE_SHARE].
inline double checked_reference_share(double share) {
  if (!(share > 0 && share <= MAX_REFERENCE_SHARE)) {
    std::ostringstream out;
    out << "reference_share " << share << " is not above 0 and at most " << MAX_REFERENCE_SHARE;
    throw std::invalid_argument(out.str());
  }
  return share;
}

// How far a joint range lies inside the curve range, rad, at its nearest side; 0 or less where it is not inside.
struct Inset {
  double rad = std::numeric_limits<double>::infinity();
  Eigen::Index joint = 0;
};

// The least inset of [lower, upper] in the curve range of `limits`, over every joint.
inline Inset least_inset(const sk::JointSpeedLimits& limits, const Eigen::VectorXd& lower,
                         const Eigen::VectorXd& upper) {
  Inset least;
  for (Eigen::Index j = 0; j < lower.size(); ++j) {
    const double rad = std::min(lower(j) - limits.lower(j), limits.upper(j) - upper(j));
    if (rad < least.rad) least = {rad, j};
  }
  return least;
}

// The grid points of the envelope check over [lower, upper]: a spacing of at most half the least inset of that range
// inside the curve range, as the check between two grid points needs a spacing under the inset.
inline int envelope_points(const sk::JointSpeedLimits& limits, const Eigen::VectorXd& lower,
                           const Eigen::VectorXd& upper) {
  const Inset inset = least_inset(limits, lower, upper);
  const Eigen::Index j = inset.joint;
  std::ostringstream out;
  out << "the joint range of FR3 joint " << j + 1 << " [" << lower(j) << ", " << upper(j)
      << "] in the joint speed curve range [" << limits.lower(j) << ", " << limits.upper(j) << "] ";
  if (!(inset.rad > 0)) throw ReferenceEnvelopeError(out.str() + "is not inside it");
  const double points = std::ceil(2.0 * (upper - lower).maxCoeff() / inset.rad) + 1.0;
  if (points > ENVELOPE_MOST_POINTS) throw ReferenceEnvelopeError(out.str() + "is too near its side for a check");
  return std::max(ENVELOPE_LEAST_POINTS, static_cast<int>(points));
}

// The worst joint and side of a failed check, as a message.
inline std::string envelope_failure(const sk::EnvelopeCheck& check, double share) {
  Eigen::Index down = 0, up = 0;
  const double worst_down = check.worst_down.maxCoeff(&down), worst_up = check.worst_up.maxCoeff(&up);
  const bool toward_upper = worst_up >= worst_down;
  std::ostringstream out;
  out << "the torque loop reference of FR3 joint " << (toward_upper ? up : down) + 1 << " toward its "
      << (toward_upper ? "upper" : "lower") << " limit moves at " << (toward_upper ? worst_up : worst_down)
      << " of the joint speed curve, above the share " << share;
  return out.str();
}

// The speed cap and the range brake of the torque loop reference at any max_reference_speed: `share` of `limits` on
// the joint range [lower, upper]. Raises ReferenceEnvelopeError where the dt 0 speed of the reference passes `share`
// of `curve`, which gives the maker's limits at q as sk::speed_limits_at does.
template <class Curve>
sk::RateLimits checked_reference_envelope(const sk::JointSpeedLimits& limits, const Eigen::VectorXd& lower,
                                          const Eigen::VectorXd& upper, const Curve& curve, double share) {
  const Eigen::Index n = lower.size();
  limits.check(n);
  const int points = envelope_points(limits, lower, upper);
  const sk::RateLimits base{
      {limits.max_speed, Eigen::VectorXd::Constant(n, std::numeric_limits<double>::infinity()), REFERENCE_MAX_DT},
      lower,
      upper};
  sk::RateLimits envelope = sk::within_share(base, limits, share);
  sk::EnvelopeCheck check;
  try {
    check = sk::envelope_within_curve(envelope, curve, share, points);
  } catch (const std::invalid_argument& e) {
    throw ReferenceEnvelopeError(std::string("the reference envelope check refused: ") + e.what());
  }
  if (!check.within) throw ReferenceEnvelopeError(envelope_failure(check, share));
  return envelope;
}

}  // namespace positronic_franka
