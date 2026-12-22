#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "trajectory_generator.hpp"

namespace positronic_franka {

// The next part of the playing plan. TrajectoryGenerator::step slows every joint by one share, so a joint that moves
// fast holds the pace up. A point that must go down slowly later on the plan can need a lower pace now.
class PlanAhead {
 public:
  // Reads the plan of `traj` from where the arm is now.
  void read(const TrajectoryGenerator& traj) {
    double fastest = 1e-6;
    for (std::size_t k = 0; k < kTimes.size(); ++k) {
      const double t = std::min(traj.elapsed() + kTimes[k], traj.duration());
      positions_[k] = Eigen::Map<const Vector7d>(traj.position_at(t).data());
      velocities_[k] = Eigen::Map<const Vector7d>(traj.velocity_at(t).data());
      fastest = std::max(fastest, velocities_[k].cwiseAbs().maxCoeff());
    }
    fall_rate_ = traj.acceleration_limit() / fastest;
  }

  // The highest pace now with which a point goes down at most at `most_at(height)`, m/s, now and later on the plan. The
  // point is at `height` now, m, and `g` is the gradient of its height in the joints. A pace that falls at the rate r
  // takes p^2 / 2r of plan time from p to rest.
  template <typename MostAt>
  double pace(const Vector7d& g, double height, const MostAt& most_at) const {
    const auto height_at = [&](std::size_t k) { return height + g.dot(positions_[k] - positions_[0]); };
    double square = 1.0;
    for (std::size_t k = 0; k + 1 < kTimes.size(); ++k) {
      const double down = -std::min(g.dot(velocities_[k]), g.dot(velocities_[k + 1]));
      if (!(down > kLevel)) continue;
      const double share = std::min(1.0, most_at(std::min(height_at(k), height_at(k + 1))) / down);
      square = std::min(square, share * share + 2.0 * fall_rate_ * kTimes[k]);
    }
    return std::sqrt(square);
  }

 private:
  // The plan time of each point from now, s. A joint at its full speed comes to rest in less than the last.
  static constexpr std::array<double, 15> kTimes = {0.0,   0.001, 0.002, 0.004, 0.007, 0.012, 0.02, 0.03,
                                                    0.045, 0.065, 0.09,  0.12,  0.16,  0.21,  0.27};
  // A point that goes down slower than this, m/s, is level.
  static constexpr double kLevel = 1e-4;

  std::array<Vector7d, kTimes.size()> positions_;
  std::array<Vector7d, kTimes.size()> velocities_;
  double fall_rate_ = 0.0;
};

}  // namespace positronic_franka
