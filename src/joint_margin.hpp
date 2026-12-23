#pragma once

#include <shared_kinematics/shared_kinematics.hpp>

#include "impedance_law.hpp"

namespace positronic_franka {

// The joints of a move from `from` that keep `margin` rad inside the limits of `chain`. A joint that starts past the
// margin goes no farther past it, and can come back.
struct MarginRange {
  MarginRange(const shared_kinematics::Chain& chain, double margin, const Vector7d& from) {
    const Vector7d lower = chain.lower_limits().array() + margin, upper = chain.upper_limits().array() - margin;
    shared_kinematics::range_from(from, lower, upper, lowest, highest);
  }

  bool holds(const Vector7d& q) const {
    return (q.array() >= lowest.array()).all() && (q.array() <= highest.array()).all();
  }

  Vector7d lowest, highest;
};

// Whether a move from `from` to `to` takes a joint out of its MarginRange. With a margin of 0 no move does.
inline bool passes_margin(const shared_kinematics::Chain& chain, double margin, const Vector7d& from,
                          const Vector7d& to) {
  return margin > 0.0 && !MarginRange(chain, margin, from).holds(to);
}

}  // namespace positronic_franka
