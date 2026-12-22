#pragma once

#include <franka/robot_state.h>

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "impedance_law.hpp"
#include "pose_ik.hpp"
#include "workspace_bounds.hpp"

namespace positronic_franka {

// How the joint move now in flight is going. Every `set_target_joints` starts one; a newer target
// replaces an older one, and only the move in flight has a status — the replaced one is never
// reported. Polled, never blocking: a caller that blocks inside the library stops running the loop
// that clears robot errors, so a reflex mid-move goes uncleared and the move never ends.
enum class GoalStatus {
  // No move has been commanded yet on this Robot.
  NONE,
  // Commanded, not finished.
  IN_FLIGHT,
  // The arm settled at the commanded target.
  REACHED,
  // The move stopped short — a reflex, a rejected plan, a lost connection, an expired deadline.
  // `Goal::reason` says which. The arm may still be braking when this appears; read `state()` if
  // that matters.
  ABORTED,
  // The arm settled at the committed target, which the guard shortened from the commanded target, or which the IK held
  // at a side short of the commanded pose.
  BOUNDED,
};

struct Goal {
  GoalStatus status = GoalStatus::NONE;
  // Why the move stopped short — libfranka's own text where it had any. Empty unless ABORTED.
  std::string reason;
};

struct State {
  Vector7d q;
  Vector7d dq;
  // Last commanded joint positions (the reference the internal controller tracks).
  Vector7d q_d;
  // Measured link-side joint torques.
  Vector7d tau_J;
  // Last commanded joint torques (after rate limiting/filtering), without gravity.
  Vector7d tau_J_d;
  // Flange pose in base (robot) frame, O_T_F: [tx, ty, tz, qw, qx, qy, qz]
  Vector7d flange_pose;
  // Robot controller time since start, seconds.
  double time = 0.0;
  int error = 0;
  std::string error_message;
  // A reflex can leave the arm in Reflex with no error flag. The arm then refuses every move until a recovery.
  franka::RobotMode robot_mode = franka::RobotMode::kOther;
  // External wrench (force, torque) on end-effector frame expressed in K frame.
  Vector6d end_effector_wrench = Vector6d::Zero();
  // The hash of the workspace bounds in force; empty when no bounds are set.
  std::optional<std::string> bounds_hash;
  // What the guard did since the last set_workspace_bounds, or since the start of the Robot.
  GuardReport guard;
  // The target of the last joint move after the guard, or where a brake before a side stops it. Empty before the
  // first move.
  std::optional<Vector7d> committed_target;
  // Per joint, since the start of the Robot: the torque loop ticks that the joint range brake slowed the reference.
  std::array<std::uint64_t, 7> reference_braked_ticks{};
  // Per joint, since the start of the Robot: the targets that the torque loop clamped to the goal range.
  std::array<std::uint64_t, 7> reference_band_clamps{};
};

}  // namespace positronic_franka
