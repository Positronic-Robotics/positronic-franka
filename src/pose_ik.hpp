#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include "fr3_arm.hpp"
#include "impedance_law.hpp"
#include "self_collision.hpp"
#include "workspace_bounds.hpp"

namespace positronic_franka {

using Vector6d = Eigen::Matrix<double, 6, 1>;
using SpatialJacobian = Eigen::Matrix<double, 6, 7>;

// The live IK keeps joint 4 at or below -0.7 rad. From a straighter elbow, the IK pushes joint 4 into its
// limit and cannot fold the arm back to a lower target. The bound costs 0.5 cm of reach.
constexpr std::array<double, 7> IK_JOINT_UPPER_LIMITS = {
    2.7437, 1.7837, 2.9007, -0.7, 2.8065, 4.5169, 3.0159};

// q with each joint moved into the joint box of the live IK: FR3_JOINT_LOWER_LIMITS to IK_JOINT_UPPER_LIMITS.
inline Vector7d clamp_to_ik_limits(Vector7d q) {
  for (int i = 0; i < 7; ++i) {
    const auto j = static_cast<size_t>(i);
    q(i) = std::clamp(q(i), FR3_JOINT_LOWER_LIMITS[j], IK_JOINT_UPPER_LIMITS[j]);
  }
  return q;
}

// Each joint moves at most this far from the measured joints per command, rad, so the answer stays on the
// current IK branch.
constexpr double IK_MAX_JOINT_STEP = 0.5;
// Joints that the move pulls towards along the null space of the tool Jacobian.
constexpr std::array<double, 7> IK_POSTURE_JOINTS = {0.0, -0.31, 0.0, -1.65, 0.0, 1.522, 0.0};
// Part of the null-space offset from IK_POSTURE_JOINTS that one command removes.
constexpr double IK_POSTURE_PULL_PER_COMMAND = 0.02;
// The damped IK stops when the norm of the pose error is below this value, or after DAMPED_IK_MAX_ITERATIONS steps.
constexpr double DAMPED_IK_TOLERANCE = 1e-4;
constexpr int DAMPED_IK_MAX_ITERATIONS = 150;
// The lambda of the damped pseudo-inverse J^T (J J^T + lambda I)^-1.
constexpr double DAMPED_IK_DAMPING = 0.03;
// The gain of the pull of the joints towards zero in the null space.
constexpr double DAMPED_IK_NULLSPACE_GAIN = 0.002;
// The line search tries this part of the step first, and multiplies it by DAMPED_IK_LINE_SEARCH_BETA per trial.
// It stops after DAMPED_IK_LINE_SEARCH_MAX_STEPS trials, or when the part is below DAMPED_IK_MIN_STEP.
constexpr double DAMPED_IK_LINE_SEARCH_ALPHA = 1.0;
constexpr double DAMPED_IK_LINE_SEARCH_BETA = 0.5;
constexpr int DAMPED_IK_LINE_SEARCH_MAX_STEPS = 20;
constexpr double DAMPED_IK_MIN_STEP = 1e-8;

// The tool pose (4x4, base frame) and its zero Jacobian (6x7, linear rows first) at one q.
struct ToolKinematics {
  Eigen::Matrix4d pose;
  SpatialJacobian jacobian;
};

// The zero Jacobian of a point fixed to the tool, from the tool kinematics. `tool_to_point` is the point in
// tool axes, from the tool origin, in metres. The angular rows are the tool's own.
inline SpatialJacobian point_jacobian(const ToolKinematics& tool, const Eigen::Vector3d& tool_to_point) {
  const Eigen::Vector3d r = tool.pose.block<3, 3>(0, 0) * tool_to_point;
  SpatialJacobian J = tool.jacobian;
  for (int i = 0; i < 7; ++i) J.block<3, 1>(0, i) += J.block<3, 1>(3, i).cross(r);
  return J;
}

// The flange pose in the base frame, O_T_F, from the end-effector pose O_T_EE and the tool offset F_T_EE.
inline Eigen::Matrix4d flange_pose(const Eigen::Matrix4d& O_T_EE, const Eigen::Matrix4d& F_T_EE) {
  return (Eigen::Isometry3d(O_T_EE) * Eigen::Isometry3d(F_T_EE).inverse()).matrix();
}

// Position error, then rotation error as an angle-axis vector in the base frame. J dq moves it.
inline Vector6d pose_error(const Eigen::Matrix4d& T_cur, const Eigen::Vector3d& t_tgt,
                           const Eigen::Matrix3d& R_tgt) {
  const Eigen::Matrix3d R_cur = T_cur.block<3, 3>(0, 0);
  const Eigen::AngleAxisd aa(R_cur.transpose() * R_tgt);
  Vector6d e;
  e << T_cur.block<3, 1>(0, 3) - t_tgt, -R_cur * (aa.angle() * aa.axis());
  return e;
}

// J^T (J J^T + lambda I)^-1.
inline Eigen::Matrix<double, 7, 6> damped_pinv(const SpatialJacobian& J, double lambda) {
  return J.transpose() * (J * J.transpose() + lambda * Eigen::Matrix<double, 6, 6>::Identity()).inverse();
}

// The projector onto the null space of J: a step through it leaves the tool pose unchanged to first order.
inline Matrix7d nullspace_projector(const SpatialJacobian& J) {
  const Eigen::JacobiSVD<SpatialJacobian> svd(J, Eigen::ComputeFullV);
  const auto row_space = svd.matrixV().leftCols(svd.rank());
  return Matrix7d::Identity() - row_space * row_space.transpose();
}

// Joints that put the tool at `target_pose_wxyz` (tx, ty, tz, qw, qx, qy, qz), from q0, by damped least-squares
// steps with a pull of q towards zero in the null space and a backtracking line search. No joint bounds.
template <typename Kinematics>
Vector7d solve_damped_pose_ik(const Kinematics& kinematics, const Eigen::Ref<const Vector7d>& target_pose_wxyz,
                              const Eigen::Ref<const Vector7d>& q0, double tol = DAMPED_IK_TOLERANCE,
                              int max_iters = DAMPED_IK_MAX_ITERATIONS, double min_step = DAMPED_IK_MIN_STEP,
                              double pinv_reg = DAMPED_IK_DAMPING, double nullspace_gain = DAMPED_IK_NULLSPACE_GAIN,
                              double line_search_alpha = DAMPED_IK_LINE_SEARCH_ALPHA,
                              double line_search_beta = DAMPED_IK_LINE_SEARCH_BETA,
                              int line_search_max_steps = DAMPED_IK_LINE_SEARCH_MAX_STEPS) {
  const Eigen::Vector3d t_tgt = target_pose_wxyz.head<3>();
  const Eigen::Matrix3d R_tgt =
      Eigen::Quaterniond(target_pose_wxyz(3), target_pose_wxyz(4), target_pose_wxyz(5), target_pose_wxyz(6))
          .normalized()
          .toRotationMatrix();

  Vector7d q = q0;
  for (int it = 0; it < max_iters; ++it) {
    const ToolKinematics k = kinematics(q);
    const Vector6d e = pose_error(k.pose, t_tgt, R_tgt);
    const double err_norm = e.norm();
    if (err_norm < tol) break;

    const Eigen::Matrix<double, 7, 6> J_pinv = damped_pinv(k.jacobian, pinv_reg);
    // Not I - J_pinv J: with damping, that matrix moves the tool, and the pull then holds the error above tol.
    const Matrix7d N = nullspace_projector(k.jacobian);
    const Vector7d dq = -J_pinv * e + N * (-nullspace_gain * std::exp(err_norm) * q);

    double step = line_search_alpha;
    double best_err = err_norm;
    for (int ls = 0; ls < line_search_max_steps; ++ls) {
      const Vector7d q_trial = q + step * dq;
      const double err_trial = pose_error(kinematics(q_trial).pose, t_tgt, R_tgt).norm();
      if (err_trial < best_err) {
        best_err = err_trial;
        q = q_trial;
      }
      step *= line_search_beta;
      if (step < min_step) break;
    }
    if (best_err >= err_norm - 1e-9) break;  // no step lowers the error
  }
  return q;
}

// The point of the move from `from` to `to` farthest along it whose path keeps each checked pair at its floor:
// IK_SELF_COLLISION_CLEARANCE, or its own clearance at `from` when that is less.
// Between two checked points a pair's clearance falls at most IK_SELF_COLLISION_PATH_TOLERANCE below its floor.
// The walk is the clip of the shared core on the FR3 self pairs (fr3_self_guard).
inline Vector7d stop_before_self_collision(const Vector7d& from, const Vector7d& to) {
  return fr3_self_guard().clip(from, to).q;
}

// `chain` with each joint limit inside FR3_JOINT_LOWER_LIMITS to IK_JOINT_UPPER_LIMITS, so a slide keeps joint 4 at or
// below its IK bound.
inline sk::Chain in_ik_joint_box(const sk::Chain& chain) {
  std::vector<sk::Link> links = chain.links();
  for (sk::Link& link : links)
    if (link.joint >= 0) {
      const auto j = static_cast<size_t>(link.joint);
      link.lower = std::max(link.lower, FR3_JOINT_LOWER_LIMITS[j]);
      link.upper = std::min(link.upper, IK_JOINT_UPPER_LIMITS[j]);
    }
  return sk::Chain(std::move(links));
}

// The joints of the live IK, and what holds the tool short of the target there: sides of the box, and
// SELF_COLLISION_KEY for the self pairs.
struct PoseIkAnswer {
  Vector7d q;
  std::set<std::string> held_by;
};

// Joints that put the tool as close as the bounds allow to `target_pose_wxyz` (tx, ty, tz, qw, qx, qy, qz).
// Each joint stays within `max_step` of q0 and within the joint limits of `guard`, which are those of in_ik_joint_box.
// The solve is that of sk::ReachSolver on the tool of `kinematics`; then the move from q0, or from its nearest point
// within the limits, stops at the clip of `guard`. The gripper is at `opening` all the while. Raises
// std::invalid_argument when q0 is more than `max_step` outside the FR3 limits.
template <typename Kinematics>
PoseIkAnswer solve_pose_ik(const Kinematics& kinematics, const Eigen::Ref<const Vector7d>& target_pose_wxyz,
                           const Eigen::Ref<const Vector7d>& q0, double max_step, const sk::Guard& guard,
                           const sk::Opening& opening = {}) {
  for (int i = 0; i < 7; ++i)  // NaN fails the comparison too
    if (!(q0(i) - max_step <= FR3_JOINT_UPPER_LIMITS[i] && q0(i) + max_step >= FR3_JOINT_LOWER_LIMITS[i]))
      throw std::invalid_argument("no joints are within max_step of q0 and inside the FR3 limits");
  sk::ReachParams params;
  params.window = max_step;
  params.posture = Eigen::Map<const Vector7d>(IK_POSTURE_JOINTS.data());
  params.posture_pull = IK_POSTURE_PULL_PER_COMMAND;
  const sk::ReachSolver solver(guard, guard.model().chain.joint_link(6), Eigen::Isometry3d::Identity(), params);
  const Eigen::Isometry3d target =
      Eigen::Translation3d(target_pose_wxyz.head<3>()) *
      Eigen::Quaterniond(target_pose_wxyz(3), target_pose_wxyz(4), target_pose_wxyz(5), target_pose_wxyz(6))
          .normalized();
  const auto tool_at = [&](const Eigen::VectorXd& q) {
    const ToolKinematics tool = kinematics(Vector7d(q));
    return sk::ToolState{Eigen::Isometry3d(tool.pose), tool.jacobian};
  };
  const sk::ReachResult reach = solver.solve(target, q0, tool_at, opening);
  const sk::ClipResult clip = guard.clip(reach.start, reach.q, {}, opening);
  PoseIkAnswer answer{clip.q, {}};
  answer.held_by.insert(reach.bound_sides.begin(), reach.bound_sides.end());
  answer.held_by.insert(clip.bound_sides.begin(), clip.bound_sides.end());
  if (reach.self_bound || clip.self_bound) answer.held_by.insert(SELF_COLLISION_KEY);
  return answer;
}

// solve_pose_ik on the FR3 self pairs, with no box.
template <typename Kinematics>
PoseIkAnswer solve_pose_ik(const Kinematics& kinematics, const Eigen::Ref<const Vector7d>& target_pose_wxyz,
                           const Eigen::Ref<const Vector7d>& q0, double max_step) {
  static const sk::Guard guard = [] {
    sk::ArmModel model = fr3_arm_model();
    model.chain = in_ik_joint_box(model.chain);
    return sk::Guard(std::move(model), {}, fr3_guard_params());
  }();
  return solve_pose_ik(kinematics, target_pose_wxyz, q0, max_step, guard);
}

}  // namespace positronic_franka
