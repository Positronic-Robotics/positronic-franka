#pragma once

#include <franka/robot.h>
#include <franka/control_types.h>
#include <franka/model.h>
#include <franka/robot_state.h>

#include <array>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <atomic>
#include <mutex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <shared_kinematics/rest.hpp>

#include "control_exception_record.hpp"
#include "control_loop_watch.hpp"
#include "control_modes.hpp"
#include "franka_speed_curve.hpp"
#include "impedance_law.hpp"
#include "joint_margin.hpp"
#include "last_gripper_report.hpp"
#include "pose_ik.hpp"
#include "trajectory_generator.hpp"
#include "arm_guards.hpp"
#include "plan_check.hpp"
#include "press_limit.hpp"
#include "reference_envelope.hpp"
#include "robot_state.hpp"
#include "thread_scheduling.hpp"
#include "workspace_bounds.hpp"

namespace positronic_franka {

// Arrival: joints within tolerance of the reference and no longer moving, judged on one reading.
//
// KNOWN LIMITATION, accepted: an arm whose resting point is offset from the target by load or
// friction dips into the band at near-zero speed at one end of its swing and settles outside it, so
// that single reading reports REACHED. The status is only a report — the loop goes on driving the
// target until a new one arrives — but it is never taken back, so a caller polling at that instant
// acts on it. Fix, if it ever bites: let the caller pass the tolerances as it passes the deadline.
// internal#162.
constexpr double SETTLE_POSITION_TOLERANCE = 0.05;  // rad
constexpr double SETTLE_VELOCITY_TOLERANCE = 0.05;  // rad/s
// A joint position motion starts only with every joint slower than this. Franka starts a joint trajectory with
// q = q_c and dq_c = 0. A joint that moves at v while the first command holds still steps its speed by v in one 1 ms
// tick: an acceleration of v / 1 ms, past the 10 rad/s^2 of FR3 when v > 0.01 rad/s. The robot then stops the arm with
// joint_motion_generator_velocity_discontinuity.
constexpr double MOTION_START_VELOCITY_TOLERANCE = 0.005;  // rad/s
// The stop of the torque loop holds the arm until every joint is slower than MOTION_START_VELOCITY_TOLERANCE, so that
// a position loop can start next. It gives up after this many ticks (1 kHz), so an arm that never goes quiet still
// releases the control loop.
constexpr int SETTLE_TICKS_CAP = 3000;
// Deadline used when the caller names none. Generous for a joint move on this arm.
constexpr double DEFAULT_MOVE_DEADLINE_S = 15.0;
// A running control loop with no robot state for this long counts as stuck in libfranka. Far above any
// normal gap: at the end of a motion, libfranka calls no callback for up to about 1.2 s.
constexpr double DEFAULT_CONTROL_LINK_TIMEOUT_S = 10.0;
// A running control loop with no robot state for this long after a tick has a motion that the robot ended. From the
// first state of such a motion, libfranka calls no callback until the robot reports why, after the arm has stopped.
constexpr std::chrono::milliseconds STALE_STATE_AFTER{100};
// Within this distance of its target on every joint, rad, a reference that the speed scale of the box slows takes
// the target. At 1 m from a joint it is 0.1 mm, inside the 1 mm path tolerance of the clip.
constexpr double BOX_HOLD_TOLERANCE = 1e-4;

// Robot construction defaults, shared with the Python bindings.
constexpr franka::RealtimeConfig DEFAULT_REALTIME_CONFIG = franka::RealtimeConfig::kIgnore;
constexpr double DEFAULT_RELATIVE_DYNAMICS_FACTOR = 1.0;
inline const ControlMode DEFAULT_CONTROL_MODE = InternalImpedance{};

class Robot {
 public:
  explicit Robot(const std::string& ip,
                 franka::RealtimeConfig realtime_config = DEFAULT_REALTIME_CONFIG,
                 double relative_dynamics_factor = DEFAULT_RELATIVE_DYNAMICS_FACTOR,
                 ControlMode control_mode = DEFAULT_CONTROL_MODE,
                 double control_link_timeout_s = DEFAULT_CONTROL_LINK_TIMEOUT_S,
                 std::optional<WorkspaceBounds> workspace_bounds = std::nullopt,
                 bool clip_joint_targets_self_collision = false,
                 std::optional<sk::ArmModel> arm_model = std::nullopt,
                 std::optional<sk::JointSpeedLimits> joint_speed_limits = std::nullopt,
                 double reference_share = MAX_REFERENCE_SHARE,
                 std::optional<double> joint_limit_margin = std::nullopt)
      : loop_watch_(control_link_timeout_(control_link_timeout_s)),
        control_link_lost_(control_link_lost_message_(control_link_timeout_s)),
        joint_speed_limits_([&joint_speed_limits] {
          if (joint_speed_limits) joint_speed_limits->check(7);
          return std::move(joint_speed_limits);
        }()),
        reference_share_(checked_reference_share(reference_share)),
        robot_(connect_(ip, realtime_config)),
        relative_dynamics_factor_(std::clamp(relative_dynamics_factor, 0.0001, 1.0)),
        clip_joint_targets_self_collision_(clip_joint_targets_self_collision),
        joint_limit_margin_(joint_limit_margin),
        arm_model_(arm_model ? std::move(*arm_model) : fr3_arm_model()),
        workspace_bounds_(std::move(workspace_bounds)),
        guards_(make_loop_guards(arm_model_, workspace_bounds_, clip_joint_targets_self_collision_,
                                 kept_margin_())),
        guard_counts_(workspace_bounds_) {
    model_ = std::make_unique<franka::Model>(robot_->loadModel());
    // Force-apply: the equality guard in set_control_mode must not skip pushing k_theta when the
    // requested mode happens to equal the default — the robot may persist stiffness from past sessions.
    apply_control_mode_(control_mode);
  }

  ~Robot() {
    try {
      stop_control_loop_();
    } catch (const std::exception& e) {
      // A stuck loop still uses this object, so it cannot be left behind.
      std::cerr << "Robot teardown: " << e.what() << "; waiting for the control loop" << std::endl;
      control_thread_.join();
    }
  }

  State state() {
    auto [rs, software_ref] = read_state_snapshot_();
    const Eigen::Matrix4d T = flange_pose(Eigen::Map<const Eigen::Matrix4d>(rs.O_T_EE.data()),
                                          Eigen::Map<const Eigen::Matrix4d>(rs.F_T_EE.data()));
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Quaterniond q(R);

    State st{};
    st.q = Eigen::Map<const Vector7d>(rs.q.data());
    st.dq = Eigen::Map<const Vector7d>(rs.dq.data());
    // Under torque control the reference lives in the software loop, not in the robot's q_d; report
    // whichever reference the active controller tracks.
    st.q_d = software_ref ? *software_ref : Eigen::Map<const Vector7d>(rs.q_d.data());
    st.tau_J = Eigen::Map<const Vector7d>(rs.tau_J.data());
    st.tau_J_d = Eigen::Map<const Vector7d>(rs.tau_J_d.data());
    st.flange_pose << t.x(), t.y(), t.z(), q.w(), q.x(), q.y(), q.z();
    st.time = rs.time.toSec();
    st.error = rs.current_errors ? 1 : 0;
    if (st.error) {
      st.error_message = static_cast<std::string>(rs.current_errors);
    }
    st.robot_mode = rs.robot_mode;
    // NOTE: This relies on the fact that we don't configure EE_T_K frame.
    st.end_effector_wrench = Eigen::Map<const Vector6d>(rs.K_F_ext_hat_K.data());
    {
      std::lock_guard<std::mutex> lk(guard_mutex_);
      if (workspace_bounds_) st.bounds_hash = workspace_bounds_->hash();
      st.guard = guard_counts_.report();
      st.committed_target = committed_target_;
    }
    {
      std::lock_guard<std::mutex> lk(last_state_mutex_);
      st.reference_braked_ticks = reference_counts_.braked_ticks;
      st.reference_band_clamps = reference_counts_.band_clamps;
    }
    // A stuck loop serves the same cached state for good, so no robot error can appear in it.
    if (end_stuck_loop_()) {
      add_error_(st, control_link_lost_);
    } else if (loop_watch_.silent_after_a_tick(STALE_STATE_AFTER)) {
      add_error_(st, stale_state_message_());
    }
    // Written here, not in the control loop, so that the write takes no time from a tick.
    if (const std::optional<SlowTicks> slow = loop_watch_.take_slow_ticks())
      std::cerr << slow_ticks_message(*slow) << std::endl;
    return st;
  }

  // Apply a mode with the least interruption it allows: an equal mode is a no-op; a gains-only
  // SoftwareImpedance change reaches the running torque loop without stopping motion; anything else
  // stops the loop (clearing the pending target) and the next command starts the matching one.
  // k_theta is pushed to the robot; software gains live only in the torque loop.
  void set_control_mode(const ControlMode& mode) {
    if (mode == control_mode_) return;
    apply_control_mode_(mode);
  }

  ControlMode control_mode() const { return control_mode_; }

  // Set the workspace bounds, or remove them with nullopt, and start a new guard report. Only at rest: raises
  // std::runtime_error while a move is in flight or the arm moves.
  void set_workspace_bounds(const std::optional<WorkspaceBounds>& bounds) {
    if (!at_rest_())
      throw std::runtime_error("workspace bounds change only at rest: a move is in flight or the arm moves");
    LoopGuards guards = make_loop_guards(arm_model_, bounds, clip_joint_targets_self_collision_, kept_margin_());
    std::lock_guard<std::mutex> lk(guard_mutex_);
    workspace_bounds_ = bounds;
    guards_ = std::move(guards);
    guard_counts_ = GuardCounts(bounds);
    ++guards_version_;
  }

  std::optional<WorkspaceBounds> workspace_bounds() {
    std::lock_guard<std::mutex> lk(guard_mutex_);
    return workspace_bounds_;
  }

  // The gripper is at opening `measured` and moves to `commanded`, 0 closed to 1 open. A hull of the arm model with
  // offsets then meets the sides where the fingers are on that move. With no report for GripperReport::FRESH_S, it
  // meets them at every opening. Raises std::invalid_argument for a value outside 0 to 1.
  void set_gripper_opening(double measured, double commanded) { gripper_.set(measured, commanded); }

  // The move in flight, read without blocking.
  Goal goal() {
    // A stuck loop never reaches its deadline check, so end its move here.
    end_stuck_loop_();
    std::lock_guard<std::mutex> lk(goal_mutex_);
    if (goal_abort_ != LoopAbort::kNone) return Goal{goal_status_, loop_abort_reason_(goal_abort_)};
    return Goal{goal_status_, goal_error_};
  }

  // The time, s, in which the torque loop of `mode` moves its reference from q_from at rest to target, or to the goal
  // range for a target past it, at 1 kHz; infinity past 60 s. Before the first SoftwareImpedance mode checks the robot
  // curve, it takes the curve of joint_speed_limits. It counts max_reference_speed and the range brake, not
  // max_tool_point_speed, so under a tool-point cap the reference can take longer: a caller adds that cap's time.
  double reference_travel_s(const Vector7d& q_from, const Vector7d& target, const SoftwareImpedance& mode) const {
    // The control period, s, and the longest travel it counts, s.
    constexpr double travel_dt = 1e-3;
    constexpr double travel_most_s = 60.0;
    const sk::RateLimiter limiter(reference_limits_(mode));
    return limiter.travel_time(q_from, Vector7d::Zero(), target, travel_dt, travel_most_s, false);
  }

  // Command a joint move. Poll `goal()` for IN_FLIGHT / REACHED / BOUNDED / ABORTED.
  //
  // Starts the control loop if it is not running, then publishes the target to it. Both control
  // modes report the same way; how the arm gets there is the mode's business. A move that starts a
  // position loop first waits up to START_REST.timeout for rest; every other call returns at once.
  //
  // `deadline_s` bounds the move: it ABORTS if the arm has not settled by then. An argument, not a
  // constant, because reach, gains and payload decide what is reasonable and only the caller knows
  // them.
  //
  // `held_by` names what holds q_target short of a commanded pose, as solve_pose gives it, and the guard report counts
  // it. With a side in it the move ends BOUNDED. SELF_COLLISION_KEY alone does not change how the move ends.
  void set_target_joints(const Eigen::Ref<const Vector7d>& q_target, double deadline_s = DEFAULT_MOVE_DEADLINE_S,
                         const std::set<std::string>& held_by = {}) {
    // A torque-mode target becomes the reference verbatim, so a NaN here would become NaN torques.
    if (!q_target.allFinite()) {
      throw std::invalid_argument("q_target must be finite");
    }
    // NaN fails every comparison and infinity never arrives, so either would leave a stuck move
    // IN_FLIGHT for good; zero or negative would abort on the first callback.
    if (!std::isfinite(deadline_s) || deadline_s <= 0.0) {
      throw std::invalid_argument("deadline_s must be finite and strictly positive");
    }
    check_held_by_(held_by);
    const GuardedTarget guarded = guard_target_(q_target);
    const bool held_at_a_side = std::any_of(held_by.begin(), held_by.end(),
                                            [](const std::string& key) { return key != SELF_COLLISION_KEY; });
    const bool bounded = guarded.q != q_target || held_at_a_side;
    std::uint64_t goal_id = 0;
    if (!control_running_.load()) {
      if (control_thread_.joinable()) {
        control_thread_.join();
      }
      // Arm between the join and the launch, so exactly one loop can settle this goal. Later, and a
      // loop dying before the goal exists leaves it armed on a dead thread, IN_FLIGHT forever.
      // Earlier, and the outgoing loop can abort the move its successor is about to run.
      goal_id = arm_goal_(bounded);
      // Starting a loop issues a Move command, which the robot refuses while it holds an error
      // ("command not possible in the current mode"), so the fresh thread would die on its first
      // tick. Report the robot's own error instead. Clearing is the caller's call: a reflex means
      // the arm hit something, and only the caller knows whether resuming is safe.
      // Best effort — if the state read itself fails, let the loop report what is wrong.
      std::string robot_errors;
      std::optional<franka::RobotState> preflight;
      try {
        preflight = read_robot_state_();
        if (const auto errors = preflight->current_errors; static_cast<bool>(errors)) {
          robot_errors = static_cast<std::string>(errors);
        }
      } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch)
      }
      if (!robot_errors.empty()) {
        fail_goal_(goal_id, "robot reports an error, recover before commanding a move: " + robot_errors);
        return;
      }
      // The robot stops a joint position motion that starts while the arm moves, and the arm then holds a fault.
      if (preflight && std::holds_alternative<InternalImpedance>(control_mode_)) {
        if (const auto moving = wait_for_rest_(*preflight)) {
          fail_goal_(goal_id, *moving);
          return;
        }
      }
      stop_requested_.store(false);
      // Drop anything a dead loop left queued — no loop consumed it, and this call's own publish
      // comes below, so the replacement loop's first ticks must not see the stale target.
      has_target_.store(false);
      {
        std::lock_guard<std::mutex> lk(target_mutex_);
        target_goal_id_ = 0;
      }
      // The slot can hold the limiter of an earlier mode, which a gains change in the last loop swapped out.
      if (const auto* software = std::get_if<SoftwareImpedance>(&control_mode_)) install_reference_limiter_(*software);
      // Seed the cache from the read above, so state() has something to serve the moment the loop
      // counts as running. libfranka allows one operation on the connection at a time, so a state()
      // that falls through to readOnce() in the gap before the loop's first tick takes the
      // connection the control thread is claiming, and one of the two dies.
      {
        std::lock_guard<std::mutex> lk(last_state_mutex_);
        last_state_ = std::move(preflight);
        last_software_ref_.reset();
      }
      loop_watch_.start();
      control_running_.store(true);
      // Snapshot the mode here: callers are serialized, so set_control_mode does not run now, while the
      // thread body would race a concurrent gains handoff writing control_mode_.
      const ControlMode mode = control_mode_;
      try {
        control_thread_ = std::thread([this, mode] {
          take_control_thread_priority_();
          if (const auto* software = std::get_if<SoftwareImpedance>(&mode)) {
            this->run_joint_torque_control_(*software);
          } else {
            this->run_joint_position_control_(std::get<InternalImpedance>(mode));
          }
        });
      } catch (...) {
        // No thread means nothing will ever clear control_running_ or settle the goal armed above.
        control_running_.store(false);
        loop_watch_.exited();
        fail_goal_(goal_id, "could not start the control loop");
        throw;
      }
    } else {
      // Loop already running (every move after the first): no join to order against, so arming
      // immediately before the publish below is enough. If it dies in the window,
      // `finish_control_thread_` aborts this goal with the loop's own reason.
      goal_id = arm_goal_(bounded);
    }
    {
      std::lock_guard<std::mutex> lk(guard_mutex_);
      committed_target_ = guarded.q;
      guard_counts_.start_target(goal_id);
      for (const std::string& key : held_by) guard_counts_.count_binding(goal_id, key);
      for (const std::string& key : guarded.bound) guard_counts_.count_binding(goal_id, key);
    }
    {
      std::lock_guard<std::mutex> lk(target_mutex_);
      target_q_ = guarded.q;
      target_from_ = guarded.from;
      target_goal_id_ = goal_id;
      // Carried with the target, so a later call cannot retroactively change this move's deadline.
      target_deadline_s_ = deadline_s;
      has_target_.store(true);
    }
    // The loop can exit between the `control_running_` read above and this publish, leaving the goal
    // IN_FLIGHT with nothing left to settle it — so re-read and abort it here. A false read is final
    // (callers are serialized), and `settle_goal_` ignores an already-settled goal, so a
    // `finish_control_thread_` landing in between wins with its own, better reason.
    if (!control_running_.load()) {
      fail_goal_(goal_id, "the control loop stopped before it took up the target");
    }
  }

  // Forward Kinematics: compute the flange pose (tx, ty, tz, qw, qx, qy, qz) from joints q (7,)
  Vector7d forward_kinematics(
      const Eigen::Ref<const Vector7d>& q) {
    franka::RobotState st = read_robot_state_();
    st.q = to_std_array7_(q);

    const Eigen::Matrix4d T = flange_pose_matrix_(st);
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Quaterniond quat(R);

    Vector7d pose;
    pose << t.x(), t.y(), t.z(), quat.w(), quat.x(), quat.y(), quat.z();
    return pose;
  }

  // Model terms at explicit joint values, with the robot's current frames and load. The same terms
  // the SoftwareImpedance loop uses, so logged traces can be checked offline against the law. The
  // Jacobian is at `stiffness_point`, in flange axes from the flange origin, where the law's Cartesian gains act.
  SpatialJacobian zero_jacobian(const Eigen::Ref<const Vector7d>& q, const std::array<double, 3>& stiffness_point) {
    franka::RobotState st = read_robot_state_();
    st.q = to_std_array7_(q);
    return flange_point_jacobian_(st, Eigen::Map<const Eigen::Vector3d>(stiffness_point.data()));
  }

  Vector7d coriolis(const Eigen::Ref<const Vector7d>& q, const Eigen::Ref<const Vector7d>& dq) {
    franka::RobotState st = read_robot_state_();
    st.q = to_std_array7_(q);
    st.dq = to_std_array7_(dq);
    const auto cor = model_->coriolis(st);
    return Eigen::Map<const Vector7d>(cor.data());
  }

  // Inverse Kinematics to the flange pose in base frame (tx, ty, tz, qw, qx, qy, qz)
  Vector7d inverse_kinematics(
      const Eigen::Ref<const Vector7d>& flange_pose_wxyz,
      double tol = DAMPED_IK_TOLERANCE, int max_iters = DAMPED_IK_MAX_ITERATIONS, double min_step = DAMPED_IK_MIN_STEP,
      double pinv_reg = DAMPED_IK_DAMPING, double nullspace_gain = DAMPED_IK_NULLSPACE_GAIN,
      double line_search_alpha = DAMPED_IK_LINE_SEARCH_ALPHA, double line_search_beta = DAMPED_IK_LINE_SEARCH_BETA,
      int line_search_max_steps = DAMPED_IK_LINE_SEARCH_MAX_STEPS) {
    auto base = read_robot_state_();
    Vector7d q0 = Eigen::Map<const Vector7d>(base.q.data());
    return inverse_kinematics_q0(flange_pose_wxyz, q0, tol, max_iters, min_step, pinv_reg, nullspace_gain,
                                 line_search_alpha, line_search_beta, line_search_max_steps);
  }

  Vector7d inverse_kinematics_q0(
      const Eigen::Ref<const Vector7d>& flange_pose_wxyz,
      const Eigen::Ref<const Vector7d>& q0,
      double tol = DAMPED_IK_TOLERANCE, int max_iters = DAMPED_IK_MAX_ITERATIONS, double min_step = DAMPED_IK_MIN_STEP,
      double pinv_reg = DAMPED_IK_DAMPING, double nullspace_gain = DAMPED_IK_NULLSPACE_GAIN,
      double line_search_alpha = DAMPED_IK_LINE_SEARCH_ALPHA, double line_search_beta = DAMPED_IK_LINE_SEARCH_BETA,
      int line_search_max_steps = DAMPED_IK_LINE_SEARCH_MAX_STEPS) {
    franka::RobotState st = read_robot_state_();
    const auto kinematics = [&](const Vector7d& q) {
      st.q = to_std_array7_(q);
      return ToolKinematics{flange_pose_matrix_(st), flange_jacobian_(st)};
    };
    return solve_damped_pose_ik(kinematics, flange_pose_wxyz, q0, tol, max_iters, min_step, pinv_reg, nullspace_gain,
                                line_search_alpha, line_search_beta, line_search_max_steps);
  }

  // The IK for a live command: the joints that bring the flange as close as the bounds and the self-collision
  // clearance allow to flange_pose_wxyz, from the measured joints.
  Vector7d inverse_kinematics_with_limits(const Eigen::Ref<const Vector7d>& flange_pose_wxyz) {
    return solve_pose(flange_pose_wxyz).q;
  }

  Vector7d inverse_kinematics_with_limits(const Eigen::Ref<const Vector7d>& flange_pose_wxyz,
                                          const Eigen::Ref<const Vector7d>& q0, double max_step) {
    return solve_pose(flange_pose_wxyz, q0, max_step).q;
  }

  // The answer of inverse_kinematics_with_limits, with what holds it short of flange_pose_wxyz. Give both to
  // set_target_joints.
  PoseIkAnswer solve_pose(const Eigen::Ref<const Vector7d>& flange_pose_wxyz) {
    const franka::RobotState base = read_robot_state_();
    return solve_pose(flange_pose_wxyz, Eigen::Map<const Vector7d>(base.q.data()), IK_MAX_JOINT_STEP);
  }

  PoseIkAnswer solve_pose(const Eigen::Ref<const Vector7d>& flange_pose_wxyz, const Eigen::Ref<const Vector7d>& q0,
                          double max_step) {
    franka::RobotState st = read_robot_state_();
    const auto kinematics = [&](const Vector7d& q) {
      st.q = to_std_array7_(q);
      return ToolKinematics{flange_pose_matrix_(st), flange_jacobian_(st)};
    };
    return solve_pose_ik(kinematics, flange_pose_wxyz, q0, max_step, *guards_snapshot_().ik,
                         gripper_.to_commanded());
  }

private:

  // Utilities for IK readability
  static std::array<double, 7> to_std_array7_(const Vector7d& v) {
    std::array<double, 7> a{};
    for (size_t i = 0; i < 7; ++i) a[i] = v(i);
    return a;
  }

  Eigen::Matrix4d flange_pose_matrix_(const franka::RobotState& st) const {
    const auto T_data = model_->pose(franka::Frame::kFlange, st);
    return Eigen::Map<const Eigen::Matrix4d>(T_data.data());
  }

  SpatialJacobian flange_jacobian_(const franka::RobotState& st) const {
    const auto J_data = model_->zeroJacobian(franka::Frame::kFlange, st);
    return Eigen::Map<const SpatialJacobian>(J_data.data());
  }

  SpatialJacobian flange_point_jacobian_(const franka::RobotState& st, const Eigen::Vector3d& flange_to_point) const {
    return point_jacobian(ToolKinematics{flange_pose_matrix_(st), flange_jacobian_(st)}, flange_to_point);
  }

  // The point Jacobian at joints `q`, with the frames and load of `st`.
  SpatialJacobian flange_point_jacobian_at_(franka::RobotState st, const Vector7d& q,
                                            const Eigen::Vector3d& flange_to_point) const {
    st.q = to_std_array7_(q);
    return flange_point_jacobian_(st, flange_to_point);
  }

 public:
  double relative_dynamics_factor() const { return relative_dynamics_factor_; }

 private:
  // libfranka 0.21 raises the thread that builds its Robot to SCHED_FIFO 99 where the process may, and each thread
  // that the caller starts later inherits it. The caller keeps its own scheduling; only the control thread is raised.
  static std::unique_ptr<franka::Robot> connect_(const std::string& ip, franka::RealtimeConfig realtime_config) {
    const KeepThreadScheduling keep;
    return std::make_unique<franka::Robot>(ip, realtime_config);
  }

  // Where the kernel refuses it, the loop runs at normal priority, and the first refusal of this Robot is reported.
  void take_control_thread_priority_() {
    const int refused = set_current_thread_scheduling({SCHED_FIFO, CONTROL_THREAD_PRIORITY});
    if (refused != 0 && !control_thread_priority_refused_.exchange(true)) {
      std::cerr << control_thread_priority_refused_message(refused) << std::endl;
    }
  }

  void run_joint_position_control_(const InternalImpedance& mode) {
    std::string thread_error;
    try {
      TrajectoryGenerator traj(relative_dynamics_factor_, JointRange{FR3_JOINT_LOWER_LIMITS, FR3_JOINT_UPPER_LIMITS});

      robot_->control(
        [&, this,
         first = true,
         goal_in_flight = std::uint64_t{0},
         elapsed_s = 0.0,
         deadline_s = 0.0,
         stopping = false,
         guard = LoopGuard{},
         plan_check = PlanCheck{},
         press_limit = PlanPressLimit(mode.k_theta, kept_margin_()),
         slowed_by = std::optional<std::string_view>{},
         checked_goal = std::uint64_t{0},  // the goal of checked_target, also after it settles
         checked_target = Vector7d(Vector7d::Zero())](const franka::RobotState& st,
                                                       franka::Duration period) mutable -> franka::JointPositions {
          const ControlLoopWatch::Tick ticking(loop_watch_);
          {
            std::lock_guard<std::mutex> lk(last_state_mutex_);
            last_state_ = st;
          }
          const std::uint64_t seen = guard.version;
          refresh_loop_guard_(guard, &LoopGuards::position);
          // New guards start at full speed, with no side that slowed the plan.
          if (guard.version != seen) {
            slowed_by.reset();
            traj.set_velocity_scale(1.0);
          }
          traj.set_phase_synchronization(static_cast<bool>(guard.target));
          record_deepest_(guard, Eigen::Map<const Vector7d>(st.q.data()));

          if (first) {
            traj.start_at_rest(st.q_d);
            first = false;
          } else if (!stopping && stop_requested_.load()) {
            stopping = true;
            has_target_.store(false);
            traj.brake_to_rest();
          }

          std::optional<Vector7d> plan_to_check;
          if (!stopping && has_target_.load()) {
            std::lock_guard<std::mutex> lk(target_mutex_);
            const bool planned = traj.set_target(target_q_);
            has_target_.store(false);
            goal_in_flight = std::exchange(target_goal_id_, 0);
            elapsed_s = 0.0;
            // Plan duration plus the settle budget, so a slow `relative_dynamics_factor` gets the
            // time it asked for while a move that overruns its own plan still ends.
            deadline_s = std::exchange(target_deadline_s_, 0.0);
            // A rejected plan leaves the previous trajectory playing, so stop it: the goal is about
            // to report ABORTED, and a caller acting on that must not have the arm still driving
            // toward the superseded target.
            if (!planned) {
              abort_goal_in_loop_(goal_in_flight, LoopAbort::kPlanRejected);
              goal_in_flight = 0;
              traj.brake_to_rest();
            } else if (guard.target) {
              plan_to_check = target_q_;
            }
          }
          if (plan_to_check) {
            checked_target = *plan_to_check;
            checked_goal = goal_in_flight;
            brake_at_a_pass_(plan_check.start(*guard.target, traj, guard.motion), guard, plan_check, traj,
                             checked_goal, checked_target);
          }
          if (guard.target && !stopping)
            step_the_plan_check_(guard, traj, plan_check, slowed_by, checked_goal, checked_target);

          double pace = 1.0;
          if (guard.position_press_cap && !stopping)
            pace = limit_the_press_(guard, st, press_limit, traj, plan_check, checked_goal, checked_target);

          auto pos = traj.step(period.toSec(), pace);

          // Arrival is physical — at the reference and not moving — not an exhausted trajectory,
          // which the internal controller only tracks approximately. `traj.active()` is passed
          // rather than gating the call: there is no arrival to test while the reference is still
          // being shaped (a Ruckig move starts with both at rest, which would read as REACHED on
          // tick one), but the deadline must keep running through that phase.
          if (goal_in_flight != 0) {
            const Arrival outcome = arrival_(Eigen::Map<const Vector7d>(pos.data()),
                                             Eigen::Map<const Vector7d>(st.q.data()),
                                             Eigen::Map<const Vector7d>(st.dq.data()),
                                             traj.active() || press_limit.lifts(traj),
                                             period.toSec(), deadline_s, elapsed_s);
            if (settle_on_arrival_(goal_in_flight, outcome)) {
              goal_in_flight = 0;
              // ABORTED says the move stopped short, so the arm has to actually stop rather than
              // keep being driven at the expired target.
              if (outcome == Arrival::Stalled) traj.brake_to_rest();
            }
          }

          if (!traj.active() && stopping) {
            auto cmd = franka::JointPositions(pos);
            cmd.motion_finished = true;
            return cmd;
          }

          return franka::JointPositions(pos);
        },
        // The rate limiter keeps each command within the FR3 limits from the last command that the robot took, so the
        // command after one that the robot missed is not a step.
        franka::ControllerMode::kJointImpedance, true /* limit_rate */, 100.0 /* cutoff_frequency */);
    } catch (const std::exception& e) {
      // Printed as well as reported: a streamed target arms no goal, so this is its only record.
      print_control_thread_error("Joint", e);
      thread_error = e.what();
    }
    finish_control_thread_(std::move(thread_error));
  }

  // The gains of a running torque loop, from its SoftwareImpedance mode. A change keeps the spring torque ramp.
  struct TorqueGains {
    explicit TorqueGains(const SoftwareImpedance& imp) : spring_limiter(imp.max_spring_torque_rate) { take(imp); }
    void take(const SoftwareImpedance& imp) {
      Kq = Eigen::Map<const Vector7d>(imp.kq.data());
      Kqd = Eigen::Map<const Vector7d>(imp.kqd.data());
      Kx = Eigen::Map<const Vector6d>(imp.kx.data());
      Kxd = Eigen::Map<const Vector6d>(imp.kxd.data());
      spring_limiter.set_max_rate(imp.max_spring_torque_rate);
      max_reference_speed = Eigen::Map<const Vector7d>(imp.max_reference_speed.data());
      stiffness_point = Eigen::Map<const Eigen::Vector3d>(imp.stiffness_point.data());
      max_tool_point_speed = imp.max_tool_point_speed;
      tool_point = Eigen::Map<const Eigen::Vector3d>(imp.tool_point.data());
    }
    Vector7d Kq, Kqd;
    Vector6d Kx, Kxd;
    SpringTorqueRateLimiter spring_limiter;
    Vector7d max_reference_speed;
    Eigen::Vector3d stiffness_point;
    std::optional<double> max_tool_point_speed;
    Eigen::Vector3d tool_point;
  };

  // Torque-interface control loop running the polymetis hybrid impedance law:
  //   tau = (J^T Kx J + Kq)(q_d - q) - (J^T Kxd J + Kqd) dq + coriolis
  // with a jump of the spring term rate-capped (impedance_law.hpp). Gravity is compensated by libfranka underneath
  // the torque command. Shares the target/stop/goal machinery with the position loop; only the reference differs:
  // q_d moves to each target in a straight line at max_reference_speed, slower near a joint limit by the range brake
  // of its RateLimiter, and moves tool_point no faster than max_tool_point_speed, where the position loop shapes a
  // Ruckig trajectory.
  void run_joint_torque_control_(const SoftwareImpedance& imp) {
    TorqueGains gains(imp);
    // The first tick takes it from the slot that set_target_joints filled before this thread started.
    std::unique_ptr<const sk::RateLimiter> limiter;
    // The storage of the loop, sized here: the closure takes it by reference, since a copy of the closure into
    // the std::function of libfranka would drop the room it has.
    sk::RateStep step(7);
    const Vector7d at_rest = Vector7d::Zero();
    LoopGuard guard;
    LineCheck line_check;
    warm_line_check_(guard, line_check);
    std::string thread_error;
    try {
      robot_->control(
        [&, this,
         first = true,
         goal_in_flight = std::uint64_t{0},
         target_goal = std::uint64_t{0},  // the goal of `target`, also after it settles
         elapsed_s = 0.0,
         deadline_s = 0.0,
         stopping = false,
         stop_ticks = 0,
         ref = Vector7d(Vector7d::Zero()),
         target = Vector7d(Vector7d::Zero()),
         clamped = Vector7d(Vector7d::Zero())](const franka::RobotState& st,
                                               franka::Duration period) mutable -> franka::Torques {
          const ControlLoopWatch::Tick ticking(loop_watch_);
          const Vector7d q = Eigen::Map<const Vector7d>(st.q.data());
          const Vector7d dq = Eigen::Map<const Vector7d>(st.dq.data());

          if (first) {
            ref = target = q;
            first = false;
          } else if (!stopping && stop_requested_.load()) {
            stopping = true;
            has_target_.store(false);
            ref = target = q;
          }

          refresh_loop_guard_(guard, &LoopGuards::torque);
          if (has_new_gains_.load()) {
            std::lock_guard<std::mutex> lk(target_mutex_);
            gains.take(new_gains_);
            // Swap, not move: the control thread must not free the old limiter.
            if (new_reference_limiter_) limiter.swap(new_reference_limiter_);
            has_new_gains_.store(false);
          }

          std::optional<Vector7d> checked_from;
          bool band_clamped = false;
          if (!stopping && has_target_.load()) {
            {
              std::lock_guard<std::mutex> lk(target_mutex_);
              target = target_q_;
              checked_from = target_from_;
              target_goal = goal_in_flight = std::exchange(target_goal_id_, 0);
              elapsed_s = 0.0;
              deadline_s = std::exchange(target_deadline_s_, 0.0);
              has_target_.store(false);
            }
            line_check.clear();
            // The goal band: from the live reference, a target deeper than the goal range ends short at its edge.
            limiter->goal_within_range_into(ref, target, clamped);
            band_clamped = clamped != target;
            if (band_clamped) target = end_in_the_goal_range_(goal_in_flight, target, clamped);
          } else if (stopping) {
            line_check.clear();
          }
          // The guard checked the move from where the reference was then, to the target before the band clamp. Check
          // the self pairs of the move from where the reference is now, to the target in force.
          if (guard.target && !guard.target->model().self.pairs.empty() &&
              (band_clamped || (checked_from && *checked_from != ref)))
            line_check.start(*guard.target, ref, target);
          if (guard.target && line_check.pending() && line_check.step(*guard.target, PLAN_CHECK_SAMPLES)) {
            const Vector7d stop = line_check.checked_point();
            end_the_move_short_(target_goal, target, stop, SELF_COLLISION_KEY, guard.version);
            target = stop;
          }

          record_deepest_(guard, q);

          // No trajectory here: the impedance law moves the arm. The speed cap on q_d keeps a large jump in the
          // target from becoming a large spring pull, at any command rate. A period of 0 is a hold.
          limiter->step_into(ref, at_rest, target, period.toSec(), step);
          Vector7d next_ref = step.q;
          if (gains.max_tool_point_speed && next_ref != ref) {
            const SpatialJacobian J_ref = flange_point_jacobian_at_(st, ref, gains.tool_point);
            next_ref = limit_tool_point_speed(ref, next_ref, J_ref.topRows<3>(), *gains.max_tool_point_speed,
                                              period.toSec());
          }
          if (guard.box && next_ref != ref) next_ref = slow_near_the_box_(guard, ref, next_ref, target, period.toSec());
          const SpatialJacobian J = flange_point_jacobian_(st, gains.stiffness_point);
          const Matrix7d Kp = J.transpose() * gains.Kx.asDiagonal() * J + Matrix7d(gains.Kq.asDiagonal());
          next_ref = line_check.within_checked(next_ref);
          if (guard.box && cap_the_press_(guard, q, ref, next_ref, Kp)) {
            next_ref = joint_limit_margin_
                           ? slide_at_the_cap_(guard, *limiter, gains, st, ref, next_ref, target, Kp, line_check,
                                               period.toSec())
                           : Vector7d(guard.pressed.on_line);
          }
          ref = next_ref;

          // The position loop's arrival rule: there is no arrival to test while the reference still moves.
          if (goal_in_flight != 0) {
            const Arrival outcome =
                arrival_(ref, q, dq, /*travelling=*/ref != target, period.toSec(), deadline_s, elapsed_s);
            if (settle_on_arrival_(goal_in_flight, outcome)) {
              goal_in_flight = 0;
              // As above: hold position rather than keep pulling toward a target already reported
              // as not reached.
              if (outcome == Arrival::Stalled) {
                ref = target = q;
                line_check.clear();
              }
            }
          }

          // Publish the state and this tick's final reference in one critical section, so a state()
          // snapshot can never pair them from different ticks.
          {
            std::lock_guard<std::mutex> lk(last_state_mutex_);
            last_state_ = st;
            last_software_ref_ = ref;
            for (const int j : step.joint_limit) ++reference_counts_.braked_ticks[static_cast<std::size_t>(j)];
          }

          const auto cor = model_->coriolis(st);

          const Matrix7d Kd = J.transpose() * gains.Kxd.asDiagonal() * J + Matrix7d(gains.Kqd.asDiagonal());
          const Vector7d tau = impedance_torque(Kp, Kd, ref, q, dq, Eigen::Map<const Vector7d>(cor.data()),
                                                gains.spring_limiter, gains.max_reference_speed, period.toSec());

          std::array<double, 7> tau_arr;
          Eigen::Map<Vector7d>(tau_arr.data()) = tau;
          franka::Torques cmd(tau_arr);

          if (stopping) {
            // The spring at ref = q plus damping brings the arm to rest; finish once at rest (capped).
            ++stop_ticks;
            if (stop_has_settled(gains.spring_limiter, dq, MOTION_START_VELOCITY_TOLERANCE) ||
                stop_ticks >= SETTLE_TICKS_CAP) {
              cmd.motion_finished = true;
            }
          }
          return cmd;
        },
        true /* limit_rate */, 100.0 /* cutoff_frequency */);
    } catch (const std::exception& e) {
      // Printed as well as reported: a streamed target arms no goal, so this is its only record.
      print_control_thread_error("Torque", e);
      thread_error = e.what();
    }
    finish_control_thread_(std::move(thread_error));
  }

  // Arm a move and return the id that names it, so an outcome from whatever ran before can be told
  // apart from the move now in flight. A `bounded` move settles BOUNDED where it would settle REACHED.
  std::uint64_t arm_goal_(bool bounded) {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    goal_status_ = GoalStatus::IN_FLIGHT;
    goal_error_.clear();
    goal_abort_ = LoopAbort::kNone;
    goal_bounded_ = bounded;
    return ++goal_id_;
  }

  // Settle the move `id` names. Refuses one already settled, and one that is no longer in flight —
  // an older trajectory finishing must not report the arrival of the move that replaced it. Ids
  // start at 1, so 0 names no move. Never exposed; it exists only for this check.
  void settle_goal_(std::uint64_t id, GoalStatus status, std::string reason = {}) {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    if (goal_status_ != GoalStatus::IN_FLIGHT || goal_id_ != id) return;
    goal_status_ = status == GoalStatus::REACHED && goal_bounded_ ? GoalStatus::BOUNDED : status;
    goal_error_ = std::move(reason);
    goal_abort_ = LoopAbort::kNone;
  }

  // Why the control thread ended a move short. goal() writes the text, so a tick builds no string.
  enum class LoopAbort { kNone, kDeadline, kPlanRejected };

  static const char* loop_abort_reason_(LoopAbort abort) {
    switch (abort) {
      case LoopAbort::kDeadline:
        return "the arm did not reach the target within the deadline";
      case LoopAbort::kPlanRejected:
        return "joint target rejected by the trajectory planner";
      case LoopAbort::kNone:
        break;
    }
    return "";
  }

  // ABORTED for the move `id` names, from the control thread, as settle_goal_ does.
  void abort_goal_in_loop_(std::uint64_t id, LoopAbort abort) {
    std::lock_guard<std::mutex> lk(goal_mutex_);
    if (goal_status_ != GoalStatus::IN_FLIGHT || goal_id_ != id) return;
    goal_status_ = GoalStatus::ABORTED;
    goal_error_.clear();
    goal_abort_ = abort;
  }

  // Settle whichever move is in flight, for the paths that cannot name an id: a dying control loop
  // and a torn-down one.
  void settle_current_goal_(GoalStatus status, std::string reason = {}) {
    std::uint64_t id = 0;
    {
      std::lock_guard<std::mutex> lk(goal_mutex_);
      id = goal_id_;
    }
    settle_goal_(id, status, std::move(reason));
  }

  enum class Arrival { InFlight, Reached, Stalled };

  // The one criterion both control loops share, so REACHED means the same thing in either mode:
  // every joint inside the tolerance band and no longer moving. Stalled is the caller's deadline;
  // nothing here infers a timescale from the arm. An arm held short by contact is stalled.
  static Arrival arrival_(const Vector7d& ref, const Vector7d& q, const Vector7d& dq, bool travelling,
                          double dt, double deadline_s, double& elapsed_s) {
    // Seconds accumulated from the callback's own period, not a tick count: a callback is only
    // nominally 1 ms, so counting invocations under-measures real time under bad scheduling.
    elapsed_s += dt;
    // Arrival is tested first, so an arm that is at the target on the tick its deadline expires
    // reports REACHED. The deadline exists to end a move that is not arriving; one that has
    // arrived is not that move. While the reference is still being shaped there is nothing to
    // test, and only the deadline runs.
    if (!travelling && (ref - q).cwiseAbs().maxCoeff() < SETTLE_POSITION_TOLERANCE &&
        dq.cwiseAbs().maxCoeff() < SETTLE_VELOCITY_TOLERANCE) {
      return Arrival::Reached;
    }
    return elapsed_s >= deadline_s ? Arrival::Stalled : Arrival::InFlight;
  }

  // Apply that outcome to the goal `id` names. Returns true once the move is over, so the caller
  // clears its in-flight id.
  bool settle_on_arrival_(std::uint64_t id, Arrival a) {
    switch (a) {
      case Arrival::Reached:
        complete_goal_(id);
        return true;
      case Arrival::Stalled:
        abort_goal_in_loop_(id, LoopAbort::kDeadline);
        return true;
      case Arrival::InFlight:
        return false;
    }
    return false;
  }

  void complete_goal_(std::uint64_t id) { settle_goal_(id, GoalStatus::REACHED); }

  // The move stopped short.
  void fail_goal_(std::uint64_t id, std::string reason) {
    settle_goal_(id, GoalStatus::ABORTED, std::move(reason));
  }

  // Every control-thread exit path clears control_running_ and settles the move in flight: a thread
  // that died mid-goal (reflex, NaN, connection loss) would otherwise leave a poller waiting forever,
  // and a goal still pending at exit was aborted, not reached. `reason` is what the loop caught
  // ("motion aborted by reflex! [cartesian_reflex]") — nothing else knows it, the exception dies
  // with the thread.
  void finish_control_thread_(std::string reason = {}) {
    control_running_.store(false);
    {
      std::lock_guard<std::mutex> lk(last_state_mutex_);
      last_software_ref_.reset();
    }
    if (reason.empty()) reason = "control loop stopped before the joint target was reached";
    settle_current_goal_(GoalStatus::ABORTED, std::move(reason));
    loop_watch_.exited();
  }

 public:
  void set_collision_behavior(
      const std::array<double, 7>& lower_torque_thresholds_acceleration,
      const std::array<double, 7>& upper_torque_thresholds_acceleration,
      const std::array<double, 7>& lower_torque_thresholds_nominal,
      const std::array<double, 7>& upper_torque_thresholds_nominal,
      const std::array<double, 6>& lower_force_thresholds_acceleration,
      const std::array<double, 6>& upper_force_thresholds_acceleration,
      const std::array<double, 6>& lower_force_thresholds_nominal,
      const std::array<double, 6>& upper_force_thresholds_nominal) {
    robot_->setCollisionBehavior(
        lower_torque_thresholds_acceleration,
        upper_torque_thresholds_acceleration,
        lower_torque_thresholds_nominal,
        upper_torque_thresholds_nominal,
        lower_force_thresholds_acceleration,
        upper_force_thresholds_acceleration,
        lower_force_thresholds_nominal,
        upper_force_thresholds_nominal);
  }

  void set_load(double mass,
                const std::array<double, 3>& F_x_Cload,
                const std::array<double, 9>& I_x_Cload) {
    robot_->setLoad(mass, F_x_Cload, I_x_Cload);
  }

  std::string getRobotModel() {
    std::string urdf = robot_->getRobotModel();

    // The base URDF stops at the flange (link8), where the published pose and the IK are. Append the
    // end-effector frame F_T_EE that Desk sets for the mounted tool.
    auto state = read_robot_state_();
    Eigen::Map<const Eigen::Matrix4d> F_T_EE(state.F_T_EE.data());
    const Eigen::Vector3d t = F_T_EE.block<3, 1>(0, 3);
    const Eigen::Matrix3d R = F_T_EE.block<3, 3>(0, 0);

    // URDF fixed-axis RPY (extrinsic XYZ = intrinsic ZYX reversed)
    const Eigen::Vector3d zyx = R.eulerAngles(2, 1, 0);
    const double roll = zyx(2), pitch = zyx(1), yaw = zyx(0);

    // Find the flange link name dynamically (last <link name="..."> before </robot>).
    // Panda URDFs use "panda_link8", FR3 URDFs use "link8".
    std::string flange_link = "link8";
    auto robot_end = urdf.rfind("</robot>");
    if (robot_end != std::string::npos) {
      auto last_link = urdf.rfind("<link name=\"", robot_end);
      if (last_link != std::string::npos) {
        auto name_start = last_link + 12;  // length of '<link name="'
        auto name_end = urdf.find('"', name_start);
        if (name_end != std::string::npos) {
          flange_link = urdf.substr(name_start, name_end - name_start);
        }
      }
    }

    std::ostringstream snippet;
    snippet << std::setprecision(10)
            << "\n"
            << "  <!-- WARNING: This link and joint were appended by positronic-franka,\n"
            << "       NOT part of the original URDF from libfranka getRobotModel().\n"
            << "       They encode F_T_EE (flange-to-end-effector transform) read from\n"
            << "       franka::RobotState at the time of this call: the tool frame that\n"
            << "       Desk sets. The driver's pose and IK are at the flange. -->\n"
            << "  <link name=\"end_effector\"/>\n"
            << "  <joint name=\"flange_to_end_effector\" type=\"fixed\">\n"
            << "    <parent link=\"" << flange_link << "\"/>\n"
            << "    <child link=\"end_effector\"/>\n"
            << "    <origin xyz=\"" << t.x() << " " << t.y() << " " << t.z() << "\""
            << " rpy=\"" << roll << " " << pitch << " " << yaw << "\"/>\n"
            << "  </joint>\n";

    if (robot_end != std::string::npos) {
      urdf.insert(robot_end, snippet.str());
    }
    return urdf;
  }

  bool recover_from_errors() {
    stop_control_loop_();
    stop_requested_.store(false);
    robot_->automaticErrorRecovery();
    auto state = read_robot_state_();
    return !static_cast<bool>(state.current_errors);
  }

  void stop() {
    stop_control_loop_();
  }

 private:
  franka::RobotState read_robot_state_() { return read_state_snapshot_().first; }

  struct GuardedTarget {
    Vector7d q;
    // The sides, and SELF_COLLISION_KEY, at which the guard shortened the target.
    std::vector<std::string> bound;
    // The reference that the guard checked the move from; empty with no guard.
    std::optional<Vector7d> from;
  };

  // Raises std::invalid_argument for a name in `held_by` that is neither a side of the bounds in force nor
  // SELF_COLLISION_KEY.
  void check_held_by_(const std::set<std::string>& held_by) {
    std::lock_guard<std::mutex> lk(guard_mutex_);
    for (const std::string& name : held_by) {
      const auto is_named = [&name](const Side& side) { return side.name == name; };
      if (name != SELF_COLLISION_KEY &&
          (!workspace_bounds_ ||
           std::none_of(workspace_bounds_->sides().begin(), workspace_bounds_->sides().end(), is_named)))
        throw std::invalid_argument("held_by names '" + name + "', which is no side of the workspace bounds");
    }
  }

  // The target that the guard lets through: the clip of the joint move from the reference at the sides of the box,
  // and at the self-collision floor when the self-collision clip is on.
  GuardedTarget guard_target_(const Vector7d& q_target) {
    const ArmGuards guards = guards_snapshot_();
    if (!guards.target) return {q_target, {}, std::nullopt};
    const Vector7d from = reference_now_();
    const sk::Opening opening = gripper_.to_commanded();
    sk::ClipResult clip = guards.target->clip(from, q_target, {}, opening);
    // A straight move stays between its ends. A slide leaves it, so a slide can pass the joint limit margin.
    if (clip.slid && guards.slide->range_part(from, clip.q) < 1.0)
      clip = guards.slide->clip(from, q_target, {}, opening);
    const Vector7d q = clip.q;
    if (q == q_target) return {q_target, {}, from};
    GuardedTarget out{q, clip.bound_sides, from};
    if (clip.self_bound) out.bound.push_back(SELF_COLLISION_KEY);
    return out;
  }

  // The guards of the loop of the control mode in force.
  ArmGuards guards_snapshot_() {
    std::lock_guard<std::mutex> lk(guard_mutex_);
    return std::holds_alternative<SoftwareImpedance>(control_mode_) ? guards_.torque : guards_.position;
  }

  // What a control loop takes from the guards, and the storage of its box calls, which it reuses at each tick.
  struct LoopGuard {
    // The guard of the box; empty with no bounds.
    std::shared_ptr<const sk::Guard> box;
    // The guard of the box of the bounds, with their pad allowance, for the deepest pass; empty with no bounds.
    std::shared_ptr<const sk::Guard> depth;
    // The guard that clips each joint target on the straight joint line from the reference; empty when none does.
    std::shared_ptr<const sk::Guard> target;
    // The generation of these guards. The loop writes to the guard report only while it is the generation in force.
    std::uint64_t version = 0;
    // The press cap of the box, N; 0 with no bounds.
    double press_cap = 0.0;
    // The press cap of the box in the position loop, N; empty where a pad stops at each side there.
    std::optional<double> position_press_cap;
    // The gripper opening of this tick: from the measured to the commanded one, and the measured one alone.
    sk::Opening motion;
    sk::Opening measured;
    sk::Guard::Scratch scratch;
    // The distances at the measured joints of this tick, from record_deepest_.
    sk::Distances rows;
    // Per row of `rows`, the gradient of a pad past its side; 0 for each other row.
    Eigen::MatrixXd pads_past;
    sk::PressScratch press_scratch;
    // The reference step of this tick under the press cap, from cap_the_press_.
    sk::PressStep pressed;
  };

  // Gives a control loop the gripper opening of this tick, and the guards of its `loop` in force when
  // set_workspace_bounds changed them since it last looked.
  void refresh_loop_guard_(LoopGuard& guard, ArmGuards LoopGuards::*loop) {
    const sk::GripperReport gripper = gripper_.get();
    const double now = LastGripperReport::now();
    guard.motion = gripper.to_commanded(now);
    guard.measured = gripper.measured(now);
    if (guards_version_.load() == guard.version) return;
    std::lock_guard<std::mutex> lk(guard_mutex_);
    guard.box = (guards_.*loop).box;
    guard.target = (guards_.*loop).target;
    // The torque loop's box is the box of the bounds, with their pad allowance.
    guard.depth = guards_.torque.box;
    guard.press_cap = workspace_bounds_ ? workspace_bounds_->press_cap() : 0.0;
    guard.position_press_cap = workspace_bounds_ ? workspace_bounds_->position_press_cap() : std::nullopt;
    guard.version = guards_version_.load();
  }

  // Ends the move `goal` to `target` short at `stop`: the goal ends BOUNDED where it would end REACHED, and the
  // committed target becomes `stop` while it is still `target`. A guard of generation `version` that ends it at `side`,
  // or at SELF_COLLISION_KEY, counts a binding there while the target of `goal` is in force.
  void end_the_move_short_(std::uint64_t goal, const Vector7d& target, const Vector7d& stop,
                           std::optional<std::string_view> side = std::nullopt, std::uint64_t version = 0) {
    {
      std::lock_guard<std::mutex> lk(goal_mutex_);
      if (goal != 0 && goal_id_ == goal && goal_status_ == GoalStatus::IN_FLIGHT) goal_bounded_ = true;
    }
    std::lock_guard<std::mutex> lk(guard_mutex_);
    if (side && guards_version_.load() == version) guard_counts_.count_binding(goal, *side);
    if (committed_target_ == target) committed_target_ = stop;
  }

  // Ends the torque-loop move `goal` to `target` at `clamped`, its clamp to the goal range, and counts each clamped
  // joint. Returns `clamped`.
  Vector7d end_in_the_goal_range_(std::uint64_t goal, const Vector7d& target, const Vector7d& clamped) {
    end_the_move_short_(goal, target, clamped);
    std::lock_guard<std::mutex> lk(last_state_mutex_);
    for (int j = 0; j < 7; ++j)
      if (clamped(j) != target(j)) ++reference_counts_.band_clamps[static_cast<std::size_t>(j)];
    return clamped;
  }

  // Gives `guard` the guards of the torque loop, and sizes the storage of `line_check` for its self pairs, before the
  // loop starts. A guard that the loop takes later sizes the check on its first start.
  void warm_line_check_(LoopGuard& guard, LineCheck& line_check) {
    refresh_loop_guard_(guard, &LoopGuards::torque);
    if (!guard.target || guard.target->model().self.pairs.empty()) return;
    const Vector7d middle = 0.5 * (arm_model_.chain.lower_limits() + arm_model_.chain.upper_limits());
    line_check.start(*guard.target, middle, middle);
    line_check.clear();
  }

  // One tick of the position loop on a plan to `target` that the guard checks. Near the box the velocity scale steps,
  // and a step plans again, so the check starts on the new plan. It also starts again when the gripper may go to an
  // opening that it does not read. Then the check goes on. The loop brakes at a point of
  // the plan past a floor, at a step down that the planner refuses, and on a brake from a later point past a floor
  // when a brake now does not pass a floor. `slowed_by` keeps the side of the last step down. It runs
  // on each tick, also on a tick that takes a new target.
  void step_the_plan_check_(LoopGuard& guard, TrajectoryGenerator& traj, PlanCheck& plan_check,
                            std::optional<std::string_view>& slowed_by, std::uint64_t goal, const Vector7d& target) {
    if (guard.box) {
      const VelocityStep step = velocity_step_near(*guard.box, traj, TrajectoryGenerator::NOMINAL_DT, guard.scratch,
                                                   guard.motion);
      if (step.slowest) slowed_by = step.slowest;
      const std::uint64_t plan = traj.plan_number();
      const bool planned = step.scale == traj.velocity_scale() || traj.set_velocity_scale(step.scale);
      if (traj.active() && traj.velocity_scale() < 1.0 && slowed_by) {
        std::lock_guard<std::mutex> lk(guard_mutex_);
        if (guards_version_.load() == guard.version) guard_counts_.count_slowed(*slowed_by);
      }
      if (!planned && step.slowest) {
        brake_before_a_floor_(*step.slowest, traj, guard.version, goal, target);
        return;
      }
      if (planned && traj.plan_number() != plan) {
        brake_at_a_pass_(plan_check.start(*guard.target, traj, guard.motion), guard, plan_check, traj, goal, target);
        return;
      }
    }
    if (traj.active() && !plan_check.covers(guard.motion)) {
      brake_at_a_pass_(plan_check.start(*guard.target, traj, guard.motion), guard, plan_check, traj, goal, target);
      return;
    }
    if (!plan_check.pending(traj)) return;
    brake_at_a_pass_(plan_check.step(*guard.target, traj), guard, plan_check, traj, goal, target);
  }

  // Brakes the position loop at a pass that the plan check found, when PlanCheck::brakes_at says so.
  void brake_at_a_pass_(const std::optional<PlanPass>& pass, const LoopGuard& guard, PlanCheck& plan_check,
                        TrajectoryGenerator& traj, std::uint64_t goal, const Vector7d& target) {
    if (pass && plan_check.brakes_at(*pass, *guard.target, traj))
      brake_before_a_floor_(pass->side, traj, guard.version, goal, target);
  }

  // One tick of the press limit of the position loop: the pace for the plan to `target`. A target that yields takes the
  // place of `target`, and the move `goal` ends BOUNDED there. A lift does neither. When the planner refuses the
  // target, the arm brakes to rest. Reads the rows of record_deepest_.
  double limit_the_press_(LoopGuard& guard, const franka::RobotState& st, PlanPressLimit& press_limit,
                          TrajectoryGenerator& traj, PlanCheck& plan_check, std::uint64_t goal, Vector7d& target) {
    const PressTick tick =
        press_limit.tick(*guard.depth, guard.rows.planes, Eigen::Map<const Vector7d>(st.q.data()), st.O_F_ext_hat_K,
                         *guard.position_press_cap, traj, guard.scratch, guard.measured);
    {
      std::lock_guard<std::mutex> lk(guard_mutex_);
      if (guards_version_.load() == guard.version) {
        if (tick.side) guard_counts_.record_press(*tick.side, tick.press);
        if (tick.slowed_by) guard_counts_.count_pressed(*tick.slowed_by);
      }
    }
    if (!tick.yielded) return tick.pace;
    if (!traj.set_target(*tick.yielded)) {
      brake_before_a_floor_(tick.yields_at, traj, guard.version, goal, target);
      return 1.0;
    }
    if (!tick.on_the_way) {
      end_the_move_short_(goal, target, *tick.yielded, tick.yields_at, guard.version);
      target = *tick.yielded;
    }
    brake_at_a_pass_(plan_check.start(*guard.target, traj, guard.motion), guard, plan_check, traj, goal, target);
    return 1.0;
  }

  // Brakes the position loop, whose plan to `target` takes a bounded part past its floor at `side`, or two links closer
  // than the clearance at SELF_COLLISION_KEY. The goal ends BOUNDED, and the committed target becomes the point where
  // the brake stops. A refused brake stops the loop with an error.
  void brake_before_a_floor_(std::string_view side, TrajectoryGenerator& traj, std::uint64_t version,
                             std::uint64_t goal, const Vector7d& target) {
    brake_before(traj, side);
    const std::array<double, 7> stop = traj.position_at(traj.duration());
    end_the_move_short_(goal, target, Eigen::Map<const Vector7d>(stop.data()), side, version);
  }

  // Keeps, per side, the deepest pass of a bounded part past its floor in the box of the bounds at the measured joints.
  void record_deepest_(LoopGuard& guard, const Vector7d& q) {
    if (!guard.depth) return;
    guard.depth->distances(q, guard.scratch, guard.rows, {}, guard.measured);
    std::lock_guard<std::mutex> lk(guard_mutex_);
    if (guards_version_.load() != guard.version) return;
    for (const sk::PlaneDistance& row : guard.rows.planes)
      guard_counts_.record_depth(row.side, row.floor - row.distance);
  }

  // The step of the reference from `ref` to `next`, times the speed scale of the box. It keeps its direction. Near a
  // floor the scale falls toward 0, so within BOX_HOLD_TOLERANCE of the target, which the clip checked, the reference
  // takes the target when the caps let `next` reach it.
  Vector7d slow_near_the_box_(LoopGuard& guard, const Vector7d& ref, const Vector7d& next, const Vector7d& target,
                              double dt) {
    if (!(dt > 0.0)) return next;
    const sk::Guard& box = *guard.box;
    const Vector7d step = next - ref;
    const sk::ScaleBound scale = box.speed_scale(ref, step, dt, guard.scratch, {}, guard.motion);
    if (!(scale.s < 1.0)) return next;
    {
      std::lock_guard<std::mutex> lk(guard_mutex_);
      const std::optional<std::string_view> side = side_of(box, scale);
      if (side && guards_version_.load() == guard.version) guard_counts_.count_slowed(*side);
    }
    const Vector7d slowed = ref + scale.s * (next - ref);
    return next == target && (target - slowed).cwiseAbs().maxCoeff() <= BOX_HOLD_TOLERANCE ? target : slowed;
  }

  // Takes the part that presses a pad past its side with more than the press cap out of the reference step from `ref`
  // to `next`, into guard.pressed. Returns whether a pad cuts the step. Reads the rows of record_deepest_.
  bool cap_the_press_(LoopGuard& guard, const Vector7d& q, const Vector7d& ref, const Vector7d& next,
                      const Matrix7d& Kp) {
    const std::vector<sk::PlaneDistance>& rows = guard.rows.planes;
    guard.pads_past.setZero(rows.size(), 7);
    for (std::size_t i = 0; i < rows.size(); ++i)
      if (rows[i].floor < 0.0 && rows[i].distance < 0.0) guard.pads_past.row(i) = rows[i].gradient.transpose();
    sk::cap_press_into(guard.pads_past, Kp, q, ref, next, guard.press_cap, guard.press_scratch, guard.pressed);
    std::lock_guard<std::mutex> lk(guard_mutex_);
    if (guards_version_.load() == guard.version) {
      for (std::size_t i = 0; i < rows.size(); ++i) guard_counts_.record_press(rows[i].side, guard.pressed.press(i));
      if (guard.pressed.contact) guard_counts_.count_pressed(rows[*guard.pressed.contact].side);
    }
    return guard.pressed.contact.has_value();
  }

  // How far inside its limits a joint stays, rad. A caller that gives no joint_limit_margin gets the whole range.
  double kept_margin_() const { return joint_limit_margin_.value_or(0.0); }

  // The reference after the slide of cap_the_press_ for the step from `ref` to `next`, on the way to `target`.
  Vector7d slide_at_the_cap_(LoopGuard& guard, const sk::RateLimiter& limiter, const TorqueGains& gains,
                             const franka::RobotState& st, const Vector7d& ref, const Vector7d& next,
                             const Vector7d& target, const Matrix7d& Kp, LineCheck& line_check, double dt) {
    if (passes_margin(arm_model_.chain, kept_margin_(), ref, guard.pressed.q))
      slide_inside_the_margin_(guard, ref, next, Kp);
    Vector7d slid = slide_within_limits_(guard, limiter, gains, st, ref, dt);
    // The slide leaves the line to the target, so the self pairs of the line from its end are not checked.
    if (!guard.target->model().self.pairs.empty()) {
      if (!line_check.clear_step(*guard.target, ref, slid)) slid = guard.pressed.on_line;
      line_check.start(*guard.target, slid, target);
    }
    return slid;
  }

  // The slide of cap_the_press_ for the step from `ref` to `next`, with each joint that it takes past the joint limit
  // margin held at `ref`. The other joints slide so that no pad goes deeper. Changes guard.pads_past.
  void slide_inside_the_margin_(LoopGuard& guard, const Vector7d& ref, Vector7d next, Matrix7d Kp) {
    constexpr double NO_PRESS = 1e-9;  // N
    const MarginRange range(arm_model_.chain, kept_margin_(), ref);
    const Vector7d on_line = guard.pressed.on_line;
    for (int pass = 0; pass < 7 && !range.holds(guard.pressed.q); ++pass) {
      for (int j = 0; j < 7; ++j) {
        if (guard.pressed.q(j) >= range.lowest(j) && guard.pressed.q(j) <= range.highest(j)) continue;
        next(j) = ref(j);
        guard.pads_past.col(j).setZero();
        Kp.row(j).setZero();
        Kp.col(j).setZero();
        Kp(j, j) = 1.0;
      }
      sk::cap_press_into(guard.pads_past, Kp, ref, ref, next, NO_PRESS, guard.press_scratch, guard.pressed);
    }
    guard.pressed.q = guard.pressed.q.cwiseMax(range.lowest).cwiseMin(range.highest);
    guard.pressed.on_line = on_line;
  }

  // The step from `ref` that cap_the_press_ gives, scaled to the limits that its new direction can pass: the joint
  // speed caps, the range brake, the tool point speed and the box. A scale keeps the press cap.
  Vector7d slide_within_limits_(LoopGuard& guard, const sk::RateLimiter& limiter, const TorqueGains& gains,
                                const franka::RobotState& st, const Vector7d& ref, double dt) {
    Vector7d step = guard.pressed.q - ref;
    step *= limiter.step_scale(ref, step, dt);
    if (gains.max_tool_point_speed) {
      const SpatialJacobian J_ref = flange_point_jacobian_at_(st, ref, gains.tool_point);
      step = limit_tool_point_speed(ref, ref + step, J_ref.topRows<3>(), *gains.max_tool_point_speed, dt) - ref;
    }
    return ref + guard.box->speed_scale(ref, step, dt, guard.scratch, {}, guard.motion).s * step;
  }

  // The joints that the control loop moves from: the torque loop's reference, or the position loop's last command.
  // With no loop, the joints that the next loop starts from.
  Vector7d reference_now_() {
    const auto [rs, software_ref] = read_state_snapshot_();
    if (software_ref) return *software_ref;
    if (std::holds_alternative<SoftwareImpedance>(control_mode_)) return Eigen::Map<const Vector7d>(rs.q.data());
    return Eigen::Map<const Vector7d>(rs.q_d.data());
  }

  // No move in flight, and every joint measured slower than SETTLE_VELOCITY_TOLERANCE, with a control loop or without.
  bool at_rest_() {
    {
      std::lock_guard<std::mutex> lk(goal_mutex_);
      if (goal_status_ == GoalStatus::IN_FLIGHT) return false;
    }
    const franka::RobotState rs = read_robot_state_();
    return Eigen::Map<const Vector7d>(rs.dq.data()).cwiseAbs().maxCoeff() < SETTLE_VELOCITY_TOLERANCE;
  }

  // A position loop starts after 20 readings in a row, at least 1 ms apart, find every joint slower than
  // MOTION_START_VELOCITY_TOLERANCE, in at most 1 s: one slow reading can come from an arm that still moves.
  static constexpr shared_kinematics::RestRule START_REST{MOTION_START_VELOCITY_TOLERANCE, 20, 0.001, 1.0};

  // Reads the arm into `reading` until the arm is at rest by START_REST. Returns nullopt then, or the abort reason:
  // after the timeout with the speeds read, or at a failed read, since the arm can still move.
  std::optional<std::string> wait_for_rest_(franka::RobotState& reading) {
    const auto started = std::chrono::steady_clock::now();
    bool first = true;
    shared_kinematics::RestWait wait;
    try {
      wait = shared_kinematics::wait_for_rest(
          START_REST,
          [&]() -> Eigen::VectorXd {
            if (!first) reading = read_robot_state_();
            first = false;
            return Eigen::Map<const Vector7d>(reading.dq.data());
          },
          [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(); },
          [](double s) { std::this_thread::sleep_for(std::chrono::duration<double>(s)); });
    } catch (const std::exception& e) {
      return std::string("a read of the arm failed while the position move waited for rest: ") + e.what();
    }
    if (wait.at_rest) return std::nullopt;
    std::ostringstream m;
    m << "the arm moves at " << wait.last << " rad/s; a position move starts only at rest, below "
      << START_REST.max_speed << " rad/s. In " << START_REST.timeout << " s of waiting, " << wait.readings
      << " readings found a top joint speed of " << wait.lowest << " to " << wait.highest << " rad/s; " << wait.slow
      << " were below " << START_REST.max_speed << " rad/s, at most " << wait.longest_run << " in a row";
    return m.str();
  }

  // Returns whether the running loop is stuck. A stuck loop's move is aborted, so the loop must brake
  // if it ever ticks again: the caller acts as if the move ended.
  bool end_stuck_loop_() {
    if (!loop_watch_.stopped_ticking()) return false;
    stop_requested_.store(true);
    has_target_.store(false);
    settle_current_goal_(GoalStatus::ABORTED, control_link_lost_);
    return true;
  }

  static ControlLoopWatch::Clock::duration control_link_timeout_(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0) {
      throw std::invalid_argument("control_link_timeout_s must be finite and strictly positive");
    }
    return std::chrono::duration_cast<ControlLoopWatch::Clock::duration>(std::chrono::duration<double>(seconds));
  }

  static void add_error_(State& st, const std::string& text) {
    st.error = 1;
    st.error_message += st.error_message.empty() ? text : "; " + text;
  }

  static std::string stale_state_message_() {
    std::ostringstream m;
    m << "no robot state for " << std::chrono::duration<double>(STALE_STATE_AFTER).count()
      << " s after a control tick: the robot ended the motion, and libfranka waits for its reason";
    return m.str();
  }

  static std::string control_link_lost_message_(double seconds) {
    std::ostringstream m;
    m << "no robot state for " << seconds << " s: the control loop is stuck in libfranka and the link to the robot is lost";
    return m.str();
  }

  // The cached robot state and the software reference copied under one lock, so a state() built from
  // them pairs q/dq/tau with the q_d of the same control tick.
  std::pair<franka::RobotState, std::optional<Vector7d>> read_state_snapshot_() {
    if (control_running_.load()) {
      std::lock_guard<std::mutex> lk(last_state_mutex_);
      if (last_state_) return {*last_state_, last_software_ref_};
    }
    return {robot_->readOnce(), std::nullopt};
  }

  // Declared before robot_, so a bad timeout, speed limit or share raises before the connection opens.
  ControlLoopWatch loop_watch_;
  const std::string control_link_lost_;
  // The maker's joint speed curve of the FR3 (shared_kinematics fr3.json); none checks no reference envelope.
  const std::optional<sk::JointSpeedLimits> joint_speed_limits_;
  // The share of the robot's joint speed curve that the torque loop reference keeps to.
  const double reference_share_;
  std::unique_ptr<franka::Robot> robot_;
  std::unique_ptr<franka::Model> model_;
  std::thread control_thread_;
  std::atomic<bool> control_thread_priority_refused_{false};
  std::atomic<bool> control_running_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> has_target_{false};

  // The move in flight. Assumes serialized callers; concurrent callers are not supported.
  std::mutex goal_mutex_;
  GoalStatus goal_status_ = GoalStatus::NONE;
  std::string goal_error_;
  // Why the control thread ended that move short; kNone when goal_error_ says it.
  LoopAbort goal_abort_ = LoopAbort::kNone;
  // Names the move `goal_status_` describes. Ids start at 1; 0 names no move.
  std::uint64_t goal_id_ = 0;
  // The guard shortened the target of that move.
  bool goal_bounded_ = false;

  std::mutex last_state_mutex_;
  // A tick copies into this storage, so the control thread allocates nothing to publish its state.
  std::optional<franka::RobotState> last_state_;
  // The software-impedance loop's reference, published so state() can report the tracked q_d; empty
  // whenever the torque loop is not running.
  std::optional<Vector7d> last_software_ref_;
  // What the range brake and the goal band of the torque loop did since the start of the Robot.
  struct ReferenceCounts {
    std::array<std::uint64_t, 7> braked_ticks{};
    std::array<std::uint64_t, 7> band_clamps{};
  };
  ReferenceCounts reference_counts_;

  const double relative_dynamics_factor_{1.0};
  // Read when a motion command starts the loop; the running loop never reads it — a software gains
  // change reaches the loop via new_gains_. Assumes serialized callers.
  ControlMode control_mode_;
  std::mutex target_mutex_;
  Vector7d target_q_ = Vector7d::Zero();
  // The reference that the guard checked the move to `target_q_` from; empty with no guard.
  std::optional<Vector7d> target_from_;
  // The move `target_q_` belongs to, handed to the loop in the same critical section as the target;
  // 0 for a streamed target, which has none.
  std::uint64_t target_goal_id_ = 0;
  // The deadline the pending target was commanded with, in seconds; taken by the loop with it.
  double target_deadline_s_ = 0.0;
  // Clip each joint target at the self-collision floor as well as at the box.
  const bool clip_joint_targets_self_collision_;
  // How far inside its limits a slide along a side keeps each joint, rad.
  // None: the caller says nothing of its joint range, so the torque loop stops at the press cap and does not slide.
  const std::optional<double> joint_limit_margin_;
  // The arm that the guards check: the model given at the start, or fr3_arm_model().
  const sk::ArmModel arm_model_;
  // What the caller reports of the gripper, for the hulls of arm_model_ that move with it.
  LastGripperReport gripper_;
  // The guard: the workspace bounds, its core guards, what it did, and the target it let through. Written only at
  // rest or by the caller of set_target_joints.
  std::mutex guard_mutex_;
  std::optional<WorkspaceBounds> workspace_bounds_;
  LoopGuards guards_;
  // Counts the changes of guards_, so a control loop takes a new box guard without a lock on each tick.
  std::atomic<std::uint64_t> guards_version_{1};
  GuardCounts guard_counts_;
  std::optional<Vector7d> committed_target_;
  // A gains-only SoftwareImpedance change, picked up by the running torque loop mid-session.
  SoftwareImpedance new_gains_;
  // The reference limiter of new_gains_, which the loop swaps with its own.
  std::unique_ptr<const sk::RateLimiter> new_reference_limiter_;
  std::atomic<bool> has_new_gains_{false};
  // The joint speed curve whose share the torque loop reference keeps to: joint_speed_limits_ until the check, then the
  // curve the check passed, the robot's own where it reports one.
  std::optional<sk::JointSpeedLimits> reference_curve_ = joint_speed_limits_;
  bool reference_envelope_checked_ = false;
  bool warned_of_no_joint_speed_limits_ = false;

  // Checks the reference envelope once per Robot, with no control loop running. The curve is the robot's own where it
  // reports one; else the header curve of the linked libfranka, on the numbers of joint_speed_limits_.
  void check_reference_envelope_() {
    if (!joint_speed_limits_ || reference_envelope_checked_) return;
    const Eigen::VectorXd& lower = arm_model_.chain.lower_limits();
    const Eigen::VectorXd& upper = arm_model_.chain.upper_limits();
    if (std::optional<sk::JointSpeedLimits> robot = robot_speed_limits(*robot_)) {
      const auto curve = [&robot](const Eigen::VectorXd& q, Eigen::VectorXd& down, Eigen::VectorXd& up) {
        sk::speed_limits_at(*robot, q, down, up);
      };
      checked_reference_envelope(*robot, lower, upper, curve, reference_share_);
      reference_curve_ = std::move(robot);
    } else {
      checked_reference_envelope(*joint_speed_limits_, lower, upper, header_speed_curve, reference_share_);
    }
    reference_envelope_checked_ = true;
  }

  // The limits of the torque loop reference of `mode`: share of reference_curve_. With no joint_speed_limits, the speed
  // cap alone on the joint range.
  sk::RateLimits reference_limits_(const SoftwareImpedance& mode) const {
    const Eigen::VectorXd speed = Eigen::Map<const Vector7d>(mode.max_reference_speed.data());
    const sk::RateLimits base =
        reference_base(speed, arm_model_.chain.lower_limits(), arm_model_.chain.upper_limits());
    return reference_curve_ ? sk::within_share(base, *reference_curve_, reference_share_) : base;
  }

  // Hands the torque loop the gains of `mode` and its reference limiter, built here. The limiter that leaves the slot
  // is freed here too, after the lock.
  void install_reference_limiter_(const SoftwareImpedance& mode) {
    auto limiter = std::make_unique<const sk::RateLimiter>(reference_limits_(mode));
    std::lock_guard<std::mutex> lk(target_mutex_);
    new_gains_ = mode;
    new_reference_limiter_.swap(limiter);
    has_new_gains_.store(true);
  }

  // The unconditional half of set_control_mode; the constructor uses it to force-apply the initial mode.
  void apply_control_mode_(const ControlMode& mode) {
    // A software→software change is absorbed by the running torque loop (the rate limiter and lowpass
    // smooth the gain step, as with reference steps); every other change needs the backend torn down.
    const bool gains_handoff = std::holds_alternative<SoftwareImpedance>(mode) &&
                               std::holds_alternative<SoftwareImpedance>(control_mode_);
    if (!gains_handoff) stop_control_loop_();
    if (std::holds_alternative<SoftwareImpedance>(mode)) {
      check_reference_envelope_();
      if (!joint_speed_limits_ && !std::exchange(warned_of_no_joint_speed_limits_, true))
        std::cerr << "SoftwareImpedance with no joint_speed_limits: the torque loop reference has no joint range "
                     "brake. A later positronic-franka release refuses this mode without them."
                  << std::endl;
    }
    control_mode_ = mode;
    if (const auto* internal = std::get_if<InternalImpedance>(&control_mode_)) {
      robot_->setJointImpedance(internal->k_theta);
    } else {
      install_reference_limiter_(std::get<SoftwareImpedance>(control_mode_));
    }
  }

  // Raises when the loop is stuck in libfranka: nothing can end that call, so the thread stays, and
  // stop_requested_ stays set so that the loop stops if it ever ticks again.
  void stop_control_loop_() {
    stop_requested_.store(true);
    if (control_thread_.joinable()) {
      if (loop_watch_.wait_for_exit() == LoopEnd::STOPPED_TICKING) {
        settle_current_goal_(GoalStatus::ABORTED, control_link_lost_);
        throw std::runtime_error("cannot stop the control loop: " + control_link_lost_);
      }
      control_thread_.join();
    }
    control_running_.store(false);
    has_target_.store(false);
    // A teardown ends the move wherever the arm got to, so ABORTED. Normally the loop's own
    // `finish_control_thread_` has already settled it with a better reason and this is ignored;
    // it stands for the paths where nothing else settles the goal.
    settle_current_goal_(GoalStatus::ABORTED, "the control loop was stopped before the joint target was reached");
    stop_requested_.store(false);
  }
};

}  // namespace positronic_franka
