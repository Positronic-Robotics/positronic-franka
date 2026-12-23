#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>
#include <pybind11/operators.h>

#include "arm_model_from.hpp"
#include "joint_speed_limits_from.hpp"
#include "robot.hpp"

namespace py = pybind11;
namespace sk = shared_kinematics;

// For a call that waits for an answer of the control box: libfranka sets no deadline on that wait, so the call holds
// no GIL while it runs, and the other Python threads run on.
using releases_gil = py::call_guard<py::gil_scoped_release>;

PYBIND11_MODULE(_franka, m) {
  m.doc() = "Franka robot driver";

  // Not a RuntimeError, which a caller can take for a lost connection.
  py::register_exception<positronic_franka::ReferenceEnvelopeError>(m, "ReferenceEnvelopeError", PyExc_Exception);

  py::enum_<franka::RealtimeConfig>(m, "RealtimeConfig")
      .value("Enforce", franka::RealtimeConfig::kEnforce)
      .value("Ignore", franka::RealtimeConfig::kIgnore)
      .export_values();

  py::enum_<franka::RobotMode>(m, "RobotMode", "The mode of the arm, as libfranka reads it")
      .value("Other", franka::RobotMode::kOther)
      .value("Idle", franka::RobotMode::kIdle)
      .value("Move", franka::RobotMode::kMove)
      .value("Guiding", franka::RobotMode::kGuiding)
      .value("Reflex", franka::RobotMode::kReflex, "A reflex stopped the arm. It refuses every move until a recovery")
      .value("UserStopped", franka::RobotMode::kUserStopped)
      .value("AutomaticErrorRecovery", franka::RobotMode::kAutomaticErrorRecovery);

  py::class_<positronic_franka::InternalImpedance>(m, "InternalImpedance",
      "Robot's built-in joint impedance controller fed by Ruckig-shaped joint position references. "
      "k_theta is the joint stiffness (7,), strictly positive, default factory-stiff; damping is "
      "managed internally.")
      .def(py::init<const std::array<double, 7>&>(),
           py::arg("k_theta") = positronic_franka::InternalImpedance{}.k_theta)
      .def_readonly("k_theta", &positronic_franka::InternalImpedance::k_theta)
      .def(py::self == py::self);

  py::class_<positronic_franka::SoftwareImpedance>(m, "SoftwareImpedance",
      "Software impedance law on the torque interface (polymetis HybridJointImpedanceControl): "
      "tau = (J^T Kx J + Kq)(q_d - q) - (J^T Kxd J + Kqd) dq + coriolis. The reference q_d moves to "
      "each target and the law pulls the arm in. Default gains are polymetis'. Otherwise "
      "all four are passed together, and each half (joint kq/kqd, Cartesian kx/kxd) is either all "
      "zero — disabled — or strictly positive, with at least one half active. "
      "max_spring_torque_rate (7,), Nm/s, caps how fast a jump of the spring term (J^T Kx J + Kq)(q_d - q) "
      "comes in per joint: a jump of q_d, such as a stop that sets q_d = q, and a change of the stiffness. "
      "The motion of the arm and a move of q_d within max_reference_speed change the spring torque in "
      "full; damping and coriolis are not capped. Finite and strictly positive. Values at or above "
      "libfranka's own 1000 Nm/s torque rate limit have no practical effect. "
      "max_reference_speed (7,), rad/s, is the speed at which q_d moves to a new target, in a straight "
      "line in joint space with all joints arriving together, so a large target jump is a slow move at "
      "any command rate. Finite and strictly positive. "
      "stiffness_point (3,), m, is the point the Cartesian terms act at, in flange axes from the flange "
      "origin. The default is the flange, where the default gains are tuned. Finite. "
      "max_tool_point_speed, m/s, is the most speed at which q_d moves tool_point: a step of q_d that "
      "would move it faster is shortened along the same joint-space line. None, the default, caps "
      "nothing. Finite and strictly positive. "
      "tool_point (3,), m, is that point, in flange axes from the flange origin. The default is the "
      "flange. Finite.")
      .def(py::init<const std::array<double, 7>&, const std::array<double, 7>&, const std::array<double, 3>&,
                    const std::optional<double>&, const std::array<double, 3>&>(),
           py::kw_only(), py::arg("max_spring_torque_rate") = positronic_franka::DEFAULT_MAX_SPRING_TORQUE_RATE,
           py::arg("max_reference_speed") = positronic_franka::DEFAULT_MAX_REFERENCE_SPEED,
           py::arg("stiffness_point") = positronic_franka::DEFAULT_STIFFNESS_POINT,
           py::arg("max_tool_point_speed") = py::none(),
           py::arg("tool_point") = positronic_franka::DEFAULT_TOOL_POINT)
      .def(py::init<const std::array<double, 7>&, const std::array<double, 7>&,
                    const std::array<double, 6>&, const std::array<double, 6>&,
                    const std::array<double, 7>&, const std::array<double, 7>&, const std::array<double, 3>&,
                    const std::optional<double>&, const std::array<double, 3>&>(),
           py::arg("kq"), py::arg("kqd"), py::arg("kx"), py::arg("kxd"), py::kw_only(),
           py::arg("max_spring_torque_rate") = positronic_franka::DEFAULT_MAX_SPRING_TORQUE_RATE,
           py::arg("max_reference_speed") = positronic_franka::DEFAULT_MAX_REFERENCE_SPEED,
           py::arg("stiffness_point") = positronic_franka::DEFAULT_STIFFNESS_POINT,
           py::arg("max_tool_point_speed") = py::none(),
           py::arg("tool_point") = positronic_franka::DEFAULT_TOOL_POINT)
      .def_readonly("kq", &positronic_franka::SoftwareImpedance::kq)
      .def_readonly("kqd", &positronic_franka::SoftwareImpedance::kqd)
      .def_readonly("kx", &positronic_franka::SoftwareImpedance::kx)
      .def_readonly("kxd", &positronic_franka::SoftwareImpedance::kxd)
      .def_readonly("max_spring_torque_rate", &positronic_franka::SoftwareImpedance::max_spring_torque_rate)
      .def_readonly("max_reference_speed", &positronic_franka::SoftwareImpedance::max_reference_speed)
      .def_readonly("stiffness_point", &positronic_franka::SoftwareImpedance::stiffness_point)
      .def_readonly("max_tool_point_speed", &positronic_franka::SoftwareImpedance::max_tool_point_speed)
      .def_readonly("tool_point", &positronic_franka::SoftwareImpedance::tool_point)
      .def(py::self == py::self);

  // module_local: the shared_kinematics module binds the same core types.
  py::enum_<positronic_franka::SideKind>(m, "SideKind", py::module_local(),
                                         "What a side of the workspace box stands for")
      .value("SURFACE", positronic_franka::SideKind::kSurface,
             "A real desk or wall, whose calibration touches pass a residual check")
      .value("VIRTUAL", positronic_franka::SideKind::kVirtual, "A line that an operator chose");

  py::class_<positronic_franka::Side>(m, "Side", py::module_local(),
      "One plane of the workspace box, in the rig frame. A point x is inside the side when n . x + d >= 0. "
      "n (3,) is of unit length and points to the inside. pad_allowance and rigid_allowance, m, are how far past "
      "the side a finger pad and a rigid part may go; a negative value is a margin that the part keeps inside the "
      "side")
      .def(py::init([](std::string name, positronic_franka::SideKind kind, const Eigen::Vector3d& n, double d,
                       double pad_allowance, double rigid_allowance) {
             return positronic_franka::Side{std::move(name), kind, n, d, pad_allowance, rigid_allowance};
           }),
           py::arg("name"), py::arg("kind"), py::arg("n"), py::arg("d"), py::kw_only(), py::arg("pad_allowance"),
           py::arg("rigid_allowance"))
      .def_readonly("name", &positronic_franka::Side::name)
      .def_readonly("kind", &positronic_franka::Side::kind)
      .def_readonly("n", &positronic_franka::Side::n)
      .def_readonly("d", &positronic_franka::Side::d)
      .def_readonly("pad_allowance", &positronic_franka::Side::pad_allowance)
      .def_readonly("rigid_allowance", &positronic_franka::Side::rigid_allowance);

  py::class_<positronic_franka::WorkspaceBounds>(m, "WorkspaceBounds",
      "The sides of the workspace box, base_pose (4x4), the arm base in the rig frame, and touch_speed, m/s, the "
      "most speed at which a pad meets a side it may pass. The torque loop lets a pad past a side by the pad "
      "allowance. The position loop does so only with position_press_cap; with None, the default, each pad stops at "
      "each side there. Raises ValueError for no side, a side without a name or named "
      "'self', two sides of one name, a normal not of unit length, a number that is not finite, a base_pose that "
      "is not a rigid transform, or a touch_speed or a press cap that is not more than 0. press_cap, N, is the most "
      "force with which the torque loop presses a pad past a side. position_press_cap, N, is that force in the "
      "position loop, from 25 mm over the side down: a target that would press harder yields, and its move ends "
      "BOUNDED. A pad lower than 10 mm over the side goes down only with a force reading")
      .def(py::init<std::vector<positronic_franka::Side>, const Eigen::Matrix4d&, double, double,
                    std::optional<double>>(),
           py::arg("sides"), py::arg("base_pose") = Eigen::Matrix4d::Identity().eval(), py::kw_only(),
           py::arg("touch_speed") = shared_kinematics::GuardParams{}.touch_speed,
           py::arg("press_cap") = positronic_franka::DEFAULT_PRESS_CAP, py::arg("position_press_cap") = py::none())
      .def_property_readonly("sides", &positronic_franka::WorkspaceBounds::sides, "The sides, in the order of names")
      .def_property_readonly("base_pose", &positronic_franka::WorkspaceBounds::base_pose)
      .def_property_readonly("touch_speed", &positronic_franka::WorkspaceBounds::touch_speed)
      .def_property_readonly("press_cap", &positronic_franka::WorkspaceBounds::press_cap)
      .def_property_readonly("position_press_cap", &positronic_franka::WorkspaceBounds::position_press_cap)
      .def_property_readonly("hash", &positronic_franka::WorkspaceBounds::hash,
                             "16 hex digits that change with any name, kind or number of the box");

  py::enum_<positronic_franka::GoalStatus>(m, "GoalStatus",
      "The joint move in flight. Every set_target_joints starts one; a newer target replaces an "
      "older one, and only the move in flight has a status")
      .value("NONE", positronic_franka::GoalStatus::NONE, "No move has been commanded yet")
      .value("IN_FLIGHT", positronic_franka::GoalStatus::IN_FLIGHT, "Commanded, not finished")
      .value("REACHED", positronic_franka::GoalStatus::REACHED,
             "The arm settled at the target — within tolerance and no longer moving")
      .value("ABORTED", positronic_franka::GoalStatus::ABORTED,
             "Stopped short — reflex, rejected plan, lost connection, expired deadline; see "
             "Goal.reason. The arm may still be braking when this appears")
      .value("BOUNDED", positronic_franka::GoalStatus::BOUNDED,
             "The arm settled at the committed target (State.committed_target), which the guard shortened from "
             "the commanded target, or which the IK held at a side short of the commanded pose; State.bindings names "
             "where");

  py::class_<positronic_franka::Goal>(m, "Goal")
      // Constructible so tests can stand one in; only the driver produces a real one.
      .def(py::init([](positronic_franka::GoalStatus status, std::string reason) {
             return positronic_franka::Goal{status, std::move(reason)};
           }),
           py::arg("status") = positronic_franka::GoalStatus::NONE, py::arg("reason") = "")
      .def_readonly("status", &positronic_franka::Goal::status)
      .def_readonly("reason", &positronic_franka::Goal::reason,
                    "Why the move stopped short, in libfranka's own words where it had any; empty "
                    "unless ABORTED")
      .def("__repr__", [](const positronic_franka::Goal& g) {
        const std::string status = py::str(py::cast(g.status));
        return g.reason.empty() ? "<Goal " + status + ">" : "<Goal " + status + ": " + g.reason + ">";
      });

  py::class_<positronic_franka::State>(m, "State")
      .def_property_readonly(
          "q",
          [](const positronic_franka::State& s) { return s.q; },
          "Measured joint positions (7,) as numpy array")
      .def_property_readonly(
          "dq",
          [](const positronic_franka::State& s) { return s.dq; },
          "Measured joint velocities (7,) as numpy array")
      .def_property_readonly(
          "q_d",
          [](const positronic_franka::State& s) { return s.q_d; },
          "Last commanded joint positions (7,) — the reference the internal controller tracks")
      .def_property_readonly(
          "tau_J",
          [](const positronic_franka::State& s) { return s.tau_J; },
          "Measured link-side joint torques (7,) as numpy array")
      .def_property_readonly(
          "tau_J_d",
          [](const positronic_franka::State& s) { return s.tau_J_d; },
          "Last commanded joint torques (7,) after rate limiting/filtering, without gravity")
      .def_property_readonly(
          "flange_pose",
          [](const positronic_franka::State& s) { return s.flange_pose; },
          "Flange pose O_T_F in robot frame as (tx,ty,tz,qw,qx,qy,qz); the end-effector frame F_T_EE "
          "that Desk sets does not move it")
      .def_property_readonly(
          "time",
          [](const positronic_franka::State& s) { return s.time; },
          "Robot controller time since start, seconds")
      .def_property_readonly(
          "error",
          [](const positronic_franka::State& s) { return s.error; },
          "1 if the robot reports an error flag, if the running control loop has had no robot state for 100 ms "
          "after a tick (the robot ended the motion, and q, dq and the pose are of that last tick), or if the "
          "control loop gets no robot state any more; else 0")
      .def_property_readonly(
          "error_message",
          [](const positronic_franka::State& s) { return s.error_message; },
          "String representation of current error flags, e.g. '[cartesian_reflex]', the missing robot state, and "
          "the lost control link")
      .def_property_readonly(
          "robot_mode",
          [](const positronic_franka::State& s) { return s.robot_mode; },
          "The mode of the arm (RobotMode). Reflex can hold with error 0")
      .def_property_readonly(
          "ee_wrench",
          [](const positronic_franka::State& s) { return s.end_effector_wrench; },
          "External wrench on stiffness frame (Fx,Fy,Fz,Mx,My,Mz)")
      .def_property_readonly(
          "bounds_enabled",
          [](const positronic_franka::State& s) { return s.bounds_hash.has_value(); },
          "True when workspace bounds are set")
      .def_property_readonly(
          "bounds_hash",
          [](const positronic_franka::State& s) { return s.bounds_hash; },
          "The hash of the workspace bounds in force, or None")
      .def_property_readonly(
          "bindings",
          [](const positronic_franka::State& s) { return s.guard.bindings; },
          "Per side, and 'self' for the self pairs: how many targets the box, or the arm itself, kept the arm short "
          "of, since the last set_workspace_bounds or the start of the Robot. A target counts once at a side, whether "
          "the IK (the held_by of set_target_joints), the clip of the target or a brake held it there. Each "
          "set_target_joints call is a target, also with the joints of the last one")
      .def_property_readonly(
          "slowed_ticks",
          [](const positronic_franka::State& s) { return s.guard.slowed_ticks; },
          "Per side: how many control-loop ticks that side slowed, since the last set_workspace_bounds or the "
          "start of the Robot. The torque loop counts the side that slowed the reference most; the position loop "
          "counts the side of its last step down while its velocity scale is below 1")
      .def_property_readonly(
          "deepest",
          [](const positronic_franka::State& s) { return s.guard.deepest; },
          "Per side: the deepest that a bounded point went past its floor, from the measured joints, m, since the "
          "last set_workspace_bounds or the start of the Robot. A pad counts only past the pad allowance of its side, "
          "in both control loops. A side that no point passed has no entry")
      .def_property_readonly(
          "pressed_ticks",
          [](const positronic_franka::State& s) { return s.guard.pressed_ticks; },
          "Per side: how many ticks the press cap held the reference back from a pad past that side, or, in the "
          "position loop with a position_press_cap, slowed a pad under 25 mm over that side, since the last set_workspace_bounds or the start of the Robot")
      .def_property_readonly(
          "peak_press",
          [](const positronic_franka::State& s) { return s.guard.peak_press; },
          "Per side: the most force, N, with which the loop pressed a pad past that side, or, in the position loop "
          "with a position_press_cap, under 25 mm over that side, as the spring of the law or the joint stiffness "
          "gives it, since the last set_workspace_bounds or the start of the Robot")
      .def_property_readonly(
          "committed_target",
          [](const positronic_franka::State& s) { return s.committed_target; },
          "The target (7,) of the last joint move after the guard, or where a brake before a side stops it. None "
          "before the first move")
      .def_property_readonly(
          "reference_braked_ticks",
          [](const positronic_franka::State& s) { return s.reference_braked_ticks; },
          "Per joint (7,): how many torque-loop ticks the joint range brake slowed the reference, since the start of "
          "the Robot")
      .def_property_readonly(
          "reference_band_clamps",
          [](const positronic_franka::State& s) { return s.reference_band_clamps; },
          "Per joint (7,): how many targets the torque loop clamped to the goal range, since the start of the Robot. "
          "The goal range is the joint range less a band at each limit where the range brake stops the reference; "
          "such a move ends BOUNDED at the clamped target");

  py::class_<positronic_franka::PoseIkAnswer>(m, "PoseIkAnswer")
      // Constructible so tests can stand one in; only Robot.solve_pose gives a real one.
      .def(py::init([](const positronic_franka::Vector7d& q, std::set<std::string> held_by) {
             return positronic_franka::PoseIkAnswer{q, std::move(held_by)};
           }),
           py::arg("q"), py::arg("held_by") = std::set<std::string>{})
      .def_property_readonly(
          "q", [](const positronic_franka::PoseIkAnswer& a) { return a.q; }, "The joints (7,)")
      .def_readonly("held_by", &positronic_franka::PoseIkAnswer::held_by,
                    "What keeps the flange more than 1 mm, with 1 m per rad, short of the pose: sides of the box, and "
                    "'self' for the self pairs. A pose out of reach, or at a joint limit, names none");

  py::class_<positronic_franka::Robot>(m, "Robot",
                                      "A connection to one arm. The constructor, set_control_mode, "
                                      "set_collision_behavior, set_load, stop, recover_from_errors and get_robot_model "
                                      "wait for an answer of the control box and release the GIL while they wait. "
                                      "set_target_joints releases the GIL while it waits for the arm to come to rest. "
                                      "Call one Robot from one thread at a time")
      .def(py::init([](const std::string& ip, franka::RealtimeConfig realtime_config, double relative_dynamics_factor,
                       const positronic_franka::ControlMode& control_mode, double control_link_timeout_s,
                       std::optional<positronic_franka::WorkspaceBounds> workspace_bounds,
                       bool clip_joint_targets_self_collision, const py::object& arm_model,
                       const py::object& joint_speed_limits, double reference_share,
                       std::optional<double> joint_limit_margin) {
             std::optional<sk::ArmModel> model;
             if (!arm_model.is_none()) model = positronic_franka::arm_model_from(arm_model);
             std::optional<sk::JointSpeedLimits> speed_limits;
             if (!joint_speed_limits.is_none())
               speed_limits = positronic_franka::joint_speed_limits_from(joint_speed_limits);
             py::gil_scoped_release release;
             return std::make_unique<positronic_franka::Robot>(
                 ip, realtime_config, relative_dynamics_factor, control_mode, control_link_timeout_s,
                 std::move(workspace_bounds), clip_joint_targets_self_collision, std::move(model),
                 std::move(speed_limits), reference_share, joint_limit_margin);
           }),
           py::arg("ip"),
           py::arg("realtime_config") = positronic_franka::DEFAULT_REALTIME_CONFIG,
           py::arg("relative_dynamics_factor") = positronic_franka::DEFAULT_RELATIVE_DYNAMICS_FACTOR,
           py::arg("control_mode") = positronic_franka::DEFAULT_CONTROL_MODE,
           py::arg("control_link_timeout_s") = positronic_franka::DEFAULT_CONTROL_LINK_TIMEOUT_S,
           py::arg("workspace_bounds") = py::none(),
           py::arg("clip_joint_targets_self_collision") = false, py::arg("arm_model") = py::none(),
           py::arg("joint_speed_limits") = py::none(),
           py::arg("reference_share") = positronic_franka::MAX_REFERENCE_SHARE,
           py::arg("joint_limit_margin") = py::none(),
           "control_link_timeout_s: a running control loop with no robot state for this long, in seconds, is "
           "stuck: state() reports an error, goal() aborts the move, and a stop raises RuntimeError. Default 10 s. "
           "workspace_bounds: the WorkspaceBounds at the start, or None, the default, for no bounds. Bounds need "
           "arm_model. arm_model: a shared_kinematics.ArmModel of this FR3 with its gripper (shared_kinematics."
           "load_arm). Its base pose gives way to the base_pose of the bounds. None, the default, is the FR3 with its "
           "self-collision model and no bounded part. "
           "clip_joint_targets_self_collision: stop each joint move of set_target_joints before two arm links come "
           "closer than 0.09 m, or closer than at the start of the move when that is less, as "
           "inverse_kinematics_with_limits does; such a move ends BOUNDED. False, the default, checks no self pair "
           "on a joint target. With bounds, set_target_joints stops each joint move at the sides of the box too. "
           "joint_speed_limits: the maker's FR3 joint speed curve, a shared_kinematics.JointSpeedLimits "
           "(shared_kinematics.arm_table('fr3').joint_speed.limits()). The first SoftwareImpedance mode checks once "
           "that a reference at reference_share of the robot's curve fits that curve: the curve the robot reports "
           "with libfranka 0.21, else the curve of the libfranka header on these numbers. The torque loop then moves "
           "its reference toward a joint limit at most at reference_share of that curve, and clamps a target to the "
           "goal range. None, the default, checks nothing, and the torque loop reference has no range brake: it "
           "clamps a target to the joint range, and warns once. A later release refuses SoftwareImpedance with no "
           "joint_speed_limits. reference_share: above 0 and at most 0.8, the default. "
           "joint_limit_margin: a joint target that slides along a side of the box keeps each joint this far, rad, "
           "inside its limits, or where the move starts when that is past the margin. The target itself is not cut "
           "at the margin. The moves of the press caps keep the margin too, but a press of the position loop that "
           "comes off in no other way takes a joint past it. 0 lets a slide go to the limits. With None, the "
           "default, a joint target slides to the limits too, but at the press cap of a side the SoftwareImpedance "
           "torque loop stops the arm and does not slide it")
      .def("set_workspace_bounds", &positronic_franka::Robot::set_workspace_bounds, py::arg("bounds"),
           "Set the WorkspaceBounds, or None for no bounds, and start a new guard report in the state. Only at "
           "rest: raises RuntimeError while a move is in flight or the arm moves")
      .def("set_gripper_opening", &positronic_franka::Robot::set_gripper_opening, py::arg("measured"),
           py::arg("commanded"),
           "Report that the gripper is at opening measured and moves to commanded, 0 (closed) to 1 (open). The guard "
           "then holds the finger hulls of arm_model at the sides on each opening of that move. A report holds for "
           "0.25 s. With no report in force, the guard holds the fingers at every opening. Raises ValueError for a "
           "value outside 0 to 1")
      .def_property_readonly("workspace_bounds", &positronic_franka::Robot::workspace_bounds,
                             "The WorkspaceBounds in force, or None")
      .def("set_control_mode", &positronic_franka::Robot::set_control_mode, releases_gil(),
           py::arg("mode"),
           "Apply a control mode (InternalImpedance | SoftwareImpedance): an equal mode is a no-op; a "
           "gains-only SoftwareImpedance change reaches the running torque loop without interrupting "
           "motion; any other change stops the control loop and the next motion command starts the "
           "matching one. A stop of the torque loop holds the arm until it is at rest, for at most 3 s. "
           "Raises RuntimeError when it must stop a loop that gets no robot state any more. Raises "
           "ReferenceEnvelopeError, with the mode in force unchanged, when the torque loop reference does not fit the "
           "joint speed curve of the robot (see joint_speed_limits)")
      .def_property_readonly("control_mode", &positronic_franka::Robot::control_mode,
                             "Active control mode (InternalImpedance | SoftwareImpedance)")
      .def("state", &positronic_franka::Robot::state,
           "State snapshot from one control tick: measured q/dq/tau_J, tracked reference q_d, commanded "
           "tau_J_d, flange pose, time, errors, mode, wrench")
      .def(
          "forward_kinematics",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& q) {
            return r.forward_kinematics(q);
          },
          py::arg("q"),
          "FK from joint vector (7,) to the flange pose (tx,ty,tz,qw,qx,qy,qz) in base frame")
      .def(
          "zero_jacobian",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& q,
             const std::array<double, 3>& stiffness_point) {
            return r.zero_jacobian(q, stiffness_point);
          },
          py::arg("q"), py::arg("stiffness_point") = positronic_franka::DEFAULT_STIFFNESS_POINT,
          "Zero Jacobian (6x7) at joint values q of stiffness_point (3,), in flange axes from the flange origin — "
          "the J the SoftwareImpedance law with that stiffness_point uses")
      .def(
          "coriolis",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& q,
             const positronic_franka::Vector7d& dq) { return r.coriolis(q, dq); },
          py::arg("q"), py::arg("dq"),
          "Coriolis torques (7,) at explicit q, dq with the robot's current load configuration")
      .def(
          "inverse_kinematics",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& flange_pose_wxyz) {
            return r.inverse_kinematics(flange_pose_wxyz);
          },
          py::arg("flange_pose_wxyz"),
          "IK to the flange pose (tx,ty,tz,qw,qx,qy,qz) in base frame; returns q (7,)")
      .def(
          "inverse_kinematics",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& flange_pose_wxyz,
             const positronic_franka::Vector7d& q0) {
            return r.inverse_kinematics_q0(flange_pose_wxyz, q0);
          },
          py::arg("flange_pose_wxyz"), py::arg("q0"),
          "IK to the flange pose with initial guess q0; returns q (7,)")
      .def(
          "inverse_kinematics_with_limits",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& flange_pose_wxyz) {
            return r.inverse_kinematics_with_limits(flange_pose_wxyz);
          },
          py::arg("flange_pose_wxyz"),
          "IK for a live command to the flange pose (tx,ty,tz,qw,qx,qy,qz), from the measured joints, within "
          "the FR3 joint limits, with each joint at most 0.5 rad from the measured joints. Along the move the arm "
          "links stay 0.09 m apart, or as far apart as at the measured joints when that is less, to within "
          "1 mm; returns q (7,)")
      .def(
          "inverse_kinematics_with_limits",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& flange_pose_wxyz,
             const positronic_franka::Vector7d& q0, double max_step) {
            return r.inverse_kinematics_with_limits(flange_pose_wxyz, q0, max_step);
          },
          py::arg("flange_pose_wxyz"), py::arg("q0"),
          py::arg("max_step") = positronic_franka::IK_MAX_JOINT_STEP,
          "IK to the flange pose from joints q0 with each joint at most max_step (rad) from q0, within the "
          "FR3 joint limits. Along the move from q0 (from its nearest point within the limits when q0 is outside "
          "them) the arm links stay 0.09 m apart, or as far apart as at its start when that is less, to within "
          "1 mm; returns q (7,)")
      .def(
          "solve_pose",
          [](positronic_franka::Robot& r, const positronic_franka::Vector7d& flange_pose_wxyz) {
            return r.solve_pose(flange_pose_wxyz);
          },
          py::arg("flange_pose_wxyz"),
          "inverse_kinematics_with_limits(flange_pose_wxyz) with what holds the answer short of the pose: "
          "PoseIkAnswer(q, held_by). Give both to set_target_joints")
      .def("set_target_joints", &positronic_franka::Robot::set_target_joints, releases_gil(),
           py::arg("q_target"), py::arg("deadline_s") = positronic_franka::DEFAULT_MOVE_DEADLINE_S,
           py::arg("held_by") = std::set<std::string>{},
           "Command a joint move to target (7,); poll goal() for the outcome. The guard "
           "can shorten the target: state().committed_target is the target that the arm moves to. "
           "deadline_s bounds the move: "
           "the goal ABORTS if the arm has not settled by then; pass your own where reach, gains or "
           "payload make the default wrong. held_by names what holds q_target short of a commanded pose, as "
           "solve_pose gives it: State.bindings counts it, and with a side in it the move ends BOUNDED. A name that is "
           "neither a side of the bounds nor 'self' raises ValueError. Under InternalImpedance a move that "
           "starts a stopped position loop first waits for the arm to come to rest: 20 readings in a row with every joint slower than "
           "0.005 rad/s. It waits at most 1 s, with no move in flight and the GIL released; after that the goal "
           "ABORTS with the speeds that it read. A read that fails during the wait ABORTS the goal with the "
           "failure. Every other call returns at once, so a move in flight never "
           "keeps the caller from clearing robot errors")
      .def("goal", &positronic_franka::Robot::goal,
           "How the move in flight is going, without blocking: Goal(status, reason)")
      .def("reference_travel_s", &positronic_franka::Robot::reference_travel_s, py::arg("q_from"), py::arg("target"),
           py::arg("mode"),
           "The time, s, in which the torque loop of the SoftwareImpedance mode `mode` moves its reference from "
           "q_from (7,) at rest to target (7,), or to the goal range for a target past it, at 1 kHz: its "
           "max_reference_speed, and near a joint limit its range brake. The mode need not be in force. Before the "
           "first SoftwareImpedance mode checks the robot curve, it takes the curve of joint_speed_limits. Infinity "
           "past 60 s. It does not count max_tool_point_speed, so under a tool-point cap the reference can take "
           "longer, and a caller adds the time of that cap")
      .def_property_readonly("relative_dynamics_factor",
                             &positronic_franka::Robot::relative_dynamics_factor,
                             "Fixed factor scaling max vel/acc/jerk for Ruckig (0.05..1.0)")
      .def(
          "set_collision_behavior",
          py::overload_cast<
              const std::array<double, 7>&,
              const std::array<double, 7>&,
              const std::array<double, 7>&,
              const std::array<double, 7>&,
              const std::array<double, 6>&,
              const std::array<double, 6>&,
              const std::array<double, 6>&,
              const std::array<double, 6>&
          >(&positronic_franka::Robot::set_collision_behavior),
          py::arg("lower_torque_threshold_acceleration"),
          py::arg("upper_torque_threshold_acceleration"),
          py::arg("lower_torque_threshold_nominal"),
          py::arg("upper_torque_threshold_nominal"),
          py::arg("lower_force_threshold_acceleration"),
          py::arg("upper_force_threshold_acceleration"),
          py::arg("lower_force_threshold_nominal"),
          py::arg("upper_force_threshold_nominal"), releases_gil(),
          "Set torque (7,) and force (6,) thresholds for accel/nominal and lower/upper")
      .def("set_load", &positronic_franka::Robot::set_load, releases_gil(),
           py::arg("mass"), py::arg("F_x_Cload"), py::arg("I_x_Cload"),
           "Set tool load: mass [kg], center of mass (3,), inertia (row-major 3x3)")
      .def("stop", &positronic_franka::Robot::stop, releases_gil(),
           "Ramp motion to a halt and join the joint control thread; a later set_target_joints restarts it. "
           "Raises RuntimeError when the loop gets no robot state any more, because such a loop never ends")
      .def("recover_from_errors", &positronic_franka::Robot::recover_from_errors, releases_gil(),
           "Stop active control and attempt libfranka automaticErrorRecovery(); returns True if cleared. "
           "Raises RuntimeError when the loop gets no robot state any more")
      .def("get_robot_model", [](positronic_franka::Robot& r) { return r.getRobotModel(); }, releases_gil(),
           "Return URDF of the robot: libfranka's model, which ends at the flange link where the pose and the "
           "IK are, and a link 'end_effector' appended at F_T_EE, the end-effector frame that Desk sets");
}
