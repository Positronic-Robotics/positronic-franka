# Changelog

## [Unreleased]

## [0.12.25] - 2026-12-28

### Fixed
- `Desk.reboot(wait=True)` no longer raises `ConnectionError` when the control box goes down before it answers the
  reboot POST. It waits for the box to go down and settle, as after an answer, and raises `TimeoutError` when the box
  stays up.

## [0.12.24] - 2026-12-23

### Changed
- With the self-collision clip, the check of the self pairs in the torque loop skips a point when the last pose that it
  read proves each pair above its clearance, and no longer computes the distances to the sides, which it did not use. It
  finds the same passes as before, so the moves do not change. A tick of a slide at the press cap checks 16 points again.
  In a simulation its median time falls from 0.27 ms to 0.06 ms, and to 0.09 ms with two links near their clearance.

## [0.12.23] - 2026-12-23

### Added
- `Robot.solve_pose(flange_pose_wxyz)` gives the answer of `inverse_kinematics_with_limits` as
  `PoseIkAnswer(q, held_by)`. `held_by` names each side of the box, and `self` for the self pairs, that keeps the flange
  more than 1 mm (with 1 m per rad) short of the pose. A pose out of reach, or at a joint limit, names none.
- `Robot.set_target_joints(..., held_by=...)` takes those names with the joints. A move that a side holds ends
  `BOUNDED`. A name that is neither a side of the bounds nor `self` raises `ValueError`.
- `Robot.set_gripper_opening(measured, commanded)` reports the gripper opening, 0 closed to 1 open. A part of
  `arm_model` with a hull now meets the sides of the box at the lowest corner of its hull, and a finger hull with
  offsets at the openings from `measured` to `commanded`. So a close command counts as closed at once: from then on no
  target, plan and IK answer takes the closed fingertips past a side. A report holds for 0.25 s. With no report in
  force, the guard holds the fingers at every opening. `State.guard.deepest` and the press cap read the measured opening
  alone. A model whose parts have no hull keeps its capsules, so the FR3 with the 2F-85 table of shared-kinematics
  0.1.12 moves as before.
- `WorkspaceBounds.position_press_cap`, N: the most force with which the position loop (`InternalImpedance`) presses a
  pad toward a side with a pad allowance. With it, the position loop lets a pad past the side by the pad allowance, as
  the torque loop does. With `None`, the default, each pad stops at each side there as before, and the hash of the box
  does not change. The limit acts from 25 mm over the side down, since a desk can stand above its saved side:
  - A pad goes down at most at `touch_speed`, slower from 45 % of the cap on, and stops at 90 %. This holds on the way
    too: a plan that starts in motion can go lower than both of its ends. A new target each 0.3 s can take the pad down
    faster for a short time, at most at 5.9 cm/s in 240 simulated runs with a touch speed of 2 cm/s. The limit takes the
    larger of two forces: the joint stiffness times the distance of the arm from its reference, and the external wrench
    of libfranka.
  - At 85 % of the cap the target yields: it moves up along the normal of the side to a press of 80 %, and the move ends
    `BOUNDED`. The arm still slides along the side, and gives way when the gripper closes against a desk.
  - When the limit stops the arm on the way to a target that needs no such press, the arm lifts the pad by 1 mm and goes
    on to the target.
  - Lower than 10 mm over the side, a pad goes down only with a force reading. A wrench that is not finite, or all zero
    as libfranka gives it near a singularity, stops it.

  `State.guard.pressed_ticks` and `peak_press` count the presses of the position loop too, only with this cap.
- `Robot(..., joint_limit_margin=...)` takes how far, in rad, inside its limits a joint target that slides along a side of
  the box keeps each joint. A caller that keeps its targets a margin inside the limits gives the same margin here:
  before, a slide could take a joint past it, up to the limit. A slide that starts past the margin goes no farther past
  it. A target that meets no side goes on as commanded. 0 lets a slide go to the limits. The moves of the press caps
  keep the margin too:
  - In the torque loop, a slide at the press cap holds a joint that it would take past the margin, and the other joints
    slide on with no pad deeper.
  - In the position loop, a target that yields and a lift hold a joint at the margin, and the other joints lift the
    pad. The hand can then turn and move aside a little. When the pad cannot go up inside the margin, or a joint would
    turn more than 3 times as far, the joint goes past the margin, up to its limit, so that the press comes off.

  With `None`, the default, the caller says nothing of its joint range, and the arm moves as in 0.12.22: a joint target
  slides along a side to the limits, and at the press cap of the torque loop the arm stops.

### Changed
- **Behaviour.** `State.bindings` counts the targets that the box, or the arm itself, kept the arm short of, whichever
  step did it: the IK (from `held_by`), the clip of the target or a brake. A target counts once at a side. Before, it
  counted only the clip and the brake. The IK keeps each part 1 cm above its floor at a side, so a pose past a side
  counted 0.
- `inverse_kinematics_with_limits` solves with `shared_kinematics.ReachSolver`, on the kinematics that the robot
  reports. From the same joints, an answer does not change by more than 1e-7 rad. In a stream, where each answer starts
  from the last one, the answers change by less than 1e-5 rad.
- The plan check of the position loop reads the mesh hull of a part only nearer than 2 cm to a side, or to the widest
  margin inside a side, and its capsule farther away. The capsule holds the hull, so the check finds the same passes as
  before. An `arm_model` with the finger hulls of a gripper then keeps each tick of the loop in its budget of 0.5 ms.
- **Behaviour, only with a `joint_limit_margin`, 0 too.** At the press cap of a side, the `SoftwareImpedance` torque
  loop takes only the part that presses a pad past the cap out of the reference step. The part along the side goes on,
  so a pad slides along a desk with the press at the cap. With no margin, as before, the loop scales the whole step, and
  the arm stops. The cap, and the press at which it acts, do not change. The loop puts no cap on the force along a side:
  a pad that meets an object in its slide pushes on it with the spring, as it does under the press cap. The cap reads
  each side alone: with a pad on a desk and against a wall at once, a simulation gives 15.9 N on the desk at a cap of 10
  N, and 14.5 N before.
- The build pins shared-kinematics 0.1.13, which has `PressLimit`, the part of the limit of `position_press_cap` that
  each arm shares.

### Fixed
- `State.guard.deepest` measures a pad against the pad allowance of its side in both control loops. Before, the
  position loop measured against its own box, which stops a pad at each side. So when a torque-loop episode ended with
  the pads in their allowance past the desk, the move back in the position loop reported a pass that no part made. With
  no `position_press_cap`, the guard of the position loop still stops a pad at each side.

## [0.12.22] - 2026-12-19

### Added
- The position loop and the torque loop write a second line to stderr after their error line when a libfranka
  `ControlException` ends them: `Joint control thread record: ...` or `Torque control thread record: ...`. The line
  sums up the record of the last ticks that libfranka keeps with the exception: its span in robot time, the longest
  gap, the least command success rate, the joints at the last tick, and the peaks of the joint torque, the external
  joint torque, the external force and the commanded joint acceleration, each with its joint and its robot time.
  Before, the loops dropped the record. The commands, the paths, the limits and the timing of the arm do not change.

## [0.12.21] - 2026-12-19

### Changed
- **Behaviour.** With `joint_speed_limits`, the `SoftwareImpedance` torque loop moves its reference toward a joint
  limit at most at `reference_share` of the robot's joint speed curve, at the start and at the end of each tick. The
  reference steps through `shared_kinematics.RateLimiter` with the range brake of that share. Far from the limits it
  moves as before: a straight joint line at `max_reference_speed`, all joints arrive together. A joint near its limit
  slows the whole move on its line. Before, the reference moved at the flat `max_reference_speed` up to the limit, and
  the speed of a joint near its limit could pass the curve of the robot.
- **Behaviour.** The torque loop clamps each new target to the goal range from the live reference: the joint range less
  a band at each limit where the brake stops the reference. On the numbers of the libfranka 0.15 header at share 0.8
  the band is 6.4 to 14.0 mrad wide. The reference lands at the edge of the goal range, and the move ends `BOUNDED`. `State.committed_target` becomes the
  clamped target, so a joint delta after it starts there. A joint that is already in the band does not move deeper
  toward its limit, and a hold there is reached at once.
- **Behaviour.** With no `joint_speed_limits`, `SoftwareImpedance` runs on the same rate limiter with no range brake,
  and the first such mode of a `Robot` logs a warning. A later release refuses the mode without `joint_speed_limits`.
  Two things differ from 0.12.20 there: a target past the joint range clamps to the range and the move ends `BOUNDED`,
  and a tick longer than 10 ms moves the reference as far as a 10 ms tick does.
- A move that ends at its deadline, and a joint target that the trajectory planner refuses, now take no heap memory
  on the control thread: the loop stores a code, and `goal()` gives the reason text as before.

### Added
- `State.reference_braked_ticks` and `State.reference_band_clamps`, per joint since the start of the `Robot`: the
  torque loop ticks that the range brake slowed the reference, and the targets that the loop clamped to the goal range.
- `Robot.reference_travel_s(q_from, target, mode)`: the time in which the torque loop of a `SoftwareImpedance` mode
  moves its reference from `q_from` to `target` at 1 kHz, with its speed cap and its range brake. The mode need not be
  in force. Before the first `SoftwareImpedance` mode checks the robot's curve, it takes the curve of
  `joint_speed_limits`.

## [0.12.20] - 2026-12-19

### Added
- `Robot(joint_speed_limits=, reference_share=)`. `joint_speed_limits` is the maker's FR3 joint speed curve, a
  `shared_kinematics.JointSpeedLimits` (`shared_kinematics.arm_table('fr3').joint_speed.limits()`).
  `reference_share` is above 0 and at most 0.8, the default. A share above 0.8 raises `ValueError`.
- With `joint_speed_limits`, the first `SoftwareImpedance` mode of a `Robot` checks one time that a torque loop
  reference at `reference_share` of the robot's joint speed curve fits that curve. The curve is the curve that the
  robot reports in its robot model with libfranka 0.21. With libfranka 0.15, or a robot model with no curve, it is the
  curve of the libfranka header on the numbers of `joint_speed_limits`. The check runs with no control loop.
- `ReferenceEnvelopeError`: the mode does not start when the check fails, and the mode in force stays. The error names
  the joint and the ratio. It is not a `RuntimeError`.
- The package builds on shared-kinematics 0.1.11, which adds `wait_for_rest`.

### Changed
- The wait for rest before a position loop runs on `wait_for_rest` of shared-kinematics, with the same rule: 20
  readings in a row, at least 1 ms apart, with every joint slower than 0.005 rad/s, for at most 1 s. The abort reason
  is the same. A reading with a joint speed that is not finite now counts as a reading of an arm that moves.

## [0.12.19] - 2026-12-18

### Fixed
- A position move that starts a position loop (`InternalImpedance`) waits for the arm to come to rest. The loop starts
  when 20 readings in a row, at least 1 ms apart, find every joint slower than 0.005 rad/s. Before, one reading
  decided. The stop of a torque loop could end on one slow tick while the arm still moved, and the move back after an
  episode then aborted with "a position move starts only at rest". An arm that still moves after 1 s aborts the move
  as before, and the reason now gives the speeds that the wait read. A read that fails during the wait aborts the move
  with the failure.
- **Behaviour.** At the start of a position loop, `set_target_joints` can block for up to 1 s while the arm moves. It
  releases the GIL while it waits, and no move is in flight then. Every other call returns at once.

## [0.12.18] - 2026-12-17

### Changed
- **Behaviour.** The control thread runs at realtime priority, `SCHED_FIFO` 80, where the process may take it: its
  `RLIMIT_RTPRIO` is 80 or more, for example under `LimitRTPRIO=80` in a systemd unit. Other work of the host then
  no longer holds a tick back, and the robot gets each command in time. Where the kernel refuses it, the loop runs at
  normal priority as before, and the first loop of each `Robot` logs one line that says so.
- The thread that builds a `Robot` keeps its own scheduling. libfranka 0.21 raises that thread to `SCHED_FIFO` 99
  where the process may, and each thread that it starts later inherits that priority. A Python thread then no longer
  runs at realtime priority.

## [0.12.17] - 2026-12-17

### Fixed
- A position loop (`InternalImpedance`) starts only with the arm at rest. Franka starts a joint trajectory with the arm
  at rest, and before, a move back after a torque-loop episode could start while the arm still moved. The robot then
  stopped the arm with `joint_motion_generator_velocity_discontinuity` and held a fault until a recovery. The stop of
  the torque loop now holds the arm until every joint is slower than 0.005 rad/s (it was 0.05 rad/s), for at most 3 s
  (it was 1 s). A position move that would start a loop while a joint is faster aborts at once and says why.
- The position loop runs with libfranka's rate limiter, as the torque loop does. After a command that the robot
  missed, the next command is no longer a step of the commanded speed.

## [0.12.16] - 2026-12-17

### Added
- `Desk.open_brakes` logs one info line when the brakes are open: the time of the unlock POST, and the time after it
  until all brakes read `Unlocked`. When an open blocks the caller for long, the line shows which step holds the time.

## [0.12.15] - 2026-12-16

### Fixed
- The calls that wait for an answer of the control box release the GIL while they wait: the `Robot` constructor,
  `set_control_mode`, `set_collision_behavior`, `set_load`, `stop`, `recover_from_errors` and `get_robot_model`.
  libfranka sets no deadline on that wait. Before, a control box that did not answer stopped every Python thread of
  the process until the connection broke. A caller can now put its own deadline on such a call from another thread.
  Call one `Robot` from one thread at a time.

## [0.12.14] - 2026-12-15

### Changed
- **Behaviour.** Only the torque loop lets a pad past a side by the pad allowance of the side. The position loop
  (`InternalImpedance`) is stiff, about 120 N per cm at the pad, so there each pad now stops at each side: its pad
  allowance is at most 0. A pad margin, a negative allowance, stays in both loops. The joint target clip, the IK, the
  plan check and the deepest pass of each loop use the guards of that loop.

### Added
- `WorkspaceBounds.touch_speed`, m/s (default 0.05, as before): the most speed at which a pad meets a side that it may
  pass. The guards of the box use it. The hash of the bounds covers it, so the hash of every box changes.
- **Behaviour.** A press cap in the torque loop. `WorkspaceBounds.press_cap`, N (default 10), is the most force with
  which the spring of the law presses a pad past a side. The torque loop holds its reference back where a step would
  press harder. The libfranka collision limits stay as a backstop. The hash of the bounds covers the press cap, so the
  hash of every box changes.
- `State.pressed_ticks` and `State.peak_press`: per side, the ticks at which the press cap held the reference back,
  and the most force with which the torque loop pressed a pad past that side.

## [0.12.13] - 2026-12-15

### Fixed
- In `SoftwareImpedance`, `max_spring_torque_rate` no longer slows the response of the spring to the arm's own motion.
  The cap acted on the change of the whole spring term `Kp (q_d - q)`. With joint 1 at 280 Nm/rad and the default
  130 Nm/s, it held the spring torque back whenever joint 1 moved faster than 0.46 rad/s. When the target then turned,
  the sent spring torque kept pushing the old way for up to 0.2 s, and the arm swung past its targets in a growing
  oscillation. Now the motion of the arm and a move of `q_d` within `max_reference_speed` change the spring torque in
  full. The cap acts on the rest: a jump of `q_d`, such as a stop that sets `q_d = q`, and a change of the stiffness.
  A stop still ramps the old spring torque out at the cap, and finishes only when that ramp has ended.

## [0.12.12] - 2026-12-15

### Fixed
- `state()` reports `error = 1` when the running control loop has had no robot state for 100 ms after a tick. When the
  robot ends a motion, for example at a reflex, libfranka calls no callback until the robot reports why, after the
  arm has stopped. In recorded episodes that took 0.07 to 1.2 s. In that time `state()` served the last state of the
  loop with `error = 0`, so `q`, `dq` and the pose read as live while the arm braked. The error message says that no
  robot state came. The move stays in flight until libfranka ends the loop. A loop that waits for its first tick
  reports no error.

## [0.12.11] - 2026-12-14

### Added
- `State.robot_mode` and the `RobotMode` enum: the mode of the arm, as libfranka reads it. A reflex can leave the arm
  in `Reflex` with no error flag, so `State.error` reads 0 while the arm refuses every move. `robot_mode` reads
  `Reflex` until a recovery.

## [0.12.10] - 2026-12-12

### Changed
- A control tick copies the robot state into storage that the `Robot` keeps. It no longer allocates a new state on
  the heap at each tick. With no workspace bounds and no clip, a tick of either loop makes no heap allocation.
  `state()` returns the same values as before.
- With workspace bounds on, a control tick makes no heap allocation after the first tick of a loop. This holds in the
  position loop, the torque loop, and a teleop stream under the box and the self-collision clip. The loop keeps its
  guard work storage and its check values in buffers that it reuses. The guard counts keep one counter per side, made
  when the bounds are set. The plan check reads the brake poses one at a time. The motion is the same as before.
- `shared_kinematics.ref` names a commit of shared-kinematics whose `Guard` calls take a work storage that the caller
  keeps and take no heap memory. That commit is on a branch. The ref must name a commit on the main branch of
  shared-kinematics before a release of this driver.

## [0.12.9] - 2026-12-11

### Fixed
- **Behaviour.** A brake of the position loop finds whether it leaves the joint range from the extrema of its jerk
  segments. It reads the brake point by point, every 1 ms, only when those extrema leave the range. Each extremum
  holds every point, so the brake and the plan check are the same as before. A plan start tick reads 4 brakes, and the
  point-by-point read of each took about 25 us. On a recorded teleop stream with two sides and the self-collision
  clip, the slowest tick takes about a third less of the processor.

### Changed
- `shared_kinematics.ref` names a commit of shared-kinematics whose `Guard::check_values` reads each check with no
  lookup per check. The values are the same, and a plan start tick takes less of the processor.

## [0.12.8] - 2026-12-10

### Fixed
- **Behaviour.** The plan check of the position loop takes less time at each tick. It reads the check values of the
  core with no gradient (`Guard::check_values`). On a brake path it does not read a pose that is nearer to the last
  read pose than the least margin of that pose allows: a check changes by at most the rate bounds of the core times
  the joint change, so such a pose is clear. The check reads the same points and brakes at the same ticks as before.
  On a recorded teleop stream with two sides and the self-collision clip, at -O2, the slowest tick took about 1.9 ms of
  the processor and now takes about 0.3 ms. A tick over 1 ms stops the arm with a discontinuity error.

### Added
- `TICK_BUDGET` (0.5 ms). A control tick that takes longer counts as slow. `Robot.state()` writes a line to stderr at
  most once a second when ticks were slow, with their count and the slowest.

### Changed
- `shared_kinematics.ref` names a commit of shared-kinematics with `Guard::check_values`. A local checkout of the core
  needs that function too.

## [0.12.7] - 2026-12-08

### Fixed
- **Behaviour.** `Robot(arm_model=...)` keeps the own clearance of each self pair of the model (`SelfPair.clearance` of shared-kinematics 0.1.3, for example the `self_clearance` of an attachment). Before, the guards held each such pair to the clearance of the model (`self_collision.clearance`, 0.09 m on the FR3). With a wrist camera whose pairs keep 5 mm, a pose where the camera was 8.5 cm from link 5 was already below that clearance. A move to such a pose from a few µrad away then ended `BOUNDED` at its start, and so did a move that took the camera nearer link 5. A pair with no own clearance, and a model of a shared-kinematics before 0.1.3, keep the clearance of the model as before.
- **Behaviour.** `inverse_kinematics_with_limits` pushes a self pair with its own clearance apart 1 cm above that clearance, as it does for a gripper pair. Before, it pushed such a pair apart below 0.10 m. With a wrist camera whose pairs keep 5 mm, the camera is 8.5 cm from link 5 at the posture of the IK (`IK_POSTURE_JOINTS`). A command to the flange pose of that posture, from that posture, then moved a joint by 0.5 rad and missed the pose by 73 mm. Now the answer is the posture. A model with no such pair gives the same answers as before.

### Changed
- The build needs a shared kinematics core with `Guard::self_pair_limit`, and `shared_kinematics.ref` names such a commit. A local checkout in `FETCHCONTENT_SOURCE_DIR_SHARED_KINEMATICS` needs that function too. The answers are the same as before.
- `shared_kinematics.ref` names shared-kinematics v0.1.3, whose `SelfPair` has its own `clearance`. A local checkout of the core needs that field too.

## [0.12.6] - 2026-12-02

### Changed
- **Behaviour.** A brake of the position loop keeps each joint inside the FR3 limits. A brake stops all joints together. When that takes a joint past its limit, each joint stops as soon as it can instead. This holds with no bounds too: such a brake used to end in the robot's joint limit reflex. A brake that stays inside the limits is the same as before. `TrajectoryGenerator` takes the joint range as an optional argument.
- A self pair of the gripper and an arm link (`SelfPair.gripper`, from a model loaded with gripper self pairs) keeps the gripper clearance of the core (`GuardParams.gripper_clearance`, 0.01 m) in the position-loop plan check and in the torque-loop check of a move. `inverse_kinematics_with_limits` pushes such a pair apart 1 cm above that clearance, where it pushed every pair below 0.10 m. A model with no gripper pair gives the same answers as before.

## [0.12.5] - 2026-12-02

### Added
- `WorkspaceBounds` and `Side` in `workspace_bounds.hpp`: the sides of a workspace box in the rig frame, each a plane where a point `x` is inside when `n . x + d >= 0`, with a kind (`SURFACE` or `VIRTUAL`) and an allowance for the finger pads and for the rigid parts, and the pose of the arm base in the rig frame. A bad box raises `ValueError`. `hash` is 16 hex digits of a 64-bit FNV-1a over every name, kind and number, in the order of the side names.
- `Robot(workspace_bounds=...)` and `Robot.set_workspace_bounds(bounds | None)`. A change is taken only at rest: with a move in flight or a moving arm, also an arm that a hand moves with no control loop, it raises `RuntimeError`. Bounds need `Robot(arm_model=...)`, a `shared_kinematics.ArmModel` of the FR3 with its gripper whose bounded parts the sides check. Without such a model, bounds raise `ValueError`.
- With bounds, `set_target_joints` stops each joint move where a bounded part reaches its floor at a side: the plane less the allowance of the part, or the distance at the start of the move when that is less. `inverse_kinematics_with_limits` pushes the bounded parts away from a side within 1 cm of their floor and stops its answer at the floors. The torque loop slows the reference so that a bounded part moves toward a side at most 2.0/s times its distance to the floor, and takes the committed target when the reference is within 1e-4 rad of it. The position loop checks each plan at points 10 ms apart, 16 of them when the plan starts and one more at each tick, and brakes when the plan takes a part past its floor; such a move ends `BOUNDED`. It also checks the path of a brake from each of those points, at poses 10 ms apart and where it comes to rest, 4 brakes when the plan starts and one more at each tick. It brakes when such a path passes a floor, unless a brake now passes a floor too. A brake now that the planner refuses counts as no pass, so the loop brakes and stops with an error. Near a side the position loop plays its plan at a velocity scale of 1, 1/2, 1/4 and so on down to 1/64. When a bounded part moves toward a side faster than 2.0/s times its distance to the floor, the loop steps the scale down and plans again, and the plan slows to the new scale within the acceleration and jerk limits, so the rate can stay above that limit for that time. The loop steps the scale back up when four times the scale keeps to that rate. At 1/64 it slows no further, and the plan check still brakes before a floor. A bounds change sets the scale to 1. Each step plans again to the same target. A brake that the planner refuses stops the control loop with an error.
- `State.bounds_enabled`, `State.bounds_hash`, `State.bindings`, `State.slowed_ticks`, `State.deepest` and `State.committed_target`. `bindings` counts per side the targets that the guard shortened or braked, `slowed_ticks` counts per side the control-loop ticks that the side slowed, and `deepest` keeps per side the deepest pass of a bounded point past its floor. Both count from the last `set_workspace_bounds`, or from the start of the Robot. `committed_target` is the target of the last joint move after the guard, or the point where a brake before a side stops it.
- `Robot(clip_joint_targets_self_collision=True)` stops each joint move of `set_target_joints` before two checked arm links come closer than `IK_SELF_COLLISION_CLEARANCE`, or closer than at the reference when that is less, as `inverse_kinematics_with_limits` does. The move starts at the reference that the control loop moves from. When the torque-loop reference moves on while `set_target_joints` checks the move, the torque loop checks the self pairs of the move again from where its reference is, and ends it before the floor; such a move ends `BOUNDED`. `False`, the default, passes each joint target as it is.
- With bounds or the self-collision clip, the position loop plans a move from rest on the straight joint line that the guard checked (Ruckig phase synchronization). Otherwise it keeps time synchronization. A plan from a moving arm can leave that line, so the position loop checks each plan against the sides and the self pairs that clip its targets, and brakes before a floor.
- `GoalStatus.BOUNDED`: the arm settled at a committed target that the guard shortened. Such a move ends `BOUNDED` where it would end `REACHED`.
- `franka::fake::Link::use_kinematics(Kinematics::kFr3)` gives the fake libfranka the FR3 flange pose and its zero Jacobian. `reset()` restores the constant Jacobian.

### Changed
- The build fetches the [shared kinematics core](https://github.com/Positronic-Robotics/shared-kinematics) at the commit in `shared_kinematics.ref`. `FETCHCONTENT_SOURCE_DIR_SHARED_KINEMATICS` builds against a local checkout.
- `inverse_kinematics_with_limits` and `stop_before_self_collision` run on the core. The self pairs test parallel axes as `self_collision.hpp` does. With no bounds, their answers are those of the previous release within 2e-7 rad: the core takes the link frames from the URDF joint origins, so a clearance can differ by about 1e-16 m.
- With bounds or the self-collision clip, `set_target_joints` keeps each joint target inside the FR3 limits, or at the reference when the reference is past a limit. Such a move ends `BOUNDED`. With neither, a joint target goes to the robot as before.
- With bounds, a slide along a side keeps each joint inside the FR3 limits, and the slide of `inverse_kinematics_with_limits` keeps joint 4 at or below its IK bound of -0.7 rad. `Robot(arm_model=...)` takes the joint limits, and the parallel test and the gripper mark of each self pair, from the model.

### Unchanged
- With no `workspace_bounds` and no `clip_joint_targets_self_collision`, the defaults, every move goes to its target as before, and `tests/test_robot_control_link.cpp` checks it.

## [0.12.4] - 2026-12-01

### Changed
- **Behaviour.** `inverse_kinematics_with_limits` keeps joint 4 at or below -0.7 rad (`IK_JOINT_UPPER_LIMITS` in `pose_ik.hpp`). The FR3 allows -0.1518 rad. After a far reach, the elbow was straight, at its limit. A later command to a lower pose then pushed joint 4 into the limit again, and the arm stopped 0.2 to 0.4 m from the command. The arm could reach that pose only with the elbow bent by about 2.4 rad, and the IK did not find that answer. Now the IK finds it: along a 30-call path from a straight elbow to a bent-elbow target, 48 of 60 random cases reach the target, and 9 of 60 before. The bound costs 0.5 cm of reach at full stretch (0.858 m to 0.853 m from the joint 2 origin to the flange origin).
- A measured joint 4 above -0.7 rad moves back towards the bound by up to the step bound per command.
- `ik_verifier` samples its targets inside the IK joint box, with `clamp_to_ik_limits` in `pose_ik.hpp`, so a target keeps joint 4 at or below -0.7 rad. It sampled up to the FR3 limit, and the Limits IK cannot reach such a target. From a straight elbow, the Limits IK check still misses targets by more than 0.5 mm, because the IK damps the move near a singularity. Over 150 targets from three straight-elbow starts, it misses 87, by up to 1.4 mm. With the old sampling, it missed 143.

## [0.12.3] - 2026-11-20

### Added
- `self_collision.hpp`: the FR3 self-collision capsules of franka_description, the arm link pairs that its SRDF checks, and the clearance of each pair with its gradient in the joints. The gripper on the flange has no capsule. `fr3_clearance_rate_bounds` gives, for each joint, the most that the clearance of a checked pair changes per radian of that joint, at any joints. `tests/test_pose_ik.cpp` checks the gradient against central differences and against these bounds, and the link frames against the flange kinematics.

### Changed
- **Behaviour.** `inverse_kinematics_with_limits` keeps the arm links apart. When two checked links are closer than `IK_SELF_COLLISION_PUSH_CLEARANCE` (0.10 m), the solver pushes them apart: 1 cm inside that clearance costs as much as 20 cm of flange error. Then the answer stops where the straight joint move from q0 first takes a checked pair below its floor. The floor of a pair is `IK_SELF_COLLISION_CLEARANCE` (0.09 m), or its own clearance at q0 when that is less. So a pair that starts closer can move out, and every other pair keeps 0.09 m. The check samples the move at points close enough that, by the rate bounds, a pair's clearance cannot fall more than `IK_SELF_COLLISION_PATH_TOLERANCE` (1 mm) below its floor between two of them. A 0.5 rad step of every joint takes about 1100 points, about 3 ms.
- In a recorded FR3 episode, the self-collision reflex stopped the arm 183 times, each time with link 2 and link 5 at 0.050 to 0.064 m. A replay of all the commands of that episode through the old IK took those links to -0.050 m. Through the new IK, every answer keeps every checked pair at 0.090 m or more. For a flange target 20 cm in front of the base, the old IK put the links 1 cm apart, and the new IK stops about 2 cm short of the target. On the way, the joints can move far from the start: joint 1 turned 1.5 rad in the replay.
- `ik_verifier` samples targets near the measured joints. Near a self-collision posture, its Limits IK check can now stop short of a target.
- Near the push clearance, a full Gauss-Newton step can overshoot the push, and the steps can then cycle between two postures. The answer was the last point of the cycle, so a repeated command got answers that alternated between two postures about 0.1 rad apart. Now, when the full steps do not settle within 60 iterations, `solve_pose_ik` solves again from the start and halves each step until the cost falls. A solve whose full steps settle gives the same answer as before.

## [0.12.2] - 2026-11-12

### Added
- `max_tool_point_speed` and `tool_point` on `SoftwareImpedance`, keyword arguments. `max_tool_point_speed`, in m/s, is the most speed at which the reference q_d moves `tool_point`, a point in flange axes, from the flange origin, in metres. Each tick, a step of q_d that would move the point faster is shortened along the same joint-space line, so the joints still arrive together. The speed of the point comes from its Jacobian at q_d. `max_tool_point_speed` defaults to `None`, which caps nothing, and must be finite and strictly positive. `tool_point` defaults to the flange and must be finite. A change of either reaches the running torque loop like a gain change.
- `limit_tool_point_speed` in `impedance_law.hpp`, the step limit above. `tests/test_impedance_law.cpp` checks it, and `tests/test_robot_control_link.cpp` checks it in the torque loop on the fake libfranka, whose Jacobian now moves the tool 0.5 m per radian of joint 1.

## [0.12.1] - 2026-11-06

### Added
- CI builds the extension against libfranka 0.15.3 and 0.21.3, on Ubuntu 22.04 and 24.04, and checks that it loads the libfranka it was built against. The source needs no change for 0.21.3. The README states which libfranka each robot system version needs: 0.15.3 before system version 5.9.0, and 0.21.3 from 5.9.0. It also lists the two extra packages that 0.21.3 needs, `libconsole-bridge-dev` and `libtinyxml2-dev`.
- `solve_damped_pose_ik` and `nullspace_projector` in `pose_ik.hpp`. `solve_damped_pose_ik` is the solver of `inverse_kinematics`, and it takes the kinematics as an argument. `tests/test_pose_ik.cpp` checks both on the FR3 flange kinematics.

### Fixed
- `inverse_kinematics` stopped 0.5 to 0.8 mm from most reachable targets near the start joints. Its pull of the joints towards zero went through `I - J⁺J` with the damped pseudo-inverse `J⁺`. With damping, that matrix moves the flange, so the pull held the error above the stop tolerance `tol`. Now the pull goes through the null-space projector of the flange Jacobian, and the solver stops within `tol`. `ik_verifier` failed its Damped IK check on about half of its targets, and now passes it. `inverse_kinematics_with_limits` does not change.
- Under `InternalImpedance`, `set_target_joints` with the target of the move in flight could end that move. The driver made a new plan from where the arm was, and Ruckig often refused a plan from the end of a plan to its own target (error -111). The goal then reported `ABORTED` with `joint target rejected by the trajectory planner`, and the arm braked short of the target. Now a target equal to the target of the playing plan keeps that plan, also after the plan ends, and the new goal gets its own deadline. A repeated target mid-move also re-timed the joints before, so the path of the arm changed. A different target, and a target after a brake, make a new plan as before.

## [0.12.0] - 2026-10-24

### Added
- `Desk.operating_mode()`: the operating mode as Desk names it, for example `Execution` or `Programming`. It reads `GET /api/system/operating-mode`.
- `ProgrammingModeError`: Desk is in Programming mode and refuses FCI. A hand recovery of a joint in Desk can leave this mode, and a control box reboot clears it.

### Changed
- **Behaviour.** `prepare()` raises `ProgrammingModeError` in Programming mode. It does this after the check for a demanded recovery, and before an acknowledge, a self-test, a brake unlock or an FCI activation. Before, `prepare()` went on to those steps, and Desk refused the FCI activation with `424 ActionUnavailable WrongOperatingMode`.

## [0.11.0] - 2026-10-22

### Added
- `stiffness_point` on `SoftwareImpedance`, a keyword argument: the point (3,), in metres, where the Cartesian terms `J^T Kx J` and `J^T Kxd J` act. It is in flange axes, from the flange origin, and must be finite. A change of the point reaches the running torque loop like a gain change.
- `point_jacobian` in `pose_ik.hpp`: the zero Jacobian of a point fixed to the tool, from the tool pose and its zero Jacobian. `tests/test_pose_ik.cpp` checks it against the central differences of the point position on the FR3 flange kinematics.

### Changed
- **Behaviour.** `SoftwareImpedance` takes its Cartesian terms at `stiffness_point`, by default the flange. They were at `F_T_EE`. The default gains are polymetis', and polymetis takes them at the flange, `panda_link8`, in the DROID stack. On the FR3 with the Franka Hand configuration, `F_T_EE` is 103.4 mm past the flange. To keep the old point, pass the `F_T_EE` translation as `stiffness_point`.
- **Breaking.** `zero_jacobian(q, stiffness_point=(0, 0, 0))` returns the Jacobian at `stiffness_point`, by default the flange. It returned the Jacobian at `F_T_EE`.

## [0.10.1] - 2026-10-22

### Added
- `control_link_timeout_s` on `Robot`, a keyword argument: a running control loop that gets no robot state for this long, in seconds, is stuck. The default is `DEFAULT_CONTROL_LINK_TIMEOUT_S`, 10 s. It is far above any normal gap: at the end of a motion, libfranka calls no control callback while the robot ends the move, and on a real arm these gaps were up to 1.21 s. A value that is not finite and strictly positive raises `invalid_argument`.
- `tests/test_control_loop_watch.cpp` checks the watch with a fake control loop that ticks, stalls or exits. `tests/test_robot_control_link.cpp` checks `Robot` on a fake libfranka, `tests/fake_franka`, whose control call a test can pause. CI builds and runs both.

### Fixed
- libfranka can wait inside the control call with no time limit, for example for the reply to a Move command after the robot leaves Move mode. Then it calls no control callback. `state()` served the last state of such a loop for good, with `error` 0 and a robot time that did not advance, so the caller saw no error. Now, after `control_link_timeout_s` with no robot state, `state()` reports `error` 1 and names the lost control link in `error_message`, and `goal()` reports the move in flight as `ABORTED` with the same reason. Both also request a stop, so a loop that ticks again brakes and ends instead of driving on to a target its caller saw aborted.
- `stop()`, `set_control_mode()` and `recover_from_errors()` joined a stuck control loop for good, so the call never returned. Now they wait while the loop ticks, and raise `RuntimeError` when it gets no robot state for `control_link_timeout_s`. The stuck thread stays: nothing can end the libfranka call. The `Robot` destructor still waits for it.

## [0.10.0] - 2026-10-21

The published pose and the IK move from the end-effector frame `F_T_EE` to the flange. A pose at the flange stays valid when the tool changes. A pose at `F_T_EE` depends on the tool configuration in Desk.

### Added
- `flange_pose(O_T_EE, F_T_EE)` in `pose_ik.hpp`: `O_T_F = O_T_EE · F_T_EE⁻¹`. `tests/test_pose_ik.cpp` checks it for the Franka Hand offset and for random offsets.
- `ik_verifier` compares the published flange pose with the FK of the measured joints, and fails when they differ by more than 0.5 mm or 0.5 deg.

### Changed
- **Breaking.** `State.end_effector_pose` is replaced by `State.flange_pose`, the flange pose `O_T_F` in the base frame, from the `O_T_EE` and `F_T_EE` of the same `RobotState`. The old name is removed, so a caller that expects a pose at `F_T_EE` gets an error and not a pose at a different point. On the FR3 with the Franka Hand configuration, `F_T_EE` is 103.4 mm along the flange axis and -45 deg about it.
- **Breaking.** `forward_kinematics` returns the flange pose. `inverse_kinematics` and `inverse_kinematics_with_limits` solve for a flange pose with the flange Jacobian. Their target argument is `flange_pose_wxyz`, which replaces `target_pose_wxyz`. To command an end-effector pose `O_T_EE`, send `O_T_EE · F_T_EE⁻¹`.
- **Behaviour.** `IK_DAMPING_SINGULAR_VALUE` and the posture pull act on the flange Jacobian. Its smallest singular value differs from the one at `F_T_EE`: at the wrist-singularity pose in the tests it is 0.043 at the flange and 0.041 at the Franka Hand frame. `tests/test_pose_ik.cpp` runs its IK checks on the FR3 flange kinematics.
- `get_robot_model()` keeps the appended link `end_effector` at `F_T_EE`. The published pose and the IK are at the last link of libfranka's model, `link8` on the FR3.
- `SoftwareImpedance` keeps its Cartesian terms at `F_T_EE`, and `zero_jacobian` returns that Jacobian. `ee_wrench` stays in the stiffness frame K.

## [0.9.0] - 2026-10-18

### Added
- `max_reference_speed` on `SoftwareImpedance`, a keyword argument: a per-joint speed (7,), in rad/s, at which the reference `q_d` moves to a new target. The default is `DEFAULT_MAX_REFERENCE_SPEED`, 1.5 rad/s on every joint. `q_d` moves in a straight line in joint space, and all joints arrive together. A target near `q_d` is reached at once. A large jump is executed, slowly. This holds at any command rate, for a joint target and for an IK answer. `state().q_d` reports the moving reference. A move reports `REACHED` only after `q_d` arrives at the target. A change of the speed reaches the running torque loop like a gain change.
- `tests/test_pose_ik.cpp`, which checks the IK on FR3 kinematics with Eigen only. CI builds and runs it.
- `tests/test_trajectory_generator.cpp`, which checks the start of an `InternalImpedance` move with Eigen and the vendored Ruckig. CI builds and runs it.

### Changed
- **Behaviour.** In `SoftwareImpedance`, a target does not step `q_d` in one tick. `q_d` moves to it at `max_reference_speed`. The spring torque rate cap from 0.8.0 is unchanged.
- **Behaviour.** `inverse_kinematics_with_limits` is a new IK. It solves one bounded least-squares problem per command, from the measured joints q0: the tool as close as the bounds allow to the command, within the FR3 joint limits, and each joint at most `IK_MAX_JOINT_STEP` (0.5 rad) from q0. The bound keeps the answer on the current IK branch. It does not depend on the time since the last command. When the bound acts, the tool stops short of the command. The old IK followed the exact solution nearest q0 at any joint cost. Near the wrist singularity it turned 1-5 deg commands into opposite joint 5 and 7 steps of up to 0.66 rad.
- When the smallest singular value of the tool Jacobian at q0 is below `IK_DAMPING_SINGULAR_VALUE` (0.1, rotation rows 1 m per rad), the IK damps the whole move q - q0 by Chiaverini's law with mu_max = 0.1 / sqrt(2). Along the weak direction a tool change then moves the joints by at most the change over 0.1. Near the singularity the tool misses the command, and the joints do not jump.
- A posture row pulls the joints towards `IK_POSTURE_JOINTS` along the null space of the tool Jacobian: each command removes 2 % of the offset. It does not move the tool to first order.
- The overload with `q0` takes `max_step` (rad, default 0.5). It refuses a request where no joints are within `max_step` of `q0` and inside the FR3 limits: a negative or NaN step, or a `q0` farther than `max_step` outside a limit. `ik_verifier` passes an unbounded step.

### Fixed
- An `InternalImpedance` move starts its trajectory at rest at the robot's `q_d`, and the first tick (zero period) commands that position. The trajectory started from the measured joint speed and advanced 1 ms on the first tick, so a move that started while the arm still moved slightly could stop with `joint_motion_generator_acceleration_discontinuity`. A switch from `SoftwareImpedance` to `InternalImpedance` was the usual case.
- A stop of an `InternalImpedance` move (`stop()`, a refused target, a stall) brakes every joint to zero speed, and the arm rests where the brake ends. The stop planned a return to the position at the stop call, and Ruckig refused that plan often (`error -111`): in a simulation, 110 of 500 stops in the middle of a move. A refused stop kept the old plan, so the arm went on to the old target.
- The IK bounds each joint to the FR3 joint position limits, `FR3_JOINT_LOWER_LIMITS` and `FR3_JOINT_UPPER_LIMITS`. It used the Panda limits, which differ on every joint. Joint 6 stopped at 3.7525 rad, and the FR3 allows 4.5169 rad. Joint 4 could go up to +3.0718 rad, and the FR3 allows only -0.1518 rad. `ik_verifier` uses the same limits.

### Removed
- The OSQP dependency. The IK solves its 7-joint box-constrained problem with its own active-set solver.

## [0.8.1] - 2026-10-18

### Added
- `Desk.ensure_control()`. It takes robot control again where Desk no longer knows the session's control token, for example after a Desk tab took control and released it. Desk does not revive a token that it dropped: a later FCI call with that token answers `404 ControlTokenUnknown`, also after the other login releases control. The method never forces control.
- `ControlHeldElsewhere`, a `RuntimeError`. The context manager raises it in place of a plain `RuntimeError` while another login holds control, and `ensure_control()` raises it too. `holder` is that login. The message names it, keeps its first words, and tells the reader to release control in Desk.

## [0.8.0] - 2026-10-16

### Added
- `max_spring_torque_rate` on `SoftwareImpedance`, a keyword argument: a per-joint cap (7,), in Nm/s, on how fast the spring term `(J^T Kx J + Kq)(q_d - q)` may change. A new target steps the reference in one tick, so the spring torque stepped with it and the arm jerked at each target. Now the spring torque ramps to its new value at the cap rate, measured on the period that libfranka reports. Damping and Coriolis are not capped. Each control loop starts the ramp from zero spring torque, so the first target after a start is capped too. A stop or a stalled move sets `q_d = q`, and the spring torque then ramps to zero under the cap. A stop finishes when the arm is quiet and that ramp has ended, or after `SETTLE_TICKS_CAP` ticks. A change of the cap reaches the running torque loop like a gain change, and the ramp starts from the spring torque that the loop sent last.
- `tests/test_impedance_law.cpp`, which checks the impedance law with Eigen only. CI builds and runs it.

### Changed
- **Behaviour.** The cap is always on. The default, `DEFAULT_MAX_SPRING_TORQUE_RATE`, is `[130, 130, 130, 130, 85, 60, 35]` Nm/s for joints 1 to 7, tuned for the default gains. A caller with other gains sets its own values. Values at or above libfranka's own 1000 Nm/s torque rate limit have no practical effect.

## [0.7.2] - 2026-10-15

### Added
- `JointRecoveryRequired`, a `RuntimeError`. `prepare()` and `run_self_test()` raise it while Desk demands a recovery (`demandedRecoveries`), for example for a joint that lost its stored position. A person does this recovery at the robot with the X4 enabling device. The message names each joint as Desk's recovery screen numbers it, from 1, and `joints` holds the same numbers.

### Fixed
- `prepare()` reads `demandedRecoveries` before it acknowledges an error or runs the TD2 self-test. It acknowledged and ran the test on any active error, and the test turns the robot power off for about 30 s. Neither clears a demanded recovery, so Desk then refused the brake unlock with `424 Failed Dependency`, and a caller that retried `prepare()` turned the robot off on each try. When the self-test itself leaves a demanded recovery, `prepare()` raises the same error in place of the 424.
- A request that Desk refuses, the login included, logs the response body. Desk states the cause there, and the `HTTPError` that the call raises does not carry it.

## [0.7.1] - 2026-10-09

### Fixed
- `run_self_test()` returns when the TD2 self-test has ended, also when no test was due. It returned when `timeToTd2` read above `SELF_TEST_LEAD_SEC`. When no test is due, that is true before the test starts, so the call returned at its first read while Desk ran the test for about 30 s. A caller that opened the brakes next got `503 Service Unavailable`. `prepare()` takes this path when it runs the test to acknowledge an error. The call now waits until `timeToTd2` rises between two reads: Desk restarts the countdown when a test ends, and nothing else raises it.
- `jointPositionError` is acknowledged like the other recoverable errors. It was absent from the flag-to-id map, so `run_self_test()` acknowledged nothing and the TD2 execute that follows it answered `424 Failed Dependency` for as long as the error stood. A rig carries this error after any unclean stop, so the self-test failed exactly when it was needed. Desk's own web client names the id `JointPosition`, which is not the flag name and is why the map needed the entry rather than a derivation.

## [0.7.0] - 2026-08-04

A joint move is now commanded and observed instead of waited on: `set_target_joints` returns at once and `goal()` reports how it went.

### Added
- `goal()` — the move in flight, read without blocking: `IN_FLIGHT / REACHED / ABORTED`, with `Goal.reason` on an abort. `REACHED` means every joint is within tolerance of the commanded reference and no longer moving, in either control mode. It is a report, not a latch, and is never taken back — an arm held off target by load or friction can dip into the band at near-zero speed and report `REACHED` while settling outside it.
- `deadline_s` on `set_target_joints`, default 15 s: the goal ABORTS if the arm has not settled by then. An argument, not a constant, because reach, gains and payload decide what is reasonable. One that cannot expire (non-finite, zero, negative) raises `invalid_argument`.
- `state()` may be called while a move is in flight, as polling for the outcome requires.

### Changed
- **Breaking.** `set_target_joints` drops `asynchronous` and never blocks. For the old synchronous behaviour, poll `goal()` until it leaves `IN_FLIGHT` and raise on `ABORTED`. Blocking inside the library stopped the caller's own loop from clearing robot errors, so a reflex mid-move went uncleared and the move could never finish.
- **Breaking.** `SoftwareImpedance` steps the reference to every target and lets the impedance law pull the arm in; Ruckig shaping there was the old synchronous path. `InternalImpedance` still shapes a Ruckig trajectory.
- Every target arms a goal, streamed ones included.

### Removed
- **Breaking.** `move_to_joints(q)` — `set_target_joints` does exactly this.
- **Breaking.** `GoalStatus.SUPERSEDED` — only the move in flight has a status, so nothing ever observed the replacement.

### Fixed
- An aborted goal carries libfranka's own text (`Move command aborted: motion aborted by reflex! ["cartesian_reflex"]`) rather than a generic message; the dying thread's exception was previously printed and discarded. The stderr line stays as a second record.
- A move commanded while the robot holds an error settles ABORTED naming that error, instead of starting a control thread libfranka rejects on its first tick. Clearing stays the caller's decision.
- A move that arrives on the tick its deadline expires reports `REACHED` — arrival is tested first.
- A rejected target stops the arm, which used to keep driving toward the superseded one while the goal read ABORTED.
- `stop()`, `recover_from_errors()` and a control-mode change settle an in-flight move ABORTED, not `REACHED`.
- An older trajectory can no longer settle the goal that replaced it; each move carries an id and a settle that does not name the move in flight is ignored.

## [0.6.2] - 2026-07-26

### Added
- `Desk.reboot(wait=...)` — with `wait`, block until the control box has dropped off the network and its safety controller has settled (`Work`, a `Recovery` with an acknowledgeable error, or a `SafetyError` a reboot did not clear — which the caller re-raises as `SafetyControllerError`; ~40s), so a caller can immediately open a fresh session; raises `TimeoutError` if it never goes down or never settles. Waiting only for the web API to answer returns too early — the controller is still arming and refuses a brake-unlock (424).
- `SafetyControllerError` — raised by `Desk.prepare()` for the unrecoverable `SafetyError` controller state, carrying the active `reasons`, so callers can catch it precisely and drive the required control-box reboot. Subclasses `RuntimeError`, so existing handlers keep working.

## [0.6.1] - 2026-07-20

### Added
- `Desk.reboot()` — reboot the control box over the Desk web API. Authenticates on its own and needs no robot control, so it is usable outside the context manager (a crashed session's stranded control token makes `__enter__` refuse). The box is unreachable for ~40s afterwards.

### Fixed
- `Desk.prepare()` detects the unrecoverable `SafetyError` controller state (e.g. `nonRecoverableSafetyError`, a per-joint safety fault) up front and raises naming the active reasons and the required control-box reboot, instead of failing later with an opaque 500 from the recoverable-error acknowledge endpoint, which Desk refuses in that state.

## [0.6.0] - 2026-07-17

### Added
- Control modes: `InternalImpedance(k_theta)` (built-in joint impedance controller, Ruckig-shaped references — previous behavior) and `SoftwareImpedance(kq, kqd, kx, kxd)` (polymetis hybrid impedance law `tau = (J^T Kx J + Kq)(q_d - q) - (J^T Kxd J + Kqd) dq + coriolis` over the torque interface, `limit_rate` on, 100 Hz cutoff — DROID execution semantics). `Robot` applies the initial mode in its constructor; `set_control_mode()` applies a mode with the least interruption the change allows — an equal mode is a no-op, a gains-only `SoftwareImpedance` change reaches the running torque loop without interrupting motion, and any other change stops the control loop so the next motion command starts the matching one. The mode structs compare by value (Python `==` included). Under `SoftwareImpedance`, async `set_target_joints` steps the reference instantly; sync calls shape it with Ruckig, tracked by the same law, and block until the measured joints settle near the reference (1 s cap). Defaults are the factory stiffness and DROID's polymetis gains.
- Expose `q_d` (commanded reference; under `SoftwareImpedance` the loop's stepped/shaped reference), `tau_J` (measured joint torques), `tau_J_d` (commanded torque after rate limiting/filtering, gravity-free), and `time` (controller clock) on `State` — all fields reported from the same control tick.
- `zero_jacobian(q)` and `coriolis(q, dq)` — the exact model terms the torque loop uses, for offline validation of a logged trace against the law.
- Mode gains are validated at construction and read-only afterwards: `k_theta` strictly positive; `SoftwareImpedance` takes either no gains (DROID's deployed values) or all four together, each half (joint `kq`/`kqd`, Cartesian `kx`/`kxd`) entirely zero — disabled — or strictly positive, with at least one half active. `set_target_joints` rejects non-finite targets.

### Removed
- `set_joint_impedance` — joint stiffness is owned by the `InternalImpedance` control mode; pass it to the `Robot` constructor or `set_control_mode()`.
- `set_cartesian_impedance` — it parameterizes the robot's internal *Cartesian* impedance controller, which this driver never activates (motion-generator sessions run in the default joint-impedance controller mode, and the torque loop bypasses internal impedance entirely), so the setting was dead configuration. If internal Cartesian control is ever wanted, it becomes a new `ControlMode` alternative owning that stiffness.

### Fixed
- A control thread that dies (reflex, exception) mid-goal now wakes a blocked synchronous `set_target_joints` caller, which raises instead of deadlocking or returning as if the target was reached.
- A failed Ruckig replan no longer leaves a stale/default trajectory in place — evaluating one fed NaN positions into libfranka ("lowpass-filter: … NaN") and killed the control thread. The previous plan keeps playing instead.
- An asynchronous target that supersedes a synchronous goal — still queued or already in flight — cancels it and releases the blocked caller instead of leaving it waiting for an unrelated goal.
- A target stranded by a dead control loop is cleared before the replacement loop starts, so its first ticks cannot move toward a stale goal.
- A synchronous target whose trajectory plan is rejected raises instead of reporting the goal reached at the old reference.

## [0.5.0] - 2026-07-10

### Added
- Expose `Robot.stop()` — ramp motion to a halt and join the joint control thread, so a session can stop control cleanly before deactivating the FCI.
- `positronic_franka.desk.Desk` — a Franka Desk web API client for headless control the FCI cannot perform: taking robot control, opening/closing the brakes, activating/deactivating the FCI, and running the TD2 safety self-test (acknowledging the overdue-test safety error first, the way Desk's "Acknowledge & Execute" does). Used as a context manager it takes control on entry and always releases it on exit, and refuses (rather than force-seizes) control held by another session.

## [0.4.0] - 2026-03-17

### Added
- Expose `get_robot_model()` — returns the robot's URDF with `F_T_EE` (flange-to-end-effector transform) baked in as a fixed joint, so the URDF matches the full kinematic chain used by the driver's runtime IK.

## [0.3.1] - 2026-02-17

### Added
- Expose `error_message` on `State` — string description of current error flags (e.g. `[cartesian_reflex]`)

### Fixed
- Replace fixed-timestep Ruckig updates with cumulative wall-clock timing (`TrajectoryGenerator`). Prevents velocity/acceleration discontinuity errors when control thread doesn't run at exactly 1kHz.

## [0.3.0] - 2025-11-05

### Changed
- **BREAKING**: Package now installs under `positronic_franka` namespace instead of `positronic.drivers.roboarm`
- This eliminates namespace package complexity and makes the package structure cleaner and more maintainable
- Import path changed from `from positronic.drivers.roboarm import _franka` to `import positronic_franka._franka`

## [0.2.2] - 2025-10-23

### Fixed
- Normalise quaternion before solving IK. Minor performance optimisation.

## [0.2.1] - 2025-10-12

### Added
- Implement IK that respects robot limits in a hard way.

### Fixed
- Fix control thread restart after reflex abort

## [0.2.0] - 2025-10-07

### Added
- Extend `State` with `error` flag and `ee_wrench` vector.
