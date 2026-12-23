#pragma once

// A stand-in for the part of libfranka that src/robot.hpp uses. The control call ticks at 1 ms on a
// joint model with no dynamics, and a test can pause it inside the call, as a lost link does, or tick it by hand.
// The model serves a constant Jacobian by default, and the FR3 flange kinematics when a test asks for them.
// A joint position call that starts while the joints move ends with the reflex that the robot reports for it.
// A test can end a running control call with a reflex, as a ControlException with the record of its last ticks.
// A test can put a desk under the tip of the gripper: the arm then holds a joint position command as a spring, and the
// external wrench reads the force on the desk.
// The Robot constructor raises the calling thread to the top SCHED_FIFO priority where the process may, as libfranka
// 0.21 does with kIgnore. The robot model holds the joint speed curve of the shared kinematics FR3 table by default.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <pthread.h>
#include <sched.h>
#include <time.h>

#include <Eigen/Geometry>

#include "../../fr3_robot_model.hpp"
#include "fr3_speed_limits.hpp"

namespace franka {

enum class RealtimeConfig { kEnforce, kIgnore };
enum class Frame { kJoint1, kFlange, kEndEffector, kStiffness };
enum class RobotMode { kOther, kIdle, kMove, kGuiding, kReflex, kUserStopped, kAutomaticErrorRecovery };
enum class ControllerMode { kJointImpedance, kCartesianImpedance };

class Duration {
 public:
  Duration() = default;
  explicit Duration(std::uint64_t milliseconds) : ms_(milliseconds) {}
  double toSec() const { return static_cast<double>(ms_) / 1000.0; }
  std::uint64_t toMSec() const { return ms_; }
  Duration& operator+=(const Duration& d) {
    ms_ += d.ms_;
    return *this;
  }

 private:
  std::uint64_t ms_ = 0;
};

class Errors {
 public:
  explicit operator bool() const { return !text_.empty(); }
  explicit operator std::string() const { return text_; }

 private:
  std::string text_;
};

struct RobotState {
  std::array<double, 7> q{0.0, -0.8, 0.0, -2.3, 0.0, 1.6, 0.8};
  std::array<double, 7> dq{};
  std::array<double, 7> q_d{0.0, -0.8, 0.0, -2.3, 0.0, 1.6, 0.8};
  std::array<double, 7> ddq_d{};
  std::array<double, 7> tau_J{};
  std::array<double, 7> tau_J_d{};
  std::array<double, 7> tau_ext_hat_filtered{};
  std::array<double, 16> O_T_EE{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  std::array<double, 16> F_T_EE{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  std::array<double, 6> K_F_ext_hat_K{};
  std::array<double, 6> O_F_ext_hat_K{};
  Duration time;
  double control_command_success_rate = 0.0;
  Errors current_errors;
  RobotMode robot_mode = RobotMode::kIdle;
};

struct Finishable {
  bool motion_finished = false;
};

struct JointPositions : Finishable {
  JointPositions(const std::array<double, 7>& joint_positions) : q(joint_positions) {}
  std::array<double, 7> q{};
};

struct Torques : Finishable {
  Torques(const std::array<double, 7>& torques) : tau_J(torques) {}
  std::array<double, 7> tau_J{};
};

// The commands of a tick, as libfranka logs them; the fake fills the one of its call.
struct RobotCommand {
  JointPositions joint_positions{std::array<double, 7>{}};
  Torques torques{std::array<double, 7>{}};
};

// The command of a tick and the robot state of the next tick.
struct Record {
  RobotState state;
  RobotCommand command;
};

struct Exception : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct ControlException : Exception {
  explicit ControlException(const std::string& what, std::vector<Record> record = {})
      : Exception(what), log(std::move(record)) {}
  const std::vector<Record> log;
};

namespace fake {

enum class Kinematics {
  // pose is the state's O_T_EE, and joint 1 moves every frame 0.5 m/rad along x.
  kConstant,
  // pose and zeroJacobian are those of the FR3 flange at the state's q, for every frame.
  kFr3,
};

inline std::atomic<Kinematics>& kinematics_setting() {
  static std::atomic<Kinematics> setting{Kinematics::kConstant};
  return setting;
}

inline Kinematics kinematics() { return kinematics_setting().load(); }

// The FR3 flange pose and its zero Jacobian (linear rows first), column-major as libfranka's, from Franka's
// modified DH parameters.
struct Fr3Flange {
  std::array<double, 16> pose;
  std::array<double, 42> zero_jacobian;
};

inline Fr3Flange fr3_flange(const std::array<double, 7>& q) {
  constexpr double kHalfPi = 1.57079632679489661923;
  constexpr std::array<double, 8> a = {0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0};
  constexpr std::array<double, 8> d = {0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107};
  constexpr std::array<double, 8> alpha = {0, -kHalfPi, kHalfPi, kHalfPi, -kHalfPi, kHalfPi, kHalfPi, 0};
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  std::array<Eigen::Vector3d, 7> axis, origin;
  for (int i = 0; i < 8; ++i) {
    T = T * Eigen::AngleAxisd(alpha[i], Eigen::Vector3d::UnitX()) * Eigen::Translation3d(a[i], 0, 0) *
        Eigen::AngleAxisd(i < 7 ? q[i] : 0.0, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(0, 0, d[i]);
    if (i < 7) {
      axis[i] = T.linear().col(2);
      origin[i] = T.translation();
    }
  }
  Fr3Flange out{};
  Eigen::Map<Eigen::Matrix4d>(out.pose.data()) = T.matrix();
  Eigen::Map<Eigen::Matrix<double, 6, 7>> J(out.zero_jacobian.data());
  for (int i = 0; i < 7; ++i) {
    J.block<3, 1>(0, i) = axis[i].cross(T.translation() - origin[i]);
    J.block<3, 1>(3, i) = axis[i];
  }
  return out;
}

}  // namespace fake

class Model {
 public:
  std::array<double, 16> pose(Frame, const RobotState& s) const {
    return fake::kinematics() == fake::Kinematics::kFr3 ? fake::fr3_flange(s.q).pose : s.O_T_EE;
  }
  // Column-major 6x7, as libfranka's. kConstant: joint 1 moves every frame 0.5 m/rad along x, and no joint turns it.
  std::array<double, 42> zeroJacobian(Frame, const RobotState& s) const {
    if (fake::kinematics() == fake::Kinematics::kFr3) return fake::fr3_flange(s.q).zero_jacobian;
    std::array<double, 42> J{};
    J[0] = JOINT_1_LEVER_ARM_M;
    return J;
  }
  static constexpr double JOINT_1_LEVER_ARM_M = 0.5;
  std::array<double, 7> coriolis(const RobotState&) const { return {}; }
};

namespace fake {

// Franka starts a joint trajectory with q = q_c and dq_c = 0 (Control Interface Specification, initial trajectory
// requirements). A joint that moves at v while the first command holds still steps its speed by v in one 1 ms tick:
// an acceleration of v / 1 ms, past the 10 rad/s^2 of FR3 when v > 0.01 rad/s.
constexpr double MOTION_START_SPEED_LIMIT = 0.01;  // rad/s
// The text of libfranka's exception when the robot stops a joint position motion at its start, as a rig logs it.
constexpr const char* MOTION_START_REFLEX =
    "libfranka: Move command aborted: motion aborted by reflex! "
    "[\"joint_motion_generator_velocity_discontinuity\", \"joint_motion_generator_acceleration_discontinuity\"]";

// The text of libfranka's exception when a read gets no state from the robot.
constexpr const char* LOST_READ = "libfranka: UDP receive: Timeout";

// The ticks that libfranka keeps in the record of a ControlException, at its default log size.
constexpr std::size_t RECORD_TICKS = 50;

// A desk under the tip, a point on the flange z axis. The arm holds the tip with its joint stiffness, a mass and a
// damping ratio, so a tip that meets the desk presses on it as an arm on its joint springs does.
struct Desk {
  double height = 0.0;            // m, in the base frame
  double stiffness = 1e5;         // N/m, of the desk and the fingers together
  double reading_offset = 0.0;    // N, added to the press that the wrench reads
  std::size_t reading_delay = 0;  // ticks
  enum class Reading { kForce, kAllZero, kNan, kInfinite } reading = Reading::kForce;
  static constexpr double TIP = 0.155;         // m, from the flange
  static constexpr double ARM_MASS = 4.0;      // kg
  static constexpr double ARM_DAMPING = 0.7;   // of critical
  static constexpr double DESK_DAMPING = 0.1;  // of critical
};

// The one link every fake Robot uses. A test pauses it to stand for a control call stuck in libfranka.
class Link {
 public:
  void reset() {
    std::lock_guard<std::mutex> lk(mutex_);
    kinematics_setting().store(Kinematics::kConstant);
    state_ = RobotState{};
    desk_.reset();
    desk_forces_.fill(0.0);
    paused_ = false;
    drift_ = {};
    reads_before_failure_.reset();
    by_hand_ = false;
    ticks_left_ = 0;
    control_returns_ = 0;
    timing_ = false;
    torque_arm_ = nullptr;
    callback_cpu_s_.clear();
    recovery_held_ = false;
    motion_start_reflexes_ = 0;
    position_loop_limits_rate_ = false;
    control_call_scheduling_ = {SCHED_OTHER, 0};
    speed_curve_ = fr3_speed_limits();
    robot_model_reads_ = 0;
    reflex_after_ticks_.reset();
    reflex_reason_.clear();
    recorded_ticks_ = 0;
    cv_.notify_all();
  }
  // From now on the robot model holds `curve`, or with none no joint speed curve, as a system before 5.9.0 gives.
  void report_speed_curve(const std::optional<shared_kinematics::JointSpeedLimits>& curve) {
    std::lock_guard<std::mutex> lk(mutex_);
    speed_curve_ = curve;
  }
  // The URDF of the robot model.
  std::string robot_model() {
    std::lock_guard<std::mutex> lk(mutex_);
    ++robot_model_reads_;
    return fr3_robot_model(speed_curve_);
  }
  int robot_model_reads() {
    std::lock_guard<std::mutex> lk(mutex_);
    return robot_model_reads_;
  }
  // Puts the joints at `q` at rest with no control call, as where the arm stands when the link opens.
  void place(const std::array<double, 7>& q) {
    std::lock_guard<std::mutex> lk(mutex_);
    state_.q = state_.q_d = q;
    state_.dq = {};
    follow_kinematics_();
  }
  // From now on `desk` stands under the arm, until the next reset. Another call moves the desk, as closing fingers move
  // the tip.
  void put_desk(const Desk& desk) {
    std::lock_guard<std::mutex> lk(mutex_);
    if (!desk_) {
      tip_height_ = tip_target_ = tip_(state_.q).height;
      tip_speed_ = 0.0;
    }
    desk_ = desk;
    read_desk_();
  }
  // The stiffness, Nm/rad, with which the arm over a desk holds a joint position command.
  void set_joint_stiffness(const std::array<double, 7>& stiffness) {
    std::lock_guard<std::mutex> lk(mutex_);
    joint_stiffness_ = stiffness;
  }
  // The force of the tip on the desk now, N.
  double desk_force() {
    std::lock_guard<std::mutex> lk(mutex_);
    return desk_forces_[0];
  }
  // From now on `arm` moves the joints of the state by the torques of each tick, until the next reset. With none, the
  // joints of a torque call stand still.
  void move_by_torques(std::function<void(RobotState&, const std::array<double, 7>&)> arm) {
    std::lock_guard<std::mutex> lk(mutex_);
    torque_arm_ = std::move(arm);
  }
  // From now on the control call keeps the processor time of each callback, until the next reset.
  void time_callbacks() {
    std::lock_guard<std::mutex> lk(mutex_);
    timing_ = true;
    // Room for a minute of ticks, so that the record takes no heap memory in a tick.
    callback_cpu_s_.reserve(60000);
  }
  // The processor time of each callback since time_callbacks(), s.
  std::vector<double> callback_cpu_seconds() {
    std::lock_guard<std::mutex> lk(mutex_);
    return callback_cpu_s_;
  }
  // The kinematics of the model, until the next reset. With kFr3, O_T_EE follows q.
  void use_kinematics(Kinematics kinematics) {
    std::lock_guard<std::mutex> lk(mutex_);
    kinematics_setting().store(kinematics);
    follow_kinematics_();
  }
  // Puts the arm in `mode`, as a reflex does, until a control call, a recovery or the next reset.
  void set_mode(RobotMode mode) {
    std::lock_guard<std::mutex> lk(mutex_);
    state_.robot_mode = mode;
  }
  // From now on each state reads these measured and external joint torques and this external wrench.
  void load(const std::array<double, 7>& tau_J, const std::array<double, 7>& tau_ext,
            const std::array<double, 6>& wrench) {
    std::lock_guard<std::mutex> lk(mutex_);
    state_.tau_J = tau_J;
    state_.tau_ext_hat_filtered = tau_ext;
    state_.K_F_ext_hat_K = wrench;
  }
  // After `ticks` more ticks, the control call ends with a ControlException of `reason` and the record of its last
  // RECORD_TICKS ticks, and the arm in Reflex, as a reflex during a motion does.
  void reflex_after(int ticks, const std::string& reason) {
    std::lock_guard<std::mutex> lk(mutex_);
    reflex_after_ticks_ = ticks;
    reflex_reason_ = reason;
  }
  // Moves the joints at `dq` with no control call, as a hand guiding the arm does.
  void guide(const std::array<double, 7>& dq) {
    std::lock_guard<std::mutex> lk(mutex_);
    state_.dq = dq;
  }
  // From now on each readOnce moves the joints by `step` after it reads them, as a hand that pushes the arm between two
  // reads does, until the next reset.
  void drift_on_read(const std::array<double, 7>& step) {
    std::lock_guard<std::mutex> lk(mutex_);
    drift_ = step;
  }
  // After `reads` more reads, each readOnce throws LOST_READ, as a lost link does, until the next reset.
  void fail_reads_after(int reads) {
    std::lock_guard<std::mutex> lk(mutex_);
    reads_before_failure_ = reads;
  }
  RobotState read_once() {
    std::lock_guard<std::mutex> lk(mutex_);
    if (reads_before_failure_) {
      if (*reads_before_failure_ == 0) throw std::runtime_error(LOST_READ);
      --*reads_before_failure_;
    }
    const RobotState read = state_;
    for (size_t i = 0; i < 7; ++i) state_.q[i] += drift_[i];
    follow_kinematics_();
    return read;
  }
  void pause() {
    std::lock_guard<std::mutex> lk(mutex_);
    paused_ = true;
  }
  void resume() {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      paused_ = false;
    }
    cv_.notify_all();
  }
  // From now on the control call ticks only when tick() lets it, until tick_freely() or the next reset.
  // Waits for a callback in flight, so the next callback is the first that tick() lets run.
  void tick_by_hand() {
    std::unique_lock<std::mutex> lk(mutex_);
    by_hand_ = true;
    ticks_left_ = 0;
    cv_.wait(lk, [this] { return !in_callback_; });
  }
  void tick_freely() {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      by_hand_ = false;
      ticks_left_ = 0;
    }
    cv_.notify_all();
  }
  // Lets the control call tick `count` times, and returns when it has, or when the call has returned.
  void tick(int count) {
    std::unique_lock<std::mutex> lk(mutex_);
    ticks_left_ += count;
    cv_.notify_all();
    cv_.wait(lk, [this] { return ticks_left_ == 0 || !in_control_; });
    ticks_left_ = 0;
  }
  RobotState state() {
    std::lock_guard<std::mutex> lk(mutex_);
    return state_;
  }
  // From now on a recovery waits inside the call, as one does when the control box does not answer, until
  // release_recovery() or the next reset.
  void hold_recovery() {
    std::lock_guard<std::mutex> lk(mutex_);
    recovery_held_ = true;
  }
  void release_recovery() {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      recovery_held_ = false;
    }
    cv_.notify_all();
  }
  // Whether a recovery waits inside the call now.
  bool recovery_waits() {
    std::lock_guard<std::mutex> lk(mutex_);
    return recovery_waits_;
  }
  void recover() {
    std::unique_lock<std::mutex> lk(mutex_);
    recovery_waits_ = recovery_held_;
    cv_.wait(lk, [this] { return !recovery_held_; });
    recovery_waits_ = false;
    state_.robot_mode = RobotMode::kIdle;
  }
  int control_returns() {
    std::lock_guard<std::mutex> lk(mutex_);
    return control_returns_;
  }
  // How many joint position calls ended at their start because the joints moved.
  int motion_start_reflexes() {
    std::lock_guard<std::mutex> lk(mutex_);
    return motion_start_reflexes_;
  }
  // The limit_rate flag of the last joint position call. libfranka's rate limiter is its own code, so the fake keeps
  // only the flag.
  bool position_loop_limits_rate() {
    std::lock_guard<std::mutex> lk(mutex_);
    return position_loop_limits_rate_;
  }
  // The scheduling policy and priority of the thread of the last control call.
  std::pair<int, int> control_call_scheduling() {
    std::lock_guard<std::mutex> lk(mutex_);
    return control_call_scheduling_;
  }

  // A joint position call. It ends with MOTION_START_REFLEX, and the arm in Reflex, when a joint moves faster than
  // MOTION_START_SPEED_LIMIT at its start.
  void run_joint_positions(const std::function<JointPositions(const RobotState&, Duration)>& callback,
                           bool limit_rate) {
    {
      std::lock_guard<std::mutex> lk(mutex_);
      position_loop_limits_rate_ = limit_rate;
      for (const double speed : state_.dq) {
        if (std::abs(speed) > MOTION_START_SPEED_LIMIT) {
          ++motion_start_reflexes_;
          state_.robot_mode = RobotMode::kReflex;
          throw std::runtime_error(MOTION_START_REFLEX);
        }
      }
    }
    run<JointPositions>(callback);
  }

  template <typename Command>
  void run(const std::function<Command(const RobotState&, Duration)>& callback) {
    Duration period(0);
    InControl in_control(*this);
    {
      int policy = SCHED_OTHER;
      sched_param param{};
      pthread_getschedparam(pthread_self(), &policy, &param);
      std::lock_guard<std::mutex> lk(mutex_);
      control_call_scheduling_ = {policy, param.sched_priority};
    }
    while (true) {
      RobotState tick;
      // Whether tick() let this tick run; a switch to hand ticking during the callback counts no tick.
      bool granted = false;
      {
        std::unique_lock<std::mutex> lk(mutex_);
        cv_.wait(lk, [this] { return !paused_ && (!by_hand_ || ticks_left_ > 0); });
        tick = state_;
        granted = by_hand_;
        in_callback_ = true;
      }
      const double started_s = thread_cpu_seconds_();
      const Command cmd = callback(tick, period);
      const double took_s = thread_cpu_seconds_() - started_s;
      bool by_hand = false;
      std::optional<ControlException> reflex;
      {
        std::lock_guard<std::mutex> lk(mutex_);
        if (timing_) callback_cpu_s_.push_back(took_s);
        apply_(cmd);
        state_.time += Duration(1);
        record_(cmd);
        by_hand = by_hand_;
        if (by_hand && granted) --ticks_left_;
        in_callback_ = false;
        if (reflex_after_ticks_ && --*reflex_after_ticks_ <= 0) reflex.emplace(end_with_reflex_());
      }
      cv_.notify_all();
      if (reflex) throw *reflex;
      if (cmd.motion_finished) break;
      period = Duration(1);
      if (!by_hand) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::lock_guard<std::mutex> lk(mutex_);
    ++control_returns_;
  }

 private:
  // Marks the control call for tick(), starts its record, and puts the arm in Move for the call and in Idle after it,
  // also when the callback throws. A reflex leaves the arm in Reflex.
  class InControl {
   public:
    explicit InControl(Link& link) : link_(link) {
      std::lock_guard<std::mutex> lk(link_.mutex_);
      link_.in_control_ = true;
      link_.state_.robot_mode = RobotMode::kMove;
      link_.state_.control_command_success_rate = 1.0;
      link_.recorded_ticks_ = 0;
    }
    ~InControl() {
      {
        std::lock_guard<std::mutex> lk(link_.mutex_);
        link_.in_control_ = false;
        link_.in_callback_ = false;
        if (link_.state_.robot_mode == RobotMode::kMove) link_.state_.robot_mode = RobotMode::kIdle;
        // Between two control calls the controller of the control box holds the arm at rest.
        if (link_.desk_) {
          link_.state_.dq.fill(0.0);
          link_.tip_speed_ = 0.0;
        }
      }
      link_.cv_.notify_all();
    }

   private:
    Link& link_;
  };

  struct Tip {
    double height;
    Eigen::Matrix<double, 7, 1> gradient;  // of the height, in the joints
  };
  static Tip tip_(const std::array<double, 7>& q) {
    const Fr3Flange flange = fr3_flange(q);
    const Eigen::Map<const Eigen::Matrix4d> T(flange.pose.data());
    const Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(flange.zero_jacobian.data());
    const Eigen::Vector3d r = Desk::TIP * T.block<3, 1>(0, 2);
    Tip out{T(2, 3) + r.z(), {}};
    for (int j = 0; j < 7; ++j) out.gradient(j) = J(2, j) + J.block<3, 1>(3, j).cross(r).z();
    return out;
  }
  // One tick of the arm on its joint springs, with its tip over the desk.
  void apply_on_desk_(const JointPositions& cmd) {
    constexpr int kSteps = 20;
    constexpr double kDt = 1e-3 / kSteps;
    const Tip commanded = tip_(cmd.q);
    const Eigen::Matrix<double, 7, 1> bend =
        commanded.gradient.cwiseQuotient(Eigen::Map<const Eigen::Matrix<double, 7, 1>>(joint_stiffness_.data()));
    const double compliance = commanded.gradient.dot(bend);
    const double damping = 2.0 * Desk::ARM_DAMPING * std::sqrt(Desk::ARM_MASS / compliance);
    const double desk_damping = 2.0 * Desk::DESK_DAMPING * std::sqrt(Desk::ARM_MASS * desk_->stiffness);
    const double target_speed = (commanded.height - tip_target_) / 1e-3;
    double force = 0.0;
    for (int i = 0; i < kSteps; ++i) {
      tip_target_ += target_speed * kDt;
      const double depth = desk_->height - tip_height_;
      force = depth > 0.0 ? std::max(0.0, desk_->stiffness * depth - desk_damping * tip_speed_) : 0.0;
      tip_speed_ += kDt / Desk::ARM_MASS *
                    ((tip_target_ - tip_height_) / compliance + damping * (target_speed - tip_speed_) + force);
      tip_height_ += kDt * tip_speed_;
    }
    for (int j = 0; j < 7; ++j) {
      const double q = cmd.q[j] + bend(j) / compliance * (tip_height_ - commanded.height);
      state_.dq[j] = (q - state_.q[j]) / 1e-3;
      state_.q[j] = q;
    }
    state_.q_d = cmd.q;
    std::rotate(desk_forces_.rbegin(), desk_forces_.rbegin() + 1, desk_forces_.rend());
    desk_forces_[0] = force;
    read_desk_();
  }
  // The wrench of the robot on the desk: a press is down. A small side force keeps a free tip from an all-zero wrench.
  void read_desk_() {
    const double press = desk_forces_[std::min(desk_->reading_delay, desk_forces_.size() - 1)] + desk_->reading_offset;
    state_.O_F_ext_hat_K = {0.1, 0.0, -press, 0.0, 0.0, 0.0};
    if (desk_->reading == Desk::Reading::kAllZero) state_.O_F_ext_hat_K.fill(0.0);
    if (desk_->reading == Desk::Reading::kNan) state_.O_F_ext_hat_K.fill(std::nan(""));
    if (desk_->reading == Desk::Reading::kInfinite) state_.O_F_ext_hat_K.fill(std::numeric_limits<double>::infinity());
  }

  void apply_(const JointPositions& cmd) {
    if (desk_) {
      apply_on_desk_(cmd);
      follow_kinematics_();
      return;
    }
    for (size_t i = 0; i < 7; ++i) {
      state_.dq[i] = (cmd.q[i] - state_.q[i]) / 1e-3;
      state_.q[i] = state_.q_d[i] = cmd.q[i];
    }
    follow_kinematics_();
  }
  void follow_kinematics_() {
    if (kinematics() == Kinematics::kFr3) state_.O_T_EE = fr3_flange(state_.q).pose;
  }
  void apply_(const Torques& cmd) {
    if (!torque_arm_) return;
    torque_arm_(state_, cmd.tau_J);
    follow_kinematics_();
  }
  // Keeps the command of a tick and the state after it in the record, which holds the last RECORD_TICKS ticks.
  template <typename Command>
  void record_(const Command& cmd) {
    Record& row = record_rows_[recorded_ticks_ % RECORD_TICKS];
    row.state = state_;
    if constexpr (std::is_same_v<Command, JointPositions>) {
      row.command.joint_positions = cmd;
    } else {
      row.command.torques = cmd;
    }
    ++recorded_ticks_;
  }
  // The exception of a reflex, with the record oldest first. libfranka gives the last tick a success rate of 0.
  ControlException end_with_reflex_() {
    const std::size_t rows = std::min(recorded_ticks_, RECORD_TICKS);
    std::vector<Record> rows_in_order;
    for (std::size_t k = recorded_ticks_ - rows; k < recorded_ticks_; ++k)
      rows_in_order.push_back(record_rows_[k % RECORD_TICKS]);
    rows_in_order.back().state.control_command_success_rate = 0.0;
    reflex_after_ticks_.reset();
    recorded_ticks_ = 0;
    state_.robot_mode = RobotMode::kReflex;
    return ControlException(reflex_reason_, std::move(rows_in_order));
  }
  // The processor time of the calling thread, so that a wait for the CPU on a busy machine does not count.
  static double thread_cpu_seconds_() {
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return static_cast<double>(t.tv_sec) + 1e-9 * static_cast<double>(t.tv_nsec);
  }

  std::mutex mutex_;
  std::condition_variable cv_;
  RobotState state_;
  std::optional<Desk> desk_;
  // The force of the last ticks, newest first.
  std::array<double, 64> desk_forces_{};
  std::array<double, 7> joint_stiffness_{};
  double tip_height_ = 0.0;
  double tip_target_ = 0.0;
  double tip_speed_ = 0.0;
  bool paused_ = false;
  std::array<double, 7> drift_{};
  std::optional<int> reads_before_failure_;
  bool by_hand_ = false;
  int ticks_left_ = 0;
  bool in_control_ = false;
  bool in_callback_ = false;
  int control_returns_ = 0;
  bool timing_ = false;
  bool recovery_held_ = false;
  bool recovery_waits_ = false;
  std::vector<double> callback_cpu_s_;
  std::function<void(RobotState&, const std::array<double, 7>&)> torque_arm_;
  int motion_start_reflexes_ = 0;
  bool position_loop_limits_rate_ = false;
  std::pair<int, int> control_call_scheduling_{SCHED_OTHER, 0};
  std::optional<shared_kinematics::JointSpeedLimits> speed_curve_ = fr3_speed_limits();
  int robot_model_reads_ = 0;
  std::optional<int> reflex_after_ticks_;
  std::string reflex_reason_;
  std::array<Record, RECORD_TICKS> record_rows_{};
  std::size_t recorded_ticks_ = 0;
};

inline Link& link() {
  static Link l;
  return l;
}

}  // namespace fake

class Robot {
 public:
  Robot(const std::string&, RealtimeConfig) {
    sched_param param{};
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
  }
  Model loadModel() { return Model{}; }
  RobotState readOnce() { return fake::link().read_once(); }
  // The defaults are libfranka's.
  void control(std::function<JointPositions(const RobotState&, Duration)> callback,
               ControllerMode = ControllerMode::kJointImpedance, bool limit_rate = false, double = 100.0) {
    fake::link().run_joint_positions(callback, limit_rate);
  }
  void control(std::function<Torques(const RobotState&, Duration)> callback, bool, double) {
    fake::link().run<Torques>(callback);
  }
  void setJointImpedance(const std::array<double, 7>& stiffness) { fake::link().set_joint_stiffness(stiffness); }
  void automaticErrorRecovery() { fake::link().recover(); }
  void setCollisionBehavior(const std::array<double, 7>&, const std::array<double, 7>&, const std::array<double, 7>&,
                            const std::array<double, 7>&, const std::array<double, 6>&, const std::array<double, 6>&,
                            const std::array<double, 6>&, const std::array<double, 6>&) {}
  void setLoad(double, const std::array<double, 3>&, const std::array<double, 9>&) {}
  std::string getRobotModel() { return fake::link().robot_model(); }
};

}  // namespace franka
