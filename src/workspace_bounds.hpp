#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <stdexcept>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <shared_kinematics/shared_kinematics.hpp>

namespace positronic_franka {

// A real desk or wall (kSurface), or a line that an operator chose (kVirtual).
using SideKind = shared_kinematics::SideKind;

// One plane of the workspace box, in the rig frame: a point x is inside when n . x + d >= 0, with n of unit length.
// pad_allowance and rigid_allowance are how far past the side a finger pad and a rigid part may go, in metres; a
// negative allowance is a margin that the part keeps inside the side.
using Side = shared_kinematics::Plane;

// The key under which the robot state counts the targets that the self-collision clip shortened. No side takes it.
inline const std::string SELF_COLLISION_KEY = "self";

// How far a normal or a rotation may be from unit length or orthonormal.
constexpr double WORKSPACE_BOUNDS_UNIT_TOLERANCE = 1e-6;

// The press cap of a box unless one is given, N. It sits under the force thresholds of the libfranka collision
// behaviour, which stay as the backstop.
constexpr double DEFAULT_PRESS_CAP = 10.0;

// The sides of the workspace box, the pose of the arm base in the rig frame, the touch speed: the most speed, m/s, at
// which a pad that may pass a side meets it, and the press cap: the most force, N, with which the torque loop presses a
// pad past a side. The sides are kept in the order of their names, so the hash does not depend on the order in which
// the caller gives them.
class WorkspaceBounds {
 public:
  explicit WorkspaceBounds(std::vector<Side> sides, const Eigen::Matrix4d& base_pose = Eigen::Matrix4d::Identity(),
                           double touch_speed = shared_kinematics::GuardParams{}.touch_speed,
                           double press_cap = DEFAULT_PRESS_CAP)
      : sides_(std::move(sides)), base_pose_(base_pose), touch_speed_(touch_speed), press_cap_(press_cap) {
    std::sort(sides_.begin(), sides_.end(), [](const Side& a, const Side& b) { return a.name < b.name; });
    validate_();
    hash_ = compute_hash_();
  }

  const std::vector<Side>& sides() const { return sides_; }
  // The arm base in the rig frame, T_rig_base.
  const Eigen::Matrix4d& base_pose() const { return base_pose_; }
  double touch_speed() const { return touch_speed_; }
  double press_cap() const { return press_cap_; }
  // 16 hex digits of the 64-bit FNV-1a hash of the names, the kinds, every number of the sides, the base pose, the
  // touch speed and the press cap.
  const std::string& hash() const { return hash_; }

 private:
  void validate_() const {
    if (sides_.empty()) throw std::invalid_argument("workspace bounds need at least one side; pass None for no bounds");
    for (std::size_t i = 0; i < sides_.size(); ++i) {
      const Side& side = sides_[i];
      if (side.name.empty()) throw std::invalid_argument("a side needs a name");
      if (side.name == SELF_COLLISION_KEY)
        throw std::invalid_argument("the side name '" + SELF_COLLISION_KEY + "' is reserved for self-collision");
      if (i > 0 && sides_[i - 1].name == side.name)
        throw std::invalid_argument("two sides have the name '" + side.name + "'");
      if (!side.n.allFinite() || std::abs(side.n.norm() - 1.0) > WORKSPACE_BOUNDS_UNIT_TOLERANCE)
        throw std::invalid_argument("the normal n of side '" + side.name + "' must be finite and of unit length");
      if (!std::isfinite(side.d) || !std::isfinite(side.pad_allowance) || !std::isfinite(side.rigid_allowance))
        throw std::invalid_argument("the offset d and the allowances of side '" + side.name + "' must be finite");
    }
    const Eigen::Matrix3d R = base_pose_.topLeftCorner<3, 3>();
    const bool rigid = base_pose_.allFinite() && base_pose_.row(3) == Eigen::RowVector4d(0, 0, 0, 1) &&
                       (R.transpose() * R - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() <=
                           WORKSPACE_BOUNDS_UNIT_TOLERANCE &&
                       R.determinant() > 0.0;
    if (!rigid) throw std::invalid_argument("base_pose must be a finite rigid transform (4x4, last row 0 0 0 1)");
    if (!std::isfinite(touch_speed_) || !(touch_speed_ > 0.0))
      throw std::invalid_argument("the touch speed must be finite and more than 0");
    if (!std::isfinite(press_cap_) || !(press_cap_ > 0.0))
      throw std::invalid_argument("the press cap must be finite and more than 0");
  }

  std::string compute_hash_() const {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto bytes = [&h](const void* data, std::size_t size) {
      const auto* p = static_cast<const unsigned char*>(data);
      for (std::size_t i = 0; i < size; ++i) h = (h ^ p[i]) * 0x100000001b3ULL;
    };
    const auto number = [&bytes](double v) {
      v += 0.0;  // -0.0 hashes as 0.0
      std::uint64_t bits = 0;
      std::memcpy(&bits, &v, sizeof bits);
      bytes(&bits, sizeof bits);
    };
    for (const Side& side : sides_) {
      const std::uint64_t length = side.name.size();
      bytes(&length, sizeof length);
      bytes(side.name.data(), side.name.size());
      const unsigned char kind = side.kind == SideKind::kSurface ? 0 : 1;
      bytes(&kind, 1);
      for (int i = 0; i < 3; ++i) number(side.n(i));
      number(side.d);
      number(side.pad_allowance);
      number(side.rigid_allowance);
    }
    for (int i = 0; i < 16; ++i) number(base_pose_(i));
    number(touch_speed_);
    number(press_cap_);
    static const char* digits = "0123456789abcdef";
    std::string out(16, '0');
    for (int i = 15; i >= 0; --i, h >>= 4) out[i] = digits[h & 0xf];
    return out;
  }

  std::vector<Side> sides_;
  Eigen::Matrix4d base_pose_;
  double touch_speed_;
  double press_cap_;
  std::string hash_;
};

// What the guard did since the last set_workspace_bounds, or since the start of the Robot.
struct GuardReport {
  // Per side, and SELF_COLLISION_KEY for self-collision: how many targets the guard shortened or braked there.
  std::map<std::string, std::uint64_t> bindings;
  // Per side, and SELF_COLLISION_KEY for the self pairs: how many times the IK held the tool there, short of the
  // commanded pose. A run of held targets counts once.
  std::map<std::string, std::uint64_t> ik_holds;
  // Per side: how many control-loop ticks that side slowed. The torque loop counts the side that slowed the reference
  // most; the position loop counts the side of its last step down while its velocity scale is below 1.
  std::map<std::string, std::uint64_t> slowed_ticks;
  // Per side: the deepest that a bounded part went past its floor at that side, from the measured joints, m. A pad
  // counts only past the pad allowance of its side, in both control loops. A side that no part passed has no entry.
  std::map<std::string, double> deepest;
  // Per side: how many torque-loop ticks the press cap held the reference back from a pad past that side.
  std::map<std::string, std::uint64_t> pressed_ticks;
  // Per side: the most force with which the torque loop pressed a pad past that side, N, as the spring of the law
  // gives it. A side that no pad was pressed past has no entry.
  std::map<std::string, double> peak_press;
};

// The counts of a GuardReport in storage sized for its keys at the start, so that a control tick counts with no heap
// allocation. The keys are the sides of the bounds and SELF_COLLISION_KEY.
class GuardCounts {
 public:
  explicit GuardCounts(const std::optional<WorkspaceBounds>& bounds = std::nullopt) {
    if (bounds)
      for (const Side& side : bounds->sides()) keys_.push_back(side.name);
    keys_.push_back(SELF_COLLISION_KEY);
    bindings_.assign(keys_.size(), 0);
    ik_holds_.assign(keys_.size(), 0);
    slowed_ticks_.assign(keys_.size(), 0);
    deepest_.assign(keys_.size(), 0.0);
    pressed_ticks_.assign(keys_.size(), 0);
    peak_press_.assign(keys_.size(), 0.0);
  }

  void count_binding(std::string_view key) { ++bindings_[at_(key)]; }
  // Takes the keys that hold the IK answer of a new target, none for a joint target. A key that did not hold the
  // target before starts a hold.
  void count_ik_holds(const std::vector<std::string>& held_by) {
    for (const std::string& key : held_by)
      if (std::find(held_by_.begin(), held_by_.end(), key) == held_by_.end()) ++ik_holds_[at_(key)];
    held_by_ = held_by;
  }
  void count_slowed(std::string_view side) { ++slowed_ticks_[at_(side)]; }
  void record_depth(std::string_view side, double past_floor) {
    if (!(past_floor > 0.0)) return;
    double& deepest = deepest_[at_(side)];
    deepest = std::max(deepest, past_floor);
  }

  void count_pressed(std::string_view side) { ++pressed_ticks_[at_(side)]; }
  void record_press(std::string_view side, double press) {
    if (!(press > 0.0)) return;
    double& peak = peak_press_[at_(side)];
    peak = std::max(peak, press);
  }

  // The report, with an entry for each key that a count reached.
  GuardReport report() const {
    GuardReport out;
    for (std::size_t i = 0; i < keys_.size(); ++i) {
      if (bindings_[i] > 0) out.bindings.emplace(keys_[i], bindings_[i]);
      if (ik_holds_[i] > 0) out.ik_holds.emplace(keys_[i], ik_holds_[i]);
      if (slowed_ticks_[i] > 0) out.slowed_ticks.emplace(keys_[i], slowed_ticks_[i]);
      if (deepest_[i] > 0.0) out.deepest.emplace(keys_[i], deepest_[i]);
      if (pressed_ticks_[i] > 0) out.pressed_ticks.emplace(keys_[i], pressed_ticks_[i]);
      if (peak_press_[i] > 0.0) out.peak_press.emplace(keys_[i], peak_press_[i]);
    }
    return out;
  }

 private:
  std::size_t at_(std::string_view key) const {
    for (std::size_t i = 0; i < keys_.size(); ++i)
      if (keys_[i] == key) return i;
    throw std::invalid_argument("the guard report has no key '" + std::string(key) + "'");
  }

  std::vector<std::string> keys_;
  std::vector<std::uint64_t> bindings_;
  std::vector<std::uint64_t> ik_holds_;
  // The keys that hold the IK answer of the last target.
  std::vector<std::string> held_by_;
  std::vector<std::uint64_t> slowed_ticks_;
  std::vector<double> deepest_;
  std::vector<std::uint64_t> pressed_ticks_;
  std::vector<double> peak_press_;
};

}  // namespace positronic_franka
