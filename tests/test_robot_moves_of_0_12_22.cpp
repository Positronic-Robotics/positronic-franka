// Checks that a Robot with no joint_limit_margin moves the arm as positronic-franka 0.12.22 does, on the fake libfranka
// in tests/fake_franka. tests/data/moves_of_0_12_22.txt holds the output of `test_robot_moves_of_0_12_22 write` on the
// sources of 0.12.22. The robot-control-link job of .github/workflows/tests.yaml builds it.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <variant>
#include <vector>

#include "pads_below_the_gripper.hpp"
#include "robot.hpp"
#include "soft_arm.hpp"

namespace {

using positronic_franka::ControlMode;
using positronic_franka::InternalImpedance;
using positronic_franka::Robot;
using positronic_franka::SideKind;
using positronic_franka::SoftwareImpedance;
using positronic_franka::Vector7d;
using positronic_franka::WorkspaceBounds;

constexpr const char* RECORDED_TARGETS = "tests/data/teleop_joint_targets.txt";
constexpr const char* MOVES = "tests/data/moves_of_0_12_22.txt";
constexpr double PRESS_CAP = 5.0;  // N
// The two versions round in another order, rad. A build with fused multiply-add changes the plans by more.
constexpr double SAME = 2e-6;

struct TimedTarget {
  int ms;
  Vector7d q;
};

struct Stream {
  std::string name;
  // The first target is the start.
  std::vector<TimedTarget> targets;
  // The desk is this far over the lowest pad of the targets, m, and 10 mm under the pad at the start or lower.
  double desk;
  // One target of so many is compared.
  std::size_t each;
};

// The committed target when the next target comes, and the reference of the torque loop then. The command of the
// position loop inside a plan changes with the rounding of the compiler.
struct Row {
  std::string move;
  std::vector<double> joints;
};

Stream recorded() {
  std::ifstream in(RECORDED_TARGETS);
  if (!in) throw std::runtime_error("run this test from the root of the repository");
  Stream out{"recorded", {}, 0.02, 10};
  for (std::string line; std::getline(in, line);) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream row(line);
    TimedTarget target;
    row >> target.ms;
    for (int j = 0; j < 7; ++j) row >> target.q(j);
    out.targets.push_back(target);
  }
  return out;
}

// Targets around `start`, each joint up to `spread` rad from it.
Stream random_around(const std::string& name, const Vector7d& start, double spread) {
  std::mt19937 rng(7);
  const shared_kinematics::Chain chain = positronic_franka::fr3_arm_model().chain;
  Stream out{name, {{0, start}}, 1.0, 1};
  for (int i = 1; i <= 25; ++i) {
    Vector7d q = start;
    for (int j = 0; j < 7; ++j) q(j) += spread * (2.0 * static_cast<double>(rng()) / 4294967295.0 - 1.0);
    out.targets.push_back({3000 * i, q.cwiseMax(chain.lower_limits()).cwiseMin(chain.upper_limits())});
  }
  return out;
}

std::array<double, 7> array(const Vector7d& q) {
  std::array<double, 7> out;
  Eigen::Map<Vector7d>(out.data()) = q;
  return out;
}

// Plays `stream` on a desk, and adds a row for each compared target. Returns the ticks at which the press cap acts.
std::uint64_t play(const Stream& stream, const std::string& loop, const ControlMode& mode, std::vector<Row>& rows) {
  const WorkspaceBounds at_0({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), 0.0, 0.03, -0.005}});
  double lowest = 1e9;
  for (const TimedTarget& target : stream.targets) lowest = std::min(lowest, pad_height(at_0, target.q));
  const double side = std::min(lowest + stream.desk, pad_height(at_0, stream.targets[0].q) - 0.01);
  const WorkspaceBounds bounds({{"desk", SideKind::kSurface, Eigen::Vector3d::UnitZ(), -side, 0.03, -0.005}},
                               Eigen::Matrix4d::Identity(), 0.02, PRESS_CAP);
  franka::fake::Link& link = franka::fake::link();
  link.reset();
  link.use_kinematics(franka::fake::Kinematics::kFr3);
  link.place(array(stream.targets[0].q));
  SoftArm arm({{0.0, 0.0, 0.155}});
  arm.put({Eigen::Vector3d::UnitZ(), side, 2e4, 0.0});
  if (std::holds_alternative<SoftwareImpedance>(mode))
    link.move_by_torques(
        [&](franka::RobotState& state, const std::array<double, 7>& torque) { arm.move(state, torque); });
  Robot robot("fake", franka::RealtimeConfig::kIgnore, 0.2, mode, 60.0, bounds, true,
              fr3_with_pads_below_the_gripper());
  robot.set_target_joints(stream.targets[0].q);
  for (int i = 0; i < 5000 && !(robot.state().time > 0.0); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  link.tick_by_hand();
  for (std::size_t i = 1; i < stream.targets.size(); ++i) {
    robot.set_target_joints(stream.targets[i].q);
    link.tick(i + 1 < stream.targets.size() ? stream.targets[i + 1].ms - stream.targets[i].ms : 3000);
    if (i % stream.each) continue;
    const auto state = robot.state();
    Row row{loop + "-" + stream.name + "-" + std::to_string(i), {}};
    row.joints.assign(state.committed_target->begin(), state.committed_target->end());
    if (std::holds_alternative<SoftwareImpedance>(mode))
      row.joints.insert(row.joints.end(), state.q_d.begin(), state.q_d.end());
    rows.push_back(row);
  }
  const auto pressed = robot.state().guard.pressed_ticks;
  link.tick_freely();
  robot.stop();
  return pressed.count("desk") ? pressed.at("desk") : 0;
}

std::vector<Row> read_moves() {
  std::ifstream in(MOVES);
  if (!in) throw std::runtime_error("run this test from the root of the repository");
  std::vector<Row> out;
  for (std::string line; std::getline(in, line);) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream words(line);
    Row row;
    words >> row.move;
    for (double q; words >> q;) row.joints.push_back(q);
    out.push_back(row);
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  const Vector7d hand_down = Eigen::Map<const Vector7d>(HAND_DOWN.data());
  // Near the upper limit of joint 4.
  const Vector7d stretched = (Vector7d() << 0.0, 1.3, 0.0, -0.2, 0.0, 1.5, 0.785).finished();
  const SoftwareImpedance soft({40, 30, 50, 25, 35, 25, 10}, {4, 6, 5, 5, 3, 2, 1}, {400, 400, 400, 15, 15, 15},
                               {37, 37, 37, 2, 2, 2});
  std::vector<Row> rows;
  int failed = 0;
  for (const Stream& stream : {recorded(), random_around("random", hand_down, 0.15),
                               random_around("stretched", stretched, 0.1)}) {
    play(stream, "position", InternalImpedance{}, rows);
    for (const auto& [loop, mode] : {std::pair{"torque", SoftwareImpedance{}}, std::pair{"soft", soft}}) {
      const std::uint64_t pressed = play(stream, loop, mode, rows);
      std::cerr << loop << " " << stream.name << ": the press cap acts at " << pressed << " ticks\n";
      if (pressed > 100) continue;
      std::cout << "FAIL the press cap does not act in " << loop << "-" << stream.name << "\n";
      ++failed;
    }
  }
  if (argc > 1 && std::string(argv[1]) == "write") {
    std::cout << "# The move, and the committed target of 0.12.22, joints 1 .. 7 in rad. Then the reference of "
                 "the torque loop.\n";
    for (const Row& row : rows) {
      std::cout << row.move;
      for (const double q : row.joints) {
        char text[32];
        std::snprintf(text, sizeof text, " %.6f", q);
        std::cout << text;
      }
      std::cout << "\n";
    }
    return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  const std::vector<Row> before = read_moves();
  if (before.size() != rows.size()) {
    std::cout << "FAIL " << MOVES << " has " << before.size() << " moves, not " << rows.size() << "\n";
    return EXIT_FAILURE;
  }
  double most = 0.0;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const bool same_move = rows[i].move == before[i].move && rows[i].joints.size() == before[i].joints.size();
    double off = 0.0;
    for (std::size_t j = 0; same_move && j < rows[i].joints.size(); ++j)
      off = std::max(off, std::abs(rows[i].joints[j] - before[i].joints[j]));
    most = std::max(most, off);
    if (same_move && off <= SAME) continue;
    std::cout << "FAIL " << rows[i].move << " ends " << off << " rad from " << before[i].move << " of 0.12.22\n";
    ++failed;
  }
  std::cout << rows.size() << " moves, at most " << most << " rad from those of 0.12.22\n";
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
