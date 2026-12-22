// Checks arm_model_from in arm_model_from.hpp on arm models that shared_kinematics.load_arm builds, and the guard that
// the robot makes of such a model. Needs Eigen, the headers of the shared kinematics core, the vendored pybind11, and
// a Python with the shared-kinematics package of the same core. Its argument is the FR3 URDF of the core
// (data/fr3.urdf). The arm-model job of .github/workflows/tests.yaml builds it.

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <pybind11/embed.h>

#include "arm_guards.hpp"
#include "arm_model_from.hpp"
#include "fr3_flange.hpp"

namespace {

namespace py = pybind11;
namespace sk = shared_kinematics;
using positronic_franka::arm_model_from;
using positronic_franka::make_arm_guards;
using positronic_franka::Vector7d;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

std::string fr3_urdf;

// The FR3 with a 2F-85 gripper and a wrist camera on link 7 whose self pairs keep `self_clearance`, in m.
py::object fr3_with_wrist_camera(double self_clearance = 0.005) {
  py::dict scope;
  scope["urdf"] = fr3_urdf;
  scope["self_clearance"] = self_clearance;
  py::exec(R"(
import shared_kinematics as sk
camera = sk.Attachment(name='wrist_camera', mount_type='camera', link='link7', a=(0.05, -0.065, 0.107),
                       b=(0.05, 0.065, 0.107), radius=0.023, self_clearance=self_clearance)
model = sk.load_arm(urdf, sk.arm_table('fr3'), sk.gripper_table('robotiq_2f85'), [camera], gripper_self_pairs=True)
)",
           scope);
  return scope["model"];
}

// The FR3 with a gripper whose table has finger hulls that move with the opening.
py::object fr3_with_moving_finger_hulls() {
  py::dict scope;
  scope["urdf"] = fr3_urdf;
  py::exec(R"(
import shared_kinematics as sk
model = sk.load_arm(urdf, sk.arm_table('fr3'), sk.gripper_table('linear_4310'))
)",
           scope);
  return scope["model"];
}

void each_body_keeps_its_hull_and_the_offsets_of_its_hull() {
  const py::object source = fr3_with_moving_finger_hulls();
  const sk::ArmModel model = arm_model_from(source);
  const py::list bodies = source.attr("bodies");
  check(model.bodies.size() == bodies.size(), "the model has another count of bodies");
  int moving = 0;
  for (std::size_t k = 0; k < model.bodies.size(); ++k) {
    const sk::Body& read = model.bodies[k];
    const std::string name = read.capsule.name;
    check(read.hull == bodies[k].attr("hull").cast<sk::PointRows>(), "the hull of " + name + " differs");
    const py::list rows = bodies[k].attr("hull_offsets");
    check(read.hull_offsets.size() == rows.size(), "the count of hull offsets of " + name + " differs");
    for (std::size_t i = 0; i < rows.size(); ++i)
      check(read.hull_offsets[i].opening == rows[i].attr("opening").cast<double>() &&
                read.hull_offsets[i].offset == rows[i].attr("offset").cast<Eigen::Vector3d>(),
            "a hull offset of " + name + " differs");
    moving += !rows.empty();
  }
  check(moving == 2, std::to_string(moving) + " bodies have hull offsets, not the 2 fingers");
}

// A home posture where the camera is 8.5 cm from link 5, closer than the 9 cm of the arm pairs.
Eigen::VectorXd home() {
  Eigen::VectorXd q(7);
  q << 0.0, -0.31, 0.0, -1.65, 0.0, 1.522, 0.0;
  return q;
}

int pair_index(const sk::ArmModel& model, const std::string& name) {
  for (std::size_t k = 0; k < model.self.pairs.size(); ++k)
    if (model.self.pairs[k].name == name) return static_cast<int>(k);
  throw Failure{"the model has no self pair " + name};
}

void each_self_pair_keeps_its_own_clearance() {
  const py::object source = fr3_with_wrist_camera();
  const sk::ArmModel model = arm_model_from(source);
  const py::list pairs = source.attr("self_collision").attr("pairs");
  check(model.self.pairs.size() == pairs.size(), "the model has another count of self pairs");
  int own = 0;
  for (std::size_t k = 0; k < model.self.pairs.size(); ++k) {
    const py::object clearance = pairs[k].attr("clearance");
    const std::optional<double>& read = model.self.pairs[k].clearance;
    const std::string name = model.self.pairs[k].name;
    if (clearance.is_none()) {
      check(!read, "self pair " + name + " has a clearance that the source does not have");
    } else {
      check(read && *read == clearance.cast<double>(), "self pair " + name + " lost its own clearance");
      ++own;
    }
  }
  check(own == 6, "the camera has " + std::to_string(own) + " self pairs with their own clearance, not 6");
  const sk::Guard guard(model, {}, positronic_franka::fr3_guard_params());
  check(guard.self_pair_limit(pair_index(model, "link5-wrist_camera")) == 0.005,
        "the guard does not hold link5-wrist_camera to 5 mm");
  check(guard.self_pair_limit(pair_index(model, "link1-link5")) == model.self.clearance,
        "the guard does not hold link1-link5 to the model clearance");
}

void a_model_with_no_pair_clearance_attribute_keeps_the_model_clearance() {
  py::dict scope;
  scope["model"] = fr3_with_wrist_camera();
  py::exec(R"(
from types import SimpleNamespace as Older
self = model.self_collision
pairs = [Older(name=p.name, a=p.a, b=p.b, parallel=p.parallel, gripper=p.gripper) for p in self.pairs]
older = Older(chain=model.chain, bodies=model.bodies, base_pose=model.base_pose,
              self_collision=Older(capsules=self.capsules, pairs=pairs, clearance=self.clearance))
)",
           scope);
  const sk::ArmModel model = arm_model_from(scope["older"]);
  for (const sk::SelfPair& pair : model.self.pairs) check(!pair.clearance, "self pair " + pair.name + " has a clearance");
}

void a_clip_from_a_few_microradians_off_home_to_home_is_not_bounded() {
  const sk::ArmModel model = arm_model_from(fr3_with_wrist_camera());
  const auto guards = make_arm_guards(model, std::nullopt, true);
  const sk::Guard& guard = *guards.target;
  const int camera = pair_index(model, "link5-wrist_camera");
  const double at_home = guard.distances(home()).pairs[static_cast<std::size_t>(camera)].clearance;
  check(at_home > 0.005 && at_home < model.self.clearance, "at home the camera is not between 5 mm and 9 cm of link5");
  std::mt19937 rng(0);
  std::normal_distribution<double> noise(0.0, 1e-6);
  int bounded = 0;
  for (int i = 0; i < 800; ++i) {
    Eigen::VectorXd from = home();
    for (int j = 0; j < 7; ++j) from[j] += noise(rng);
    const sk::ClipResult r = guard.clip(from, home());
    if (r.q != home() || r.self_bound) ++bounded;
  }
  check(bounded == 0, std::to_string(bounded) + " of 800 clips to home are bounded");
}

void a_move_that_brings_the_camera_nearer_link5_reaches_its_target() {
  const sk::ArmModel model = arm_model_from(fr3_with_wrist_camera());
  const auto guards = make_arm_guards(model, std::nullopt, true);
  const sk::Guard& guard = *guards.target;
  const auto camera = static_cast<std::size_t>(pair_index(model, "link5-wrist_camera"));
  Eigen::VectorXd target = home();
  target[6] -= 0.2;
  check(guard.distances(target).pairs[camera].clearance < guard.distances(home()).pairs[camera].clearance - 0.005,
        "the move does not bring the camera nearer link5");
  const sk::ClipResult r = guard.clip(home(), target);
  check(r.q == target && !r.self_bound, "the move stops short of its target");
}

// The IK guard of the model, from home to the flange pose at home: the joints and the flange miss in mm.
std::pair<Vector7d, double> ik_at_home(double self_clearance) {
  const sk::ArmModel model = arm_model_from(fr3_with_wrist_camera(self_clearance));
  const auto guards = make_arm_guards(model, std::nullopt, true);
  const Vector7d q0 = home();
  const Vector7d target = pose_wxyz(fr3_flange(q0).pose);
  const Vector7d q = positronic_franka::solve_pose_ik(fr3_flange, target, q0, positronic_franka::IK_MAX_JOINT_STEP,
                                                     *guards.ik).q;
  const double miss = (fr3_flange(q).pose.block<3, 1>(0, 3) - target.head<3>()).norm() * 1e3;
  std::cout << "  camera self_clearance " << self_clearance << " m: joints off home "
            << (q - q0).cwiseAbs().maxCoeff() << " rad, flange miss " << miss << " mm\n";
  return {q, miss};
}

double camera_to_link5(const Vector7d& q) {
  const sk::ArmModel model = arm_model_from(fr3_with_wrist_camera());
  const sk::Guard guard(model, {}, positronic_franka::fr3_guard_params());
  return guard.distances(q).pairs[static_cast<std::size_t>(pair_index(model, "link5-wrist_camera"))].clearance;
}

void the_ik_at_home_does_not_push_a_camera_pair_above_its_own_clearance_and_1_cm() {
  check(camera_to_link5(home()) > 0.005 + 0.01, "at home the camera is within 1 cm above its own clearance");
  const auto [q, miss] = ik_at_home(0.005);
  check((q - home()).cwiseAbs().maxCoeff() < 1e-9, "the IK moves the arm away from home");
  check(miss < 1e-6, "the flange misses its pose at home by " + std::to_string(miss) + " mm");
}

void the_ik_at_home_pushes_a_camera_pair_inside_its_own_clearance_and_1_cm() {
  check(camera_to_link5(home()) < 0.08 + 0.01, "at home the camera is not within 1 cm above 8 cm");
  const auto [q, miss] = ik_at_home(0.08);
  check(camera_to_link5(q) > camera_to_link5(home()) + 1e-4, "the IK does not push the camera away from link 5");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: test_arm_model_from <path of data/fr3.urdf of the shared kinematics core>\n";
    return 2;
  }
  std::ifstream file(argv[1]);
  std::stringstream text;
  text << file.rdbuf();
  fr3_urdf = text.str();
  if (fr3_urdf.empty()) {
    std::cerr << "cannot read " << argv[1] << "\n";
    return 2;
  }
  py::scoped_interpreter python;
  const std::vector<std::pair<std::string, std::function<void()>>> tests = {
      {"each_body_keeps_its_hull_and_the_offsets_of_its_hull", each_body_keeps_its_hull_and_the_offsets_of_its_hull},
      {"each_self_pair_keeps_its_own_clearance", each_self_pair_keeps_its_own_clearance},
      {"a_model_with_no_pair_clearance_attribute_keeps_the_model_clearance",
       a_model_with_no_pair_clearance_attribute_keeps_the_model_clearance},
      {"a_clip_from_a_few_microradians_off_home_to_home_is_not_bounded",
       a_clip_from_a_few_microradians_off_home_to_home_is_not_bounded},
      {"a_move_that_brings_the_camera_nearer_link5_reaches_its_target",
       a_move_that_brings_the_camera_nearer_link5_reaches_its_target},
      {"the_ik_at_home_does_not_push_a_camera_pair_above_its_own_clearance_and_1_cm",
       the_ik_at_home_does_not_push_a_camera_pair_above_its_own_clearance_and_1_cm},
      {"the_ik_at_home_pushes_a_camera_pair_inside_its_own_clearance_and_1_cm",
       the_ik_at_home_pushes_a_camera_pair_inside_its_own_clearance_and_1_cm},
  };
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      std::cout << "FAIL " << name << ": " << f.what << "\n";
      ++failed;
    } catch (const std::exception& e) {
      std::cout << "FAIL " << name << ": " << e.what() << "\n";
      ++failed;
    }
  }
  std::cout << tests.size() - static_cast<std::size_t>(failed) << " of " << tests.size() << " passed\n";
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
