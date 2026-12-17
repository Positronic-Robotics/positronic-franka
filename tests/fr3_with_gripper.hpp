#pragma once

#include <string>

#include <shared_kinematics/shared_kinematics.hpp>

#include "fr3_arm.hpp"

// The FR3 with bounded parts: the self-collision capsules of links 2 .. 7, a gripper body, and a pad point where
// the closed pads of a 2F-85 meet, 0.155 m along the flange z axis.
inline shared_kinematics::ArmModel fr3_with_gripper() {
  shared_kinematics::ArmModel model = positronic_franka::fr3_arm_model();
  for (const auto& c : model.self.capsules) model.bodies.push_back({c, shared_kinematics::Role::kRigid, c.link > 2});
  const int flange = positronic_franka::FR3_FLANGE_LINK;
  model.bodies.push_back({{"gripper", flange, {0, 0, 0.01}, {0, 0, 0.11}, 0.045}, shared_kinematics::Role::kRigid});
  model.bodies.push_back({{"pads", flange, {0, 0, 0.155}, {0, 0, 0.155}, 0.0}, shared_kinematics::Role::kPad});
  return model;
}

// fr3_arm_model() with the gripper capsule in the self pairs too: a gripper pair against each of FR3 links 0 .. 5,
// which are 2 or more joints from the flange.
inline shared_kinematics::ArmModel fr3_with_gripper_self_pairs() {
  shared_kinematics::ArmModel model = positronic_franka::fr3_arm_model();
  const int gripper = static_cast<int>(model.self.capsules.size());
  model.self.capsules.push_back({"gripper", positronic_franka::FR3_FLANGE_LINK, {0, 0, 0.01}, {0, 0, 0.11}, 0.045});
  for (int link = 1; link <= 6; ++link) {
    shared_kinematics::SelfPair pair{"link" + std::to_string(link - 1) + "-gripper", {}, {gripper},
                                     shared_kinematics::ParallelTest::kAngle, true};
    for (int i = 0; i < gripper; ++i)
      if (model.self.capsules[i].link == link) pair.a.push_back(i);
    if (!pair.a.empty()) model.self.pairs.push_back(pair);
  }
  return model;
}

// The elbow near its limit and the wrist folded: the gripper 3.6 cm from link 1, every arm pair above 0.10 m.
inline Eigen::Matrix<double, 7, 1> fr3_gripper_near_link1() {
  Eigen::Matrix<double, 7, 1> q;
  q << 0.153, -0.442, 0.096, -3.028, -0.076, 1.885, 0.897;
  return q;
}
