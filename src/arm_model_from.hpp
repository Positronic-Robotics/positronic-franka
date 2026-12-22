#pragma once

#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <shared_kinematics/shared_kinematics.hpp>

namespace positronic_franka {

namespace py = pybind11;
namespace sk = shared_kinematics;

// Reads an arm model from any object with the attributes of shared_kinematics.ArmModel, so that this module does not
// need to share pybind11 type data with the shared_kinematics module.
inline sk::ArmModel arm_model_from(const py::handle& model) {
  const auto pose = [](const py::handle& matrix) {
    const Eigen::Matrix4d m = matrix.cast<Eigen::Matrix4d>();
    if (!m.allFinite() || m.row(3) != Eigen::RowVector4d(0, 0, 0, 1))
      throw std::invalid_argument("an arm model pose must be a finite 4x4 homogeneous transform");
    Eigen::Isometry3d t;
    t.matrix() = m;
    return t;
  };
  const auto capsule = [](const py::handle& c) {
    return sk::Capsule{c.attr("name").cast<std::string>(), c.attr("link").cast<int>(),
                       c.attr("a").cast<Eigen::Vector3d>(), c.attr("b").cast<Eigen::Vector3d>(),
                       c.attr("radius").cast<double>()};
  };
  std::vector<sk::Link> links;
  const py::object chain = model.attr("chain");
  for (const py::handle link : chain.attr("links"))
    links.push_back({link.attr("name").cast<std::string>(), link.attr("parent").cast<int>(),
                     pose(link.attr("origin")), link.attr("joint").cast<int>(),
                     link.attr("axis").cast<Eigen::Vector3d>(), link.attr("lower").cast<double>(),
                     link.attr("upper").cast<double>()});
  sk::ArmModel out;
  out.chain = sk::Chain(std::move(links));
  for (const py::handle body : model.attr("bodies")) {
    const std::string role = py::str(body.attr("role").attr("name"));
    if (role != "PAD" && role != "RIGID") throw std::invalid_argument("a body role must be PAD or RIGID");
    sk::Body read{capsule(body.attr("capsule")), role == "PAD" ? sk::Role::kPad : sk::Role::kRigid,
                  body.attr("in_planes").cast<bool>()};
    // A body of shared-kinematics before 0.1.12 has no hull offsets.
    if (py::hasattr(body, "hull_offsets")) {
      read.hull = body.attr("hull").cast<sk::PointRows>();
      for (const py::handle row : body.attr("hull_offsets"))
        read.hull_offsets.push_back({row.attr("opening").cast<double>(), row.attr("offset").cast<Eigen::Vector3d>()});
    }
    out.bodies.push_back(std::move(read));
  }
  const py::object self = model.attr("self_collision");
  for (const py::handle c : self.attr("capsules")) out.self.capsules.push_back(capsule(c));
  for (const py::handle pair : self.attr("pairs")) {
    const std::string parallel = py::str(pair.attr("parallel").attr("name"));
    if (parallel != "ANGLE" && parallel != "FRANKA_32")
      throw std::invalid_argument("a self pair parallel test must be ANGLE or FRANKA_32");
    // A pair of shared-kinematics before 0.1.3 has no clearance attribute.
    const py::object clearance = py::getattr(pair, "clearance", py::none());
    out.self.pairs.push_back({pair.attr("name").cast<std::string>(), pair.attr("a").cast<std::vector<int>>(),
                              pair.attr("b").cast<std::vector<int>>(),
                              parallel == "ANGLE" ? sk::ParallelTest::kAngle : sk::ParallelTest::kFranka32,
                              pair.attr("gripper").cast<bool>(), clearance.cast<std::optional<double>>()});
  }
  out.self.clearance = self.attr("clearance").cast<double>();
  out.base_pose = pose(model.attr("base_pose"));
  out.validate();
  return out;
}

}  // namespace positronic_franka
