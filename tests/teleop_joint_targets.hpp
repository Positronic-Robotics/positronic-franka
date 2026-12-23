#pragma once

#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "impedance_law.hpp"

struct TimedTarget {
  int ms = 0;
  positronic_franka::Vector7d q;
};

// The recorded teleop stream in tests/data, read from the repository root.
inline std::vector<TimedTarget> teleop_joint_targets() {
  const std::filesystem::path path = "tests/data/teleop_joint_targets.txt";
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path.string() + " from the working directory");
  std::vector<TimedTarget> targets;
  for (std::string line; std::getline(in, line);) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream row(line);
    TimedTarget target;
    row >> target.ms;
    for (int i = 0; i < 7; ++i) row >> target.q(i);
    if (row.fail()) throw std::runtime_error("a bad line in " + path.string());
    targets.push_back(target);
  }
  return targets;
}
