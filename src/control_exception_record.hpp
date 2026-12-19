#pragma once

// The record that libfranka keeps of the last ticks before a ControlException, in one line of summary values.

#include <franka/exception.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace positronic_franka {

// The largest absolute value of a series, the joint (from 1) that has it, and the robot time of its tick, ms. The
// first value takes the place of the start value, so a series of zeros names its first joint and tick.
struct RecordPeak {
  double value = -1.0;
  int joint = 0;
  std::uint64_t ms = 0;
};

template <std::size_t N>
void keep_record_peak(RecordPeak& peak, const std::array<double, N>& values, std::uint64_t ms) {
  for (std::size_t j = 0; j < N; ++j) {
    if (std::abs(values[j]) > peak.value) peak = {std::abs(values[j]), static_cast<int>(j) + 1, ms};
  }
}

template <std::size_t N>
void write_record_joints(std::ostream& out, const std::array<double, N>& values) {
  out << '[';
  for (std::size_t j = 0; j < N; ++j) out << (j ? ", " : "") << values[j];
  out << ']';
}

// One line on `record`: its span, the joints at its last tick, and the peaks of the torques, the force and the commanded
// acceleration. libfranka gives the last tick a command success rate of 0, so the least rate leaves that tick out.
template <class Record>
std::string control_record_summary(const std::vector<Record>& record) {
  if (record.empty()) return {};
  RecordPeak torque, external_torque, acceleration;
  double force = -1.0;
  std::uint64_t force_ms = 0;
  std::uint64_t longest_gap = 0;
  double least_rate = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < record.size(); ++k) {
    const auto& st = record[k].state;
    const std::uint64_t ms = st.time.toMSec();
    keep_record_peak(torque, st.tau_J, ms);
    keep_record_peak(external_torque, st.tau_ext_hat_filtered, ms);
    keep_record_peak(acceleration, st.ddq_d, ms);
    const double f = std::hypot(st.K_F_ext_hat_K[0], st.K_F_ext_hat_K[1], st.K_F_ext_hat_K[2]);
    if (f > force) {
      force = f;
      force_ms = ms;
    }
    if (k > 0) {
      const std::uint64_t before = record[k - 1].state.time.toMSec();
      if (ms > before && ms - before > longest_gap) longest_gap = ms - before;
    }
    if (k + 1 < record.size()) least_rate = std::min(least_rate, st.control_command_success_rate);
  }
  const auto& last = record.back().state;
  std::ostringstream out;
  out << std::fixed << std::setprecision(1) << record.size() << " ticks from "
      << record.front().state.time.toMSec() << " to " << last.time.toMSec() << " ms robot time, longest gap "
      << longest_gap << " ms";
  if (record.size() > 1) out << ", least command success rate " << std::setprecision(2) << least_rate;
  out << std::setprecision(3) << "; last tick q ";
  write_record_joints(out, last.q);
  out << " rad, dq ";
  write_record_joints(out, last.dq);
  out << " rad/s" << std::setprecision(1) << "; peak joint torque " << torque.value << " Nm at joint " << torque.joint
      << ", " << torque.ms << " ms; peak external joint torque " << external_torque.value << " Nm at joint "
      << external_torque.joint << ", " << external_torque.ms << " ms; peak external force " << force << " N, "
      << force_ms << " ms; peak commanded joint acceleration " << acceleration.value << " rad/s^2 at joint "
      << acceleration.joint << ", " << acceleration.ms << " ms";
  return out.str();
}

// Writes "<loop> control thread error: <what>" to std::cerr, and the summary of the record of a ControlException.
inline void print_control_thread_error(const char* loop, const std::exception& e) {
  std::cerr << loop << " control thread error: " << e.what() << std::endl;
  const auto* control = dynamic_cast<const franka::ControlException*>(&e);
  if (control && !control->log.empty())
    std::cerr << loop << " control thread record: " << control_record_summary(control->log) << std::endl;
}

}  // namespace positronic_franka
