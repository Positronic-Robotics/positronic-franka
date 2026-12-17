// Checks the software impedance law in impedance_law.hpp. Needs Eigen and the libfranka header
// franka/rate_limiting.h, not the libfranka library:
//   g++ -std=c++17 -I src -I <libfranka>/include $(pkg-config --cflags eigen3) tests/test_impedance_law.cpp -o test_impedance_law
//   ./test_impedance_law

#include <array>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <franka/rate_limiting.h>

#include "impedance_law.hpp"

namespace {

using positronic_franka::impedance_torque;
using positronic_franka::limit_tool_point_speed;
using positronic_franka::move_reference_toward;
using positronic_franka::REFERENCE_SHARE_OF_FR3_SPEED_LIMIT;
using positronic_franka::stop_has_settled;
using positronic_franka::Matrix7d;
using positronic_franka::SpringTorqueRateLimiter;
using positronic_franka::Vector7d;

struct Failure {
  std::string what;
};

void check(bool ok, const std::string& what) {
  if (!ok) throw Failure{what};
}

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

// A dense, non-symmetric Kp and Kd, so that each joint sees the coupling a Cartesian half adds.
Matrix7d stiffness() {
  Matrix7d K = Matrix7d::Constant(3.7);
  K.diagonal() << 40.0, 30.0, 50.0, 25.0, 35.0, 25.0, 10.0;
  K(0, 3) = -11.3;
  return K;
}

Matrix7d damping() {
  Matrix7d K = Matrix7d::Constant(0.6);
  K.diagonal() << 4.0, 6.0, 5.0, 5.0, 3.0, 2.0, 1.0;
  K(2, 5) = -1.9;
  return K;
}

std::array<double, 7> uniform(double v) {
  std::array<double, 7> a;
  a.fill(v);
  return a;
}

// The reference speed of the torque loop's default, rad/s.
const Vector7d LOOP_REFERENCE_SPEED = Vector7d::Constant(1.5);

// A reference step past max_reference_speed is a jump: the part within the speed comes in at once, the rest at the cap.
void a_reference_jump_ramps_the_spring_torque_at_the_cap_rate() {
  const Matrix7d Kp = stiffness();
  const Vector7d q = Vector7d::Constant(0.2);
  const Vector7d target = q + Vector7d::Constant(0.3);
  const double rate = 100.0;  // Nm/s
  const double dt = 1.3e-3;   // not 1 ms, so a fixed-period step would show
  SpringTorqueRateLimiter limiter(uniform(rate));
  limiter.limit(Kp, q, q, LOOP_REFERENCE_SPEED, dt);  // at rest at q

  const Vector7d full = Kp * (target - q);
  const Vector7d within_speed = Kp * Vector7d::Constant(1.5 * dt);
  check((full.cwiseAbs().array() > 10.0 * rate * dt).all(), "the step is many cap steps away");
  Vector7d previous = Vector7d::Zero();
  for (int tick = 1; tick <= 5; ++tick) {
    const Vector7d spring = limiter.limit(Kp, target, q, LOOP_REFERENCE_SPEED, dt);
    for (int i = 0; i < 7; ++i) {
      const double expected = std::copysign(rate * dt, full(i)) + (tick == 1 ? within_speed(i) : 0.0);
      check(near(spring(i) - previous(i), expected),
            "tick " + std::to_string(tick) + " joint " + std::to_string(i) + " moves by rate * dt");
    }
    previous = spring;
  }

  // Once inside one step of the target torque it lands on it exactly.
  for (int tick = 0; tick < 10000 && previous != full; ++tick)
    previous = limiter.limit(Kp, target, q, LOOP_REFERENCE_SPEED, dt);
  check(previous == full, "the ramp ends on the uncapped spring torque");
}

void a_target_on_the_first_tick_ramps_from_zero_spring_torque() {
  const double rate = 100.0;
  const double dt = 1e-3;
  SpringTorqueRateLimiter limiter(uniform(rate));
  const Vector7d full = stiffness() * Vector7d::Constant(0.3);
  const Vector7d first =
      limiter.limit(stiffness(), Vector7d::Constant(0.3), Vector7d::Zero(), LOOP_REFERENCE_SPEED, dt);
  for (int i = 0; i < 7; ++i) {
    check(near(first(i), std::copysign(rate * dt, full(i))),
          "joint " + std::to_string(i) + " moves one step from zero");
  }
}

void damping_and_coriolis_pass_through_uncapped() {
  const Matrix7d Kp = stiffness();
  const Matrix7d Kd = damping();
  const Vector7d q = Vector7d::Constant(-0.4);
  const Vector7d q_d = q;  // no spring torque, so the cap has nothing to hold back
  const Vector7d coriolis = Vector7d::LinSpaced(-2.0, 3.0);
  SpringTorqueRateLimiter limiter(uniform(1.0));
  impedance_torque(Kp, Kd, q_d, q, Vector7d::Zero(), Vector7d::Zero(), limiter, LOOP_REFERENCE_SPEED, 0.0);

  // A velocity step makes a damping step far past the 1 Nm/s cap.
  const Vector7d dq = Vector7d::Constant(1.5);
  const Vector7d tau = impedance_torque(Kp, Kd, q_d, q, dq, coriolis, limiter, LOOP_REFERENCE_SPEED, 1e-3);
  check(tau == -(Kd * dq) + coriolis, "damping and coriolis arrive in full on the first tick");
}

void a_cap_above_the_spring_torque_change_leaves_the_law_unchanged() {
  const Matrix7d Kp = stiffness();
  const Matrix7d Kd = damping();
  SpringTorqueRateLimiter limiter(uniform(1000.0));  // 1 Nm per 1 ms tick
  Vector7d q = Vector7d::LinSpaced(-1.1, 1.3);
  Vector7d dq = Vector7d::LinSpaced(0.7, -0.2);
  const Vector7d coriolis = Vector7d::LinSpaced(0.01, 0.09);
  Vector7d previous_spring = Vector7d::Zero();
  for (int tick = 0; tick < 50; ++tick) {
    const Vector7d q_d = q + Vector7d::Constant(0.0001 * (tick % 5));
    const Vector7d spring = Kp * (q_d - q);
    if (tick > 0) check((spring - previous_spring).cwiseAbs().maxCoeff() < 1.0, "the change stays inside the cap");
    previous_spring = spring;
    const Vector7d tau = impedance_torque(Kp, Kd, q_d, q, dq, coriolis, limiter, LOOP_REFERENCE_SPEED, 1e-3);
    const Vector7d uncapped = Kp * (q_d - q) - Kd * dq + coriolis;
    check(tau == uncapped, "tick " + std::to_string(tick) + " equals the uncapped law exactly");
    q += 1e-3 * dq;
    dq *= 0.97;
  }
}

void a_cap_change_mid_session_ramps_from_the_last_spring_torque() {
  const Matrix7d Kp = stiffness();
  const Vector7d q = Vector7d::Zero();
  SpringTorqueRateLimiter limiter(uniform(1000.0));
  const Vector7d before = limiter.limit(Kp, Vector7d::Constant(0.1 / 1000.0), q, LOOP_REFERENCE_SPEED, 1e-3);
  limiter.set_max_rate(uniform(50.0));
  const Vector7d after = limiter.limit(Kp, Vector7d::Constant(0.5), q, Vector7d::Constant(1e-9), 1e-3);
  check(((after - before).array().abs() - 50.0 * 1e-3).abs().maxCoeff() < 1e-9,
        "the first tick at the new cap moves one new step from the torque the arm already had");
}

void a_stop_with_a_still_arm_settles_only_once_the_spring_torque_ramps_to_zero() {
  const double tolerance = 0.05;  // rad/s
  const Vector7d still = Vector7d::Zero();
  const Matrix7d Kp = Matrix7d::Identity() * 100.0;
  const Vector7d q = Vector7d::Constant(0.3);
  SpringTorqueRateLimiter limiter(uniform(35.0));
  // Held at 10 Nm.
  for (int tick = 0; tick < 2000; ++tick) limiter.limit(Kp, q + Vector7d::Constant(0.1), q, LOOP_REFERENCE_SPEED, 1e-3);

  // The stop sets q_d = q, so the spring torque the limiter is given drops to zero.
  int ticks = 0;
  for (; ticks < 2000; ++ticks) {
    const Vector7d spring = limiter.limit(Kp, q, q, LOOP_REFERENCE_SPEED, 1e-3);
    if (stop_has_settled(limiter, still, tolerance)) {
      check(spring.isZero(), "a settled stop holds no spring torque");
      break;
    }
  }
  // The first tick takes 0.15 Nm at once, the part that a step at the reference speed makes.
  check(ticks >= 280, "9.85 Nm at 35 Nm/s takes about 281 ticks to ramp out, it took " + std::to_string(ticks));
  check(ticks < 2000, "the stop settles once the ramp ends");
  check(!stop_has_settled(limiter, Vector7d::Constant(0.2), tolerance), "a moving arm has not settled");
}

// Joint 1 as the DROID gains give it at the flange: 280 Nm/rad, so the 130 Nm/s cap binds above 0.46 rad/s.
Matrix7d droid_stiffness() {
  Matrix7d K = stiffness();
  K(0, 0) = 280.0;
  return K;
}

// Joint 1 runs toward a side at 1.4 rad/s with the reference 0.1 rad ahead, and the target turns back. The reference
// returns at 1 rad/s, so the spring law turns 42 ms later. The sent spring torque turns within 3 ms of the law.
void the_spring_torque_turns_with_the_law_when_the_arm_moves_faster_than_the_cap() {
  const Matrix7d Kp = droid_stiffness();
  const Matrix7d no_damping = Matrix7d::Zero();
  const double dt = 1e-3;
  const double arm_speed = 1.4;
  SpringTorqueRateLimiter limiter(uniform(130.0));
  Vector7d q = Vector7d::Constant(0.1);
  Vector7d q_d = q;
  impedance_torque(Kp, no_damping, q_d, q, Vector7d::Zero(), Vector7d::Zero(), limiter, LOOP_REFERENCE_SPEED, 0.0);
  // Arm and reference run together, the reference 0.1 rad ahead on joint 1, until the spring torque is in.
  q_d(0) += 0.1;
  for (int tick = 0; tick < 1000; ++tick) {
    q(0) += arm_speed * dt;
    q_d(0) += arm_speed * dt;
    impedance_torque(Kp, no_damping, q_d, q, Vector7d::Zero(), Vector7d::Zero(), limiter, LOOP_REFERENCE_SPEED, dt);
  }
  int law_turns = -1;
  int sent_turns = -1;
  for (int tick = 0; tick < 500 && sent_turns < 0; ++tick) {
    q(0) += arm_speed * dt;
    q_d(0) -= 1.0 * dt;
    const Vector7d tau =
        impedance_torque(Kp, no_damping, q_d, q, Vector7d::Zero(), Vector7d::Zero(), limiter, LOOP_REFERENCE_SPEED, dt);
    const double sent = tau(0);
    const double law = (Kp * (q_d - q))(0);
    if (law_turns < 0 && law < 0.0) law_turns = tick;
    if (sent < 0.0) sent_turns = tick;
  }
  check(law_turns >= 0 && sent_turns >= 0, "the spring torque does not turn");
  check(sent_turns - law_turns <= 3, "the law turns at " + std::to_string(law_turns) + " ms, the sent torque at " +
                                         std::to_string(sent_turns) + " ms");
}

// The reference speed cap already makes a smooth spring torque, so the rate cap must not slow the reference: at
// 280 Nm/rad a reference at 1.5 rad/s changes the spring torque by 420 Nm/s, above the 130 Nm/s cap.
void a_reference_at_its_speed_cap_changes_the_spring_torque_in_full() {
  const Matrix7d Kp = droid_stiffness();
  const double dt = 1e-3;
  SpringTorqueRateLimiter limiter(uniform(130.0));
  const Vector7d q = Vector7d::Constant(0.1);
  Vector7d q_d = q;
  limiter.limit(Kp, q_d, q, LOOP_REFERENCE_SPEED, 0.0);
  for (int tick = 1; tick <= 300; ++tick) {
    q_d += Vector7d::Constant(1.5 * dt);
    const Vector7d spring = limiter.limit(Kp, q_d, q, LOOP_REFERENCE_SPEED, dt);
    check((spring - Kp * (q_d - q)).cwiseAbs().maxCoeff() < 1e-9,
          "tick " + std::to_string(tick) + " holds back spring torque from a reference at its speed cap");
  }
  check(!limiter.ramping(), "the limiter reports a ramp");
}

// A stop sets q_d = q: the spring torque toward the old reference ramps out at the cap, and the arm's own motion past
// the stop point pulls back in full on top of it.
void a_stop_of_a_moving_arm_ramps_out_the_old_spring_torque_at_the_cap() {
  const Matrix7d Kp = droid_stiffness();
  const double dt = 1e-3;
  const double rate = 130.0;
  const double arm_speed = 1.4;
  SpringTorqueRateLimiter limiter(uniform(rate));
  Vector7d q = Vector7d::Constant(0.1);
  Vector7d q_d = q;
  limiter.limit(Kp, q_d, q, LOOP_REFERENCE_SPEED, 0.0);
  q_d(0) += 0.1;
  Vector7d sent = Vector7d::Zero();
  for (int tick = 0; tick < 1000; ++tick) {
    q(0) += arm_speed * dt;
    q_d(0) += arm_speed * dt;
    sent = limiter.limit(Kp, q_d, q, LOOP_REFERENCE_SPEED, dt);
  }
  const double held = sent(0);
  check(near(held, 28.0), "the arm runs with 28 Nm of spring torque on joint 1, not " + std::to_string(held));

  q_d = q;  // the stop
  // The first tick takes the part that a step at the reference speed makes at once.
  const double at_once = 280.0 * 1.5 * dt;
  int ticks = 1;
  for (; ticks < 1000; ++ticks) {
    q(0) += arm_speed * dt;
    sent = limiter.limit(Kp, q_d, q, LOOP_REFERENCE_SPEED, dt);
    const double left = std::max(held - at_once - rate * dt * ticks, 0.0);
    const double law = (Kp * (q_d - q))(0);
    check(std::abs(sent(0) - law - left) < 1e-9, "tick " + std::to_string(ticks) + " of the stop sends " +
                                                      std::to_string(sent(0) - law) + " Nm over the law, not " +
                                                      std::to_string(left));
    if (left == 0.0) break;
  }
  check(ticks == 213, "27.58 Nm at 130 Nm/s ramps out in 213 ticks, not " + std::to_string(ticks));
  check(!limiter.ramping(), "the ramp is over and the limiter still reports it");
}

const Vector7d REFERENCE_SPEED = (Vector7d() << 1.5, 1.5, 1.5, 1.5, 1.2, 1.0, 2.0).finished();
const Vector7d FLAT_SPEED = Vector7d::Constant(1.5);

// A pose inside the FR3 joint limits. The FR3 speed limit stays above the flat caps on every move from it in these tests.
const Vector7d HOME = (Vector7d() << 0.0, -0.4, 0.0, -2.2, 0.0, 2.0, 0.8).finished();

// A jump of 2.4 rad on joint 5 against 0.3 rad or less elsewhere: joint 5 at 1.2 rad/s sets the pace.
Vector7d far_target(const Vector7d& start) {
  Vector7d jump;
  jump << 0.3, -0.2, 0.1, 0.0, -2.4, 0.05, 0.25;
  return start + jump;
}

void the_reference_moves_to_a_far_target_at_the_capped_speed_on_a_straight_line() {
  const Vector7d start = HOME;
  const Vector7d target = far_target(start);
  const double dt = 1e-3;
  Vector7d ref = start;
  for (int tick = 1; tick <= 1000; ++tick) {
    const Vector7d next = move_reference_toward(ref, target, REFERENCE_SPEED, dt);
    check(((next - ref).cwiseAbs().array() <= REFERENCE_SPEED.array() * dt + 1e-12).all(),
          "tick " + std::to_string(tick) + ": a joint moved faster than its cap");
    ref = next;
  }
  // After 1 s joint 5 has moved 1.2 rad, half of its 2.4 rad, and every other joint half of its jump.
  check(((ref - (start + 0.5 * (target - start))).cwiseAbs().array() < 1e-9).all(),
        "after 1 s every joint is halfway along the line");
}

void a_far_target_is_reached_exactly_when_the_slowest_joint_arrives() {
  const Vector7d start = HOME;
  const Vector7d target = far_target(start);
  const double dt = 1e-3;
  Vector7d ref = start;
  int ticks = 0;
  while (ref != target && ticks < 10000) {
    ref = move_reference_toward(ref, target, REFERENCE_SPEED, dt);
    ++ticks;
  }
  check(ref == target, "the reference reaches the target bit for bit");
  // 2.4 rad at 1.2 rad/s is 2 s, so 2000 ticks; one more at most for rounding.
  check(ticks >= 2000 && ticks <= 2001, "it took " + std::to_string(ticks) + " ticks, not 2000");
}

void a_target_within_one_step_is_reached_on_that_tick() {
  const Vector7d start = HOME;
  const Vector7d target = start + Vector7d::Constant(0.0009);  // below 1.0 rad/s * 1 ms on every joint
  check(move_reference_toward(start, target, REFERENCE_SPEED, 1e-3) == target, "a small step lands on the target");
}

void a_new_target_mid_move_turns_the_reference_from_where_it_is() {
  const Vector7d start = HOME;
  Vector7d ref = start;
  for (int tick = 0; tick < 100; ++tick) ref = move_reference_toward(ref, far_target(start), REFERENCE_SPEED, 1e-3);
  const Vector7d turned_at = ref;
  const Vector7d next = move_reference_toward(ref, start, REFERENCE_SPEED, 1e-3);
  check(((next - turned_at).cwiseAbs().array() <= REFERENCE_SPEED.array() * 1e-3 + 1e-12).all(),
        "the turn does not jump the reference");
  check((next - start).norm() < (turned_at - start).norm(), "the reference heads back to the new target");
}

void a_zero_period_leaves_the_reference_where_it_is() {
  const Vector7d start = HOME;
  check(move_reference_toward(start, far_target(start), REFERENCE_SPEED, 0.0) == start, "no time, no move");
}

// A dense translational Jacobian of a tool point, m/rad.
using PointJacobian = Eigen::Matrix<double, 3, 7>;
PointJacobian tool_point_jacobian() {
  PointJacobian J;
  J << 0.10, -0.45, 0.20, 0.35, -0.05, 0.15, 0.00,
       0.55, 0.05, -0.30, 0.10, 0.25, -0.10, 0.00,
       -0.20, 0.40, 0.15, -0.50, 0.10, 0.20, 0.00;
  return J;
}

constexpr double TOOL_POINT_SPEED = 0.7;  // m/s

// A joint step of 1 ms that moves the tool point at `point_speed` m/s under tool_point_jacobian().
Vector7d step_at_point_speed(double point_speed) {
  const Vector7d direction = (Vector7d() << 0.4, -1.0, 0.3, 0.8, -0.2, 0.5, 0.0).finished();
  return direction * (point_speed * 1e-3 / (tool_point_jacobian() * direction).norm());
}

void a_tool_point_step_over_its_cap_is_cut_to_the_cap_on_the_same_line() {
  const Vector7d ref = Vector7d::LinSpaced(-1.1, 1.3);
  const Vector7d step = step_at_point_speed(2.0);
  const Vector7d next = limit_tool_point_speed(ref, ref + step, tool_point_jacobian(), TOOL_POINT_SPEED, 1e-3);
  check(near((tool_point_jacobian() * (next - ref)).norm(), TOOL_POINT_SPEED * 1e-3),
        "the tool point moves 0.7 mm in 1 ms");
  check(((next - ref) - (TOOL_POINT_SPEED / 2.0) * step).cwiseAbs().maxCoeff() < 1e-12,
        "every joint keeps its share of the step");
}

void a_tool_point_step_under_its_cap_keeps_the_joint_step() {
  const Vector7d ref = Vector7d::LinSpaced(-1.1, 1.3);
  const Vector7d next = ref + step_at_point_speed(0.69);
  check(limit_tool_point_speed(ref, next, tool_point_jacobian(), TOOL_POINT_SPEED, 1e-3) == next,
        "a step below the cap is not changed");
}

void a_joint_that_does_not_move_the_tool_point_is_not_slowed_by_its_cap() {
  const Vector7d ref = Vector7d::LinSpaced(-1.1, 1.3);
  Vector7d next = ref;
  next(6) += 2e-3;  // joint 7 turns about the tool point in tool_point_jacobian()
  check(limit_tool_point_speed(ref, next, tool_point_jacobian(), TOOL_POINT_SPEED, 1e-3) == next,
        "a turn about the tool point is not slowed");
}

void a_tool_point_capped_move_reaches_the_target_bit_for_bit() {
  const Vector7d start = HOME;
  const Vector7d target = start + step_at_point_speed(TOOL_POINT_SPEED) * 500.0;  // the point moves 0.35 m
  const double dt = 1e-3;
  Vector7d ref = start;
  int ticks = 0;
  while (ref != target && ticks < 10000) {
    const Vector7d next = limit_tool_point_speed(ref, move_reference_toward(ref, target, REFERENCE_SPEED, dt),
                                                 tool_point_jacobian(), TOOL_POINT_SPEED, dt);
    check((tool_point_jacobian() * (next - ref)).norm() <= TOOL_POINT_SPEED * dt + 1e-12,
          "tick " + std::to_string(ticks) + ": the tool point moved faster than its cap");
    ref = next;
    ++ticks;
  }
  check(ref == target, "the reference reaches the target bit for bit");
  // 0.35 m at 0.7 m/s is 0.5 s, so 500 ticks; one more at most for rounding.
  check(ticks >= 500 && ticks <= 501, "it took " + std::to_string(ticks) + " ticks, not 500");
}

// The FR3 position-dependent speed limit of each joint at q, in the direction of `toward`, from libfranka.
Vector7d fr3_speed_limit(const Vector7d& q, const Vector7d& toward) {
  std::array<double, 7> q_arr;
  Eigen::Map<Vector7d>(q_arr.data()) = q;
  const std::array<double, 7> upper = franka::computeUpperLimitsJointVelocity(q_arr);
  const std::array<double, 7> lower = franka::computeLowerLimitsJointVelocity(q_arr);
  Vector7d limit;
  for (int i = 0; i < 7; ++i) limit(i) = toward(i) >= q(i) ? upper[i] : -lower[i];
  return limit;
}

// Joint 3 moves to its -2.9007 rad position limit, and joint 1 moves with it. The FR3 speed limit of joint 3 falls
// below the flat 1.5 rad/s on the way.
void a_reference_toward_a_near_joint_limit_moves_below_the_fr3_speed_limit() {
  Vector7d start = HOME;
  start(2) = -2.80;
  Vector7d target = start;
  target(0) += 0.05;
  target(2) = -2.9007;
  const double dt = 1e-3;

  // At q3 = -2.80 the FR3 docs give 0.20 - sqrt(7.00 * (2.9065 - 2.80)) = -0.6634 rad/s, and libfranka adds its
  // 0.001 rad/s tolerance. The reference takes the share of that.
  const Vector7d first = move_reference_toward(start, target, FLAT_SPEED, dt);
  check(near((start(2) - first(2)) / dt, REFERENCE_SHARE_OF_FR3_SPEED_LIMIT * (std::sqrt(7.00 * 0.1065) - 0.20 - 0.001)),
        "joint 3 moved at " + std::to_string((start(2) - first(2)) / dt) + " rad/s, not the share of the FR3 limit");

  Vector7d ref = start;
  for (int tick = 1; tick <= 5000; ++tick) {
    const Vector7d next = move_reference_toward(ref, target, FLAT_SPEED, dt);
    const Vector7d allowed = REFERENCE_SHARE_OF_FR3_SPEED_LIMIT * fr3_speed_limit(ref, target);
    check(std::abs(next(2) - ref(2)) <= allowed(2) * dt + 1e-12,
          "tick " + std::to_string(tick) + ": joint 3 moved above the share of its FR3 speed limit");
    check(std::abs(next(2) - ref(2)) < FLAT_SPEED(2) * dt, "tick " + std::to_string(tick) + ": joint 3 kept the flat speed");
    // All joints arrive together, so joint 1 slows with joint 3 and the reference stays on the line.
    check(near((next(0) - start(0)) * (target(2) - start(2)), (next(2) - start(2)) * (target(0) - start(0))),
          "tick " + std::to_string(tick) + ": the reference left the straight line");
    ref = next;
  }
  check(ref(2) >= -2.9007, "the reference passed the joint 3 position limit");
}

// From HOME the FR3 speed limit is above 1.5 rad/s on every joint, so the flat cap alone sets the pace.
void a_joint_far_from_its_limits_keeps_the_flat_speed() {
  const Vector7d target = HOME + (Vector7d() << 0.3, 0.3, -0.6, 0.3, 0.6, 0.3, 0.6).finished();
  const Vector7d next = move_reference_toward(HOME, target, FLAT_SPEED, 1e-3);
  check(near(std::abs(next(2) - HOME(2)), 1.5e-3), "joint 3 set the pace at 1.5 rad/s");
  check(((next - HOME) - (target - HOME) * (1.5e-3 / 0.6)).cwiseAbs().maxCoeff() < 1e-12,
        "every joint moved its share of the line at the flat speed");
}

// Joint 3 starts 21 mrad from its lower limit and moves away from it. The limit toward the far side is 2.62 rad/s.
void a_reference_away_from_a_near_joint_limit_keeps_the_flat_speed() {
  Vector7d start = HOME;
  start(2) = -2.88;
  Vector7d target = start;
  target(2) = -2.0;
  check(fr3_speed_limit(start, Vector7d(start - Vector7d::Constant(1.0)))(2) < 0.5,
        "the start is near the limit: toward it the FR3 limit is below 0.5 rad/s");
  Vector7d ref = start;
  for (int tick = 1; tick <= 100; ++tick) {
    const Vector7d next = move_reference_toward(ref, target, FLAT_SPEED, 1e-3);
    check(near(next(2) - ref(2), 1.5e-3), "tick " + std::to_string(tick) + ": joint 3 slowed on its way out");
    ref = next;
  }
}

}  // namespace

int main() {
  const std::vector<std::pair<const char*, std::function<void()>>> tests = {
      {"a_reference_jump_ramps_the_spring_torque_at_the_cap_rate",
       a_reference_jump_ramps_the_spring_torque_at_the_cap_rate},
      {"a_target_on_the_first_tick_ramps_from_zero_spring_torque",
       a_target_on_the_first_tick_ramps_from_zero_spring_torque},
      {"damping_and_coriolis_pass_through_uncapped", damping_and_coriolis_pass_through_uncapped},
      {"a_cap_above_the_spring_torque_change_leaves_the_law_unchanged",
       a_cap_above_the_spring_torque_change_leaves_the_law_unchanged},
      {"a_cap_change_mid_session_ramps_from_the_last_spring_torque",
       a_cap_change_mid_session_ramps_from_the_last_spring_torque},
      {"a_stop_with_a_still_arm_settles_only_once_the_spring_torque_ramps_to_zero",
       a_stop_with_a_still_arm_settles_only_once_the_spring_torque_ramps_to_zero},
      {"the_spring_torque_turns_with_the_law_when_the_arm_moves_faster_than_the_cap",
       the_spring_torque_turns_with_the_law_when_the_arm_moves_faster_than_the_cap},
      {"a_reference_at_its_speed_cap_changes_the_spring_torque_in_full",
       a_reference_at_its_speed_cap_changes_the_spring_torque_in_full},
      {"a_stop_of_a_moving_arm_ramps_out_the_old_spring_torque_at_the_cap",
       a_stop_of_a_moving_arm_ramps_out_the_old_spring_torque_at_the_cap},
      {"the_reference_moves_to_a_far_target_at_the_capped_speed_on_a_straight_line",
       the_reference_moves_to_a_far_target_at_the_capped_speed_on_a_straight_line},
      {"a_far_target_is_reached_exactly_when_the_slowest_joint_arrives",
       a_far_target_is_reached_exactly_when_the_slowest_joint_arrives},
      {"a_target_within_one_step_is_reached_on_that_tick", a_target_within_one_step_is_reached_on_that_tick},
      {"a_new_target_mid_move_turns_the_reference_from_where_it_is",
       a_new_target_mid_move_turns_the_reference_from_where_it_is},
      {"a_zero_period_leaves_the_reference_where_it_is", a_zero_period_leaves_the_reference_where_it_is},
      {"a_tool_point_step_over_its_cap_is_cut_to_the_cap_on_the_same_line",
       a_tool_point_step_over_its_cap_is_cut_to_the_cap_on_the_same_line},
      {"a_tool_point_step_under_its_cap_keeps_the_joint_step", a_tool_point_step_under_its_cap_keeps_the_joint_step},
      {"a_joint_that_does_not_move_the_tool_point_is_not_slowed_by_its_cap",
       a_joint_that_does_not_move_the_tool_point_is_not_slowed_by_its_cap},
      {"a_tool_point_capped_move_reaches_the_target_bit_for_bit",
       a_tool_point_capped_move_reaches_the_target_bit_for_bit},
      {"a_reference_toward_a_near_joint_limit_moves_below_the_fr3_speed_limit",
       a_reference_toward_a_near_joint_limit_moves_below_the_fr3_speed_limit},
      {"a_joint_far_from_its_limits_keeps_the_flat_speed", a_joint_far_from_its_limits_keeps_the_flat_speed},
      {"a_reference_away_from_a_near_joint_limit_keeps_the_flat_speed",
       a_reference_away_from_a_near_joint_limit_keeps_the_flat_speed},
  };
  int failed = 0;
  for (const auto& [name, test] : tests) {
    try {
      test();
      std::cout << "PASS " << name << "\n";
    } catch (const Failure& f) {
      std::cout << "FAIL " << name << ": " << f.what << "\n";
      ++failed;
    }
  }
  return failed == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
