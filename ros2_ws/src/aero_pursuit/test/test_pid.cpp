#include "aero_pursuit/control/pid.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace aero_pursuit::control;

namespace
{
constexpr double kDt = 0.05;

/// Closed loop with the ideal double integrator (pursuer follows the commanded acceleration),
/// target still: returns the largest x error after `seconds` and the overshoot of the approach.
PursuitState simulate(Pid & pid, PursuitState s, double seconds, double * overshoot = nullptr)
{
  double max_past = 0.0;
  const double start = s.p_rel.x() - s.standoff;
  for (int i = 0; i < static_cast<int>(seconds / kDt); ++i) {
    const auto cmd = pid.compute(s, kDt);
    const Eigen::Vector3d v_chaser = s.v_target - s.v_rel;
    const Eigen::Vector3d v_next = v_chaser + cmd.acceleration * kDt;
    s.p_rel -= 0.5 * (v_chaser + v_next) * kDt;
    s.v_rel = s.v_target - v_next;
    const double e = s.p_rel.x() - s.standoff;
    if (e * start < 0.0) {
      max_past = std::max(max_past, std::abs(e));
    }
  }
  if (overshoot) {
    *overshoot = max_past / std::abs(start);
  }
  return s;
}
}  // namespace

TEST(Pid, PolePlacementMatchesTheCharacteristicPolynomial)
{
  // (s² + 2ζωs + ω²)(s + αω) = s³ + kd s² + kp s + ki
  const double w = 2.0, z = 0.7, a = 0.5;
  const auto g = Pid::placePoles(w, z, a);
  EXPECT_NEAR(g.kd, 2 * z * w + a * w, 1e-12);
  EXPECT_NEAR(g.kp, w * w + 2 * z * a * w * w, 1e-12);
  EXPECT_NEAR(g.ki, a * w * w * w, 1e-12);
  const auto pd = Pid::placePoles(w, z, 0.0);
  EXPECT_NEAR(pd.kp, 4.0, 1e-12);
  EXPECT_NEAR(pd.kd, 2.8, 1e-12);
  EXPECT_EQ(pd.ki, 0.0);
}

TEST(Pid, StepSettlesWithTheDesignedDamping)
{
  Pid pid;
  pid.setParameter("a_max_xy", 100.0);  // linear: no saturation
  PursuitState s;
  s.standoff = 7.0;
  s.p_rel = Eigen::Vector3d(8.0, 0.0, 0.0);  // 1 m beyond the standoff point
  double overshoot = 0.0;
  s = simulate(pid, s, 8.0, &overshoot);
  EXPECT_NEAR(s.p_rel.x(), 7.0, 1e-3);
  // ζ = 0.7: 4.6 % for the ideal second order (Euler steps add a little).
  EXPECT_LT(overshoot, 0.07);
  EXPECT_GT(overshoot, 0.02);
}

TEST(Pid, AccelerationIsBoundedPerAxis)
{
  Pid pid;
  pid.setParameter("a_max_xy", 3.0);
  pid.setParameter("a_max_z", 1.5);
  PursuitState s;
  s.standoff = 0.0;
  s.p_rel = Eigen::Vector3d(50.0, -50.0, 50.0);
  const auto cmd = pid.compute(s, kDt);
  EXPECT_DOUBLE_EQ(cmd.acceleration.x(), 3.0);
  EXPECT_DOUBLE_EQ(cmd.acceleration.y(), -3.0);
  EXPECT_DOUBLE_EQ(cmd.acceleration.z(), 1.5);
}

TEST(Pid, IntegralRemovesAConstantDisturbance)
{
  // A constant target acceleration that the law does not feed forward acts as a disturbance:
  // the PD keeps an offset of a/kp, the PID removes it.
  auto run = [](double alpha) {
      Pid pid;
      pid.setParameter("a_max_xy", 100.0);
      pid.setParameter("ff_accel", 0.0);
      pid.setParameter("alpha_xy", alpha);
      PursuitState s;
      s.standoff = 0.0;
      s.p_rel = Eigen::Vector3d::Zero();
      s.a_target = Eigen::Vector3d(0.4, 0.0, 0.0);
      for (int i = 0; i < 600; ++i) {
        const auto cmd = pid.compute(s, kDt);
        // ë = a_target − a
        s.v_rel += (s.a_target - cmd.acceleration) * kDt;
        s.p_rel += s.v_rel * kDt;
      }
      return s.p_rel.x();
    };
  EXPECT_NEAR(run(0.0), 0.4 / 4.0, 5e-3);
  EXPECT_NEAR(run(0.5), 0.0, 5e-3);
}

TEST(Pid, HeadingTurnsTowardTheTarget)
{
  Pid pid;
  pid.setParameter("yaw_mode", 3.0);
  PursuitState s;
  s.standoff = 7.0;
  s.p_rel = Eigen::Vector3d(0.0, 7.0, 0.0);  // target to the left (ENU +y)
  s.heading = 0.0;
  const auto cmd = pid.compute(s, kDt);
  ASSERT_TRUE(cmd.yaw.has_value());
  EXPECT_DOUBLE_EQ(cmd.yaw_rate, 1.2);  // saturated at r_max
  EXPECT_GT(*cmd.yaw, 0.0);
  pid.setParameter("yaw_mode", 0.0);
  EXPECT_FALSE(pid.compute(s, kDt).yaw.has_value());
}

TEST(Pid, HeadingLawAloneForTheMpcHybrid)
{
  // controller = mpc_pid: the node calls heading() on the MPC command, whatever the PID yaw_mode.
  Pid pid;
  PursuitState s;
  s.has_position = true;
  s.p_rel = Eigen::Vector3d(7.0, 0.35, 0.0);  // 0.05 rad to the left
  s.heading = 0.0;
  ControlCommand cmd;
  pid.heading(s, kDt, cmd);
  ASSERT_TRUE(cmd.yaw.has_value());
  EXPECT_NEAR(cmd.yaw_rate, 2.0 * std::atan2(0.35, 7.0), 1e-9);  // k_psi = 2, unsaturated
}
