#include "aero_pursuit/control/pid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace aero_pursuit::control
{

namespace
{
double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

// Defaults: ζ = 0.7 and ωn = 2 rad/s (rise ~1 s) in both channels, PD (α = 0). The PX4 answers
// the acceleration ~0.25 s late, so ωn much above ~3 rad/s loses the damping.
constexpr double kWn = 2.0;
constexpr double kZeta = 0.7;
}  // namespace

double Pid::param(const std::string & name, double fallback) const
{
  const auto it = params_.find(name);
  return it == params_.end() ? fallback : it->second;
}

void Pid::setParameter(const std::string & name, double value)
{
  params_[name] = value;
}

void Pid::eraseParameter(const std::string & name)
{
  params_.erase(name);
}

bool Pid::perceptionAware() const
{
  return std::lround(param("yaw_mode", 0.0)) == 3;
}

void Pid::reset()
{
  integral_.setZero();
}

Pid::Gains Pid::placePoles(double wn, double zeta, double alpha)
{
  wn = std::max(wn, 0.0);
  alpha = std::max(alpha, 0.0);
  return {wn * wn * (1.0 + 2.0 * zeta * alpha), wn * (2.0 * zeta + alpha), alpha * wn * wn * wn};
}

Pid::Gains Pid::gains(const std::string & c) const
{
  if (param("design", 1.0) > 0.5) {
    return placePoles(param("wn_" + c, kWn), param("zeta_" + c, kZeta), param("alpha_" + c, 0.0));
  }
  const Gains d = placePoles(kWn, kZeta, 0.0);
  return {param("kp_" + c, d.kp), param("kd_" + c, d.kd), param("ki_" + c, 0.0)};
}

std::string Pid::label() const
{
  const Gains xy = gains("xy");
  const Gains z = gains("z");
  char buf[200];
  std::snprintf(buf, sizeof(buf), "PID xy kp=%.2f kd=%.2f ki=%.2f, z kp=%.2f kd=%.2f ki=%.2f, heading: %s",
    xy.kp, xy.kd, xy.ki, z.kp, z.kd, z.ki, perceptionAware() ? "to target" : "held");
  return buf;
}

ControlCommand Pid::compute(const PursuitState & state, double dt)
{
  ControlCommand cmd;
  if (!state.has_position) {
    return cmd;  // APPROACH (no 3D estimate): hover, like the MPC
  }
  // Standoff point of the MPC: `standoff` metres before the target along the line of sight.
  Eigen::Vector3d dir = state.p_rel;
  if (param("ref_horizontal", 1.0) > 0.5) {
    dir.z() = 0.0;
  }
  const double range = dir.norm();
  const Eigen::Vector3d los = range > 1e-6 ? Eigen::Vector3d(dir / range) : Eigen::Vector3d::UnitX();
  cmd.position_reference = state.standoff * los;
  const Eigen::Vector3d e = state.p_rel - *cmd.position_reference;
  const Eigen::Vector3d de = state.v_rel;

  const Gains g[3] = {gains("xy"), gains("xy"), gains("z")};
  const double a_max[3] = {param("a_max_xy", 8.0), param("a_max_xy", 8.0), param("a_max_z", 4.0)};
  const double i_max = param("i_max", 2.0);  // [m·s] bound of each integral
  const bool ff = param("ff_accel", 1.0) > 0.5;
  for (int i = 0; i < 3; ++i) {
    const double pd = g[i].kp * e(i) + g[i].kd * de(i) + (ff ? state.a_target(i) : 0.0);
    double a = pd + g[i].ki * integral_(i);
    const bool saturated = std::abs(a) >= a_max[i];
    // Anti-windup: integrate only while unsaturated or when the error unwinds the integral.
    if (g[i].ki > 0.0 && (!saturated || e(i) * a < 0.0)) {
      integral_(i) = std::clamp(integral_(i) + e(i) * dt, -i_max, i_max);
      a = pd + g[i].ki * integral_(i);
    } else if (g[i].ki <= 0.0) {
      integral_(i) = 0.0;
    }
    cmd.acceleration(i) = std::clamp(a, -a_max[i], a_max[i]);
  }
  const Eigen::Vector3d v_chaser = state.v_target - state.v_rel;
  cmd.velocity = v_chaser + cmd.acceleration * dt;

  if (perceptionAware()) {
    heading(state, dt, cmd);
  }
  return cmd;
}

void Pid::heading(const PursuitState & state, double dt, ControlCommand & cmd) const
{
  if (!state.has_position || !std::isfinite(state.heading) || state.p_rel.head<2>().norm() <= 1e-3) {
    return;
  }
  const double bearing = std::atan2(state.p_rel.y(), state.p_rel.x());
  const double r_max = param("r_max", 1.2);
  const double r = std::clamp(param("k_psi", 2.0) * wrapAngle(bearing - state.heading), -r_max, r_max);
  cmd.yaw = wrapAngle(state.heading + r * dt);
  cmd.yaw_rate = r;
}

}  // namespace aero_pursuit::control
