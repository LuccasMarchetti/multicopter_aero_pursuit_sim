#pragma once

#include "aero_pursuit/control/pursuit_types.hpp"

#include <map>
#include <string>
#include <vector>

namespace aero_pursuit::control
{

/// PID pursuit law (src/control/pid.cpp): the baseline the MPC is compared with. Same input
/// (PursuitState) and output (ControlCommand: acceleration + the velocity it leads to after one
/// cycle, optional heading) as control::Mpc, so the PX4 sees the same kind of setpoint.
///
/// Per axis i, with the standoff point of the MPC (p_ref = standoff · line of sight, horizontal
/// when ref_horizontal = 1) and e = p_rel − p_ref:
///   a_i = kp e_i + kd ė_i + ki ∫e_i  (+ a_target,i),   ė = v_rel
/// The relative position obeys ë = a_target − a, so the loop is a double integrator:
///   PD:  s² + kd s + kp                      -> kp = ωn², kd = 2 ζ ωn
///   PID: (s² + 2 ζ ωn s + ωn²)(s + α ωn)    -> kp = ωn² (1 + 2 ζ α), kd = ωn (2 ζ + α), ki = α ωn³
/// With design = 1 (default) the gains come from (ωn, ζ, α) of each channel (xy, z); with
/// design = 0 the gains kp_*, kd_*, ki_* are used as written. |a_i| <= a_max (per axis, as the
/// MPC bounds); the integral only grows while the command is not saturated (anti-windup).
///
/// Heading (yaw_mode 3): proportional on the bearing to the target, r = k_psi (atan2(p_y, p_x) − ψ),
/// |r| <= r_max. yaw_mode 0: no heading command (the node holds it).
///
/// GCS numbers (`pid.params.<name>`): design, wn_xy, zeta_xy, alpha_xy, wn_z, zeta_z, alpha_z,
/// kp_xy, kd_xy, ki_xy, kp_z, kd_z, ki_z, i_max, a_max_xy, a_max_z, ff_accel, ref_horizontal,
/// yaw_mode, k_psi, r_max.
class Pid
{
public:
  struct Gains
  {
    double kp = 0.0, kd = 0.0, ki = 0.0;
  };

  std::string name() const {return "pid";}
  std::string label() const;
  void reset();
  ControlCommand compute(const PursuitState & state, double dt);
  void setParameter(const std::string & name, double value);
  void eraseParameter(const std::string & name);
  bool perceptionAware() const;
  /// Heading law alone (whatever yaw_mode): sets cmd.yaw / cmd.yaw_rate toward the target. Used by
  /// compute() with yaw_mode 3 and by the node with controller = mpc_pid (MPC translation + this).
  void heading(const PursuitState & state, double dt, ControlCommand & cmd) const;

  /// Gains of one channel ("xy" or "z") with the current parameters.
  Gains gains(const std::string & channel) const;
  /// Pole placement for the double integrator (see above); alpha = 0 gives the PD.
  static Gains placePoles(double wn, double zeta, double alpha);

private:
  double param(const std::string & name, double fallback) const;

  std::map<std::string, double> params_;
  Eigen::Vector3d integral_ = Eigen::Vector3d::Zero();
};

}  // namespace aero_pursuit::control
