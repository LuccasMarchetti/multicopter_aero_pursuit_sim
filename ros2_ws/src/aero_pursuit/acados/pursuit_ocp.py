"""Optimal control problem (OCP) of the pursuit MPC, in acados.

Relative translational model + pursuer heading, ENU, discrete:

    x = [p_rel (3), v_rel (3), psi]   p_rel = p_target - p_chaser, v_rel idem; psi = pursuer heading
    u = [a_chaser (3), r]             pursuer acceleration [m/s^2] and yaw rate [rad/s]
                                      (the target: constant velocity)

    x[k+1] = A x[k] + B u[k]
        A = [[I, dt I, 0],            B = [[-dt^2/2 I, 0],
             [0,    I, 0],                 [-dt I,     0],
             [0,    0, 1]]                 [0,        dt]]

    Translation and heading are decoupled in the dynamics (the accelerations are in the world
    frame; the PX4 tilts the body for any heading). The heading matters for the camera only.

Cost (NONLINEAR_LS: 1/2 * || y(x, u) - yref ||^2_W at every stage):

    y(x, u) = [ p_rel (3); v_rel (3);                    linear entries
                cos(psi) - px/rho;  sin(psi) - py/rho;   camera direction minus the unit vector to
                                                         the target, reference 0
                a (3); r ]                               (12 entries; terminal: without a, r: 8)
    rho = sqrt(px^2 + py^2 + EPS)

    The two "bearing" entries cost q (2 - 2 cos(delta)), delta = atan2(py, px) - psi: the
    relative heading computed by the solver from the positions it is optimizing (no atan2, no
    wrap). Gauss-Newton linearizes y around the guess every cycle; its Jacobian
    d(p/rho)/dp = (I - n n^T)/rho lets the solver trade moving sideways for turning.

    W = diag(q_p, q_v, w_b, w_b, r_a, r_r), w_b chosen at run time by yaw_mode:
      0 (translational MPC): w_b = 0, the heading is held by the node
      3 (perception-aware, PAMPC, Falanga 2018): w_b = q_psi
    W_e = q_f * the state part of W.

Constraints:
    x[0] = measured state                         (lbx_0 = ubx_0, every cycle)
    |a_i| <= a_max per axis, |r| <= r_max          (box on u, run time)

N and DT are compile-time sizes of the solver. Each (N, dt) pair is a separate solver named
variant_name(N, dt) (its C functions carry that prefix, so several can live in one process):
the default pair below is compiled with the package; others are generated and compiled at run
time by the node when the GCS asks for them (mpc.params.N / mpc.params.dt, control/mpc.cpp).
"""
import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp

N = 20                 # default horizon steps
DT = 0.1               # default step [s] (horizon = N * DT = 2 s)
NX, NU = 7, 4
NY, NY_E = 6 + 2 + NU, 6 + 2   # p, v, 2 bearing entries, u
EPS = 1e-2             # [m^2] keeps rho > 0 (target straight above/below)

# Initial weights / limits (the GCS overrides them through mpc.params.*, control/mpc.cpp).
Q_P = (10.0, 10.0, 10.0)
Q_V = (1.0, 1.0, 1.0)
R_A = (0.5, 0.5, 0.5)
Q_F = 5.0
A_MAX = (3.0, 3.0, 2.0)
Q_PSI = 5.0            # bearing (framing) weight, PAMPC only
R_R = 0.5              # yaw rate weight
R_MAX = 1.2            # |r| bound [rad/s] (PX4 MC_YAWRATE_MAX is 200 deg/s)


def variant_name(n: int, dt: float) -> str:
    """Prefix of the generated C functions, e.g. pursuit_mpc_N20_dt100 (dt in milliseconds)."""
    return f"pursuit_mpc_N{int(n)}_dt{int(round(dt * 1000))}"


def cost_y(x, u=None):
    """Residuals of the NONLINEAR_LS cost (see the module docstring)."""
    px, py, psi = x[0], x[1], x[6]
    rho = ca.sqrt(px**2 + py**2 + EPS)
    y = ca.vertcat(x[:6], ca.cos(psi) - px / rho, ca.sin(psi) - py / rho)
    return y if u is None else ca.vertcat(y, u)


def model(dt: float, name: str) -> AcadosModel:
    x = ca.SX.sym("x", NX)
    u = ca.SX.sym("u", NU)
    I3, Z3 = np.eye(3), np.zeros((3, 3))
    z31, z13 = np.zeros((3, 1)), np.zeros((1, 3))
    A = np.block([[I3, dt * I3, z31],
                  [Z3, I3, z31],
                  [z13, z13, np.ones((1, 1))]])
    B = np.block([[-0.5 * dt**2 * I3, z31],      # minus: the pursuer acceleration closes the gap
                  [-dt * I3, z31],
                  [z13, dt * np.ones((1, 1))]])
    m = AcadosModel()
    m.name = name
    m.x = x
    m.u = u
    m.disc_dyn_expr = A @ x + B @ u
    m.cost_y_expr = cost_y(x, u)
    m.cost_y_expr_e = cost_y(x)
    return m


def ocp(n: int = N, dt: float = DT) -> AcadosOcp:
    name = variant_name(n, dt)
    o = AcadosOcp()
    o.name = name          # else acados names it ocp_<model>_<hash>
    o.model = model(dt, name)

    o.solver_options.N_horizon = n
    o.solver_options.tf = n * dt

    # Cost: y = cost_y(x, u); the bearing weights are set at run time (yaw_mode).
    o.cost.cost_type = "NONLINEAR_LS"
    o.cost.cost_type_e = "NONLINEAR_LS"
    o.cost.W = np.diag(Q_P + Q_V + (0.0, 0.0) + R_A + (R_R,))
    o.cost.yref = np.zeros(NY)
    o.cost.W_e = Q_F * np.diag(Q_P + Q_V + (0.0, 0.0))
    o.cost.yref_e = np.zeros(NY_E)

    o.constraints.x0 = np.zeros(NX)            # creates lbx_0 = ubx_0 on every state
    o.constraints.idxbu = np.arange(NU)
    o.constraints.lbu = -np.array(A_MAX + (R_MAX,))
    o.constraints.ubu = np.array(A_MAX + (R_MAX,))

    o.solver_options.integrator_type = "DISCRETE"     # disc_dyn_expr is the model itself
    o.solver_options.nlp_solver_type = "SQP_RTI"      # one QP per call (exact in mode 0)
    o.solver_options.hessian_approx = "GAUSS_NEWTON"  # J^T W J: exact for the linear entries
    o.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    o.solver_options.print_level = 0
    return o
