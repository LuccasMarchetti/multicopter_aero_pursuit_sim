#!/usr/bin/env python3
"""Virtual target for the reference tests: steps (scenarios/studies/degraus*.yaml) and sinusoids
(scenarios/studies/seno*.yaml). Replaces step_reference.py and sine_reference.py.

While /scenario/status is RUNNING one of these runs, publishes the relative state of a virtual
target on /target_3d_state_filtered (the control law input, in place of the estimator: the real
target is out of the camera and the tracker never acquires, so the estimator publishes nothing).
Any other run is left alone. The virtual target is placed relative to the pursuer position and
heading at the start of the run (PX4 local position, ENU).

Steps, run id degraus_<variant>_r<n> (variant with 'rumo' = heading steps, else xyz):
  xyz  (target_distance 0): offset (0,0,0) -> +2 m x (6 s) -> +2 m y (16 s) -> +2 m z (26 s)
       -> (0,0,0) (36 s): the pursuer must go onto the point.
  rumo (target_distance 7): 7 m away at bearing psi0 -> psi0+45 deg (6 s) -> psi0 (16 s)
       -> psi0-45 deg (26 s) -> psi0 (36 s), around the start point: heading steps only.
  CSV <out>/degraus/<date>_<time>_<run_id>.csv: t,elapsed,ref_x,ref_y,ref_z,p_x,p_y,p_z,psi

Sinusoids, run id seno_f<freq>_<axis>-A<k>_r<n> (freq with '_' for the point; axis x, y, z or rumo;
amplitude index k = 1..4), still for the first T_SETTLE s, then:
  x, y, z (target_distance 0): offset along the axis = A sin(2 pi f t), A = 0.1, 1, 10, 20 m
  rumo    (target_distance 7): bearing = psi0 + A sin(2 pi f t), A = 1, 10, 80, 180 deg, at 7 m
  On x, y, z the virtual target velocity goes too, as a real moving target would give it. The heading
  point is sent as stationary (velocity 0, like the heading steps): the controllers keep the standoff
  along the line of sight, so the start position stays the equilibrium and the response is the
  heading loop alone (with the tangential velocity sent, the pursuer followed it sideways).
  Variant suffixes after the amplitude (e.g. x-A1-n5, a study axis) are allowed and ignored here.
  Several axes at once (axis xy, xyc, xz or xyz; amplitude A1..A4 of x, y, z, same on each axis):
    xy, xz, xyz: the same A sin(2 pi f t) on each axis (in phase: a straight line, 45 deg)
    xyc: x = A sin, y = A (cos - 1) (circle of radius A through the start point, constant speed)
  CSV <out>/seno/<date>_<time>_<run_id>.csv: t,elapsed,ref_x,ref_y,ref_z,ref_vx,ref_vy,ref_vz,bearing,
                               p_x,p_y,p_z,v_x,v_y,v_z,psi,est_x,est_y,est_z
  (est_*: via_estimator only, target position estimated by the filter: /target_3d_state_filtered +
   pursuer position at reception; empty in direct runs)

Parameters, read at the start of each run (a study sets them like any node's):
  csv_dir (''): folder of the CSVs (run_study.py sets <study folder>/virtual); '' = <out>/seno|degraus
  via_estimator (false): true = the virtual target goes through the Kalman filter
    (target_estimator_node) as a measurement on /target_3d_position (frame x500_depth_0_enu) at
    measurement_rate [Hz] (30, the camera's) with Gaussian noise measurement_noise [m] (0.05) per
    axis, instead of being published directly as the filtered state.

The reference point (local ENU) is also published on /virtual_target (PointStamped).

  python3 virtual_target.py --ros-args -p use_sim_time:=true [-p out:=/home/aero/aero_pursuit/datasets]
"""
import math
import os
import random
import re
import time
import zlib

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from aero_pursuit.msg import ScenarioStatus

RUNNING = 3
HEADING_D = 7.0                  # [m] distance of the virtual target in the heading tests
# Steps: (time [s], offset) and (time [s], bearing offset [deg])
STEPS_XYZ = [(0.0, (0, 0, 0)), (6.0, (2, 0, 0)), (16.0, (2, 2, 0)), (26.0, (2, 2, 2)), (36.0, (0, 0, 0))]
STEPS_HEADING = [(0.0, 0.0), (6.0, 45.0), (16.0, 0.0), (26.0, -45.0), (36.0, 0.0)]
# Sinusoids
T_SETTLE = 5.0
AMP_M = [0.1, 1.0, 10.0, 20.0]
AMP_DEG = [1.0, 10.0, 80.0, 180.0]
SINE_RE = re.compile(r'^seno_f([0-9_]+?)_(xyz|xyc|xy|xz|x|y|z|rumo)-A([1-4])(?:-[A-Za-z0-9_]+)*_r\d+$')

STEP_COLUMNS = 't,elapsed,ref_x,ref_y,ref_z,p_x,p_y,p_z,psi'
SINE_COLUMNS = ('t,elapsed,ref_x,ref_y,ref_z,ref_vx,ref_vy,ref_vz,bearing,'
                'p_x,p_y,p_z,v_x,v_y,v_z,psi,est_x,est_y,est_z')


def test_of(run_id):
    """What the run asks for: ('step', 'xyz'|'rumo'), ('sine', f, axis, amplitude) or None."""
    if run_id.startswith('degraus'):
        return ('step', 'rumo' if 'rumo' in run_id else 'xyz')
    m = SINE_RE.match(run_id)
    if m:
        axis, k = m.group(2), int(m.group(3)) - 1
        amp = math.radians(AMP_DEG[k]) if axis == 'rumo' else AMP_M[k]
        return ('sine', float(m.group(1).replace('_', '.')), axis, amp)
    return None


def latest(schedule, t):
    """Value of a step schedule [(t_k, value)] at time t."""
    value = schedule[0][1]
    for t_k, v in schedule:
        if t >= t_k:
            value = v
    return value


def reference(test, e, p0, psi0):
    """Virtual target (position, velocity, bearing) at e seconds into the run, local ENU."""
    if test[0] == 'step':
        if test[1] == 'xyz':
            off = latest(STEPS_XYZ, e)
            return [p0[i] + off[i] for i in range(3)], [0.0, 0.0, 0.0], psi0
        b = psi0 + math.radians(latest(STEPS_HEADING, e))
        return [p0[0] + HEADING_D * math.cos(b), p0[1] + HEADING_D * math.sin(b), p0[2]], [0.0, 0.0, 0.0], b
    _, f, axis, amp = test
    w = 2 * math.pi * f
    tau = e - T_SETTLE
    s, c = (math.sin(w * tau), math.cos(w * tau)) if tau >= 0 else (0.0, 0.0)
    if axis == 'rumo':
        b = psi0 + amp * s
        return [p0[0] + HEADING_D * math.cos(b), p0[1] + HEADING_D * math.sin(b), p0[2]], [0.0, 0.0, 0.0], b
    pos, vel = list(p0), [0.0, 0.0, 0.0]
    if axis == 'xyc':   # circle through the start point
        pos[0] += amp * s
        vel[0] = amp * w * c
        if tau >= 0:
            pos[1] += amp * (c - 1.0)
            vel[1] = -amp * w * s
        return pos, vel, psi0
    for i in ('xyz'.index(a) for a in axis):
        pos[i] += amp * s
        vel[i] = amp * w * c
    return pos, vel, psi0


class VirtualTarget(Node):
    def __init__(self):
        super().__init__('virtual_target')
        self.out = self.declare_parameter('out', '/home/aero/aero_pursuit/datasets').value
        self.declare_parameter('csv_dir', '')   # run_study.py: <study folder>/virtual; '' = <out>/seno|degraus
        self.declare_parameter('via_estimator', False)
        self.declare_parameter('measurement_rate', 30.0)
        self.declare_parameter('measurement_noise', 0.05)
        self.pub = self.create_publisher(Odometry, '/target_3d_state_filtered', 10)
        self.pub_meas = self.create_publisher(PointStamped, '/target_3d_position', 10)
        self.create_subscription(Odometry, '/target_3d_state_filtered', self.on_estimate, 10)
        self.est = None        # last relative estimate the law received
        self.mode = None       # (via_estimator, period, noise) of the current run
        self.next_meas = 0.0
        self.rng = random.Random()
        self.pub_ref = self.create_publisher(PointStamped, '/virtual_target', 10)
        self.create_subscription(ScenarioStatus, '/scenario/status', self.on_status, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_lpos, qos_profile_sensor_data)
        self.p = self.v = self.psi = None
        self.run = None        # (run_id, test, t0, p0, psi0)
        self.csv = None
        self.create_timer(0.01, self.tick)   # 100 Hz (the 20 Hz sinusoid needs more than 50)
        self.get_logger().info('virtual_target ready (waiting for a degraus_* or seno_* run)')

    def on_estimate(self, m):
        # Only through the estimator (a direct run receives its own message back). Absolute
        # position with the pursuer position at reception, so est_* - ref_* is the filter's error.
        if not (self.mode and self.mode[0]) or self.p is None:
            return
        p = m.pose.pose.position
        self.est = (self.p[0] + p.x, self.p[1] + p.y, self.p[2] + p.z)

    def on_lpos(self, m):
        if not (m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid):
            return
        self.p = (m.y, m.x, -m.z)            # NED -> ENU
        self.v = (m.vy, m.vx, -m.vz)
        self.psi = math.pi / 2 - m.heading if math.isfinite(m.heading) else None

    def on_status(self, s):
        test = test_of(s.run_id) if s.state == RUNNING else None
        # elapsed < 2: a node (re)started in the middle of a run leaves that run alone.
        if test and (self.run is None or self.run[0] != s.run_id) and self.p is not None and s.elapsed < 2.0:
            t0 = self.get_clock().now().nanoseconds * 1e-9 - s.elapsed
            self.run = (s.run_id, test, t0, self.p, self.psi or 0.0)
            via = bool(self.get_parameter('via_estimator').value)
            rate = float(self.get_parameter('measurement_rate').value)
            self.mode = (via, 1.0 / max(rate, 1.0), float(self.get_parameter('measurement_noise').value))
            self.next_meas = 0.0
            self.est = None
            self.rng.seed(zlib.crc32(s.run_id.encode()))   # same noise sequence for the same run id
            folder = (str(self.get_parameter('csv_dir').value)
                      or os.path.join(self.out, 'degraus' if test[0] == 'step' else 'seno'))
            os.makedirs(folder, exist_ok=True)
            # Wall-clock prefix, like the session folders: the MPC and PD studies share run ids.
            self.csv = open(os.path.join(folder, time.strftime('%Y%m%d_%H%M%S_') + s.run_id + '.csv'), 'w',
                            buffering=1)   # line by line: a killed node leaves whole rows
            self.csv.write((STEP_COLUMNS if test[0] == 'step' else SINE_COLUMNS) + '\n')
            self.get_logger().info(f'run {s.run_id}: {test}, p0 {self.p}, psi0 {self.psi}, '
                                   f'via_estimator {self.mode}')
        elif not test and self.run is not None:
            self.get_logger().info(f'run {self.run[0]} ended')
            self.run = None
            if self.csv:
                self.csv.close()
                self.csv = None

    def tick(self):
        if self.run is None or self.p is None:
            return
        run_id, test, t0, p0, psi0 = self.run
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        e = t - t0
        ref, vref, bearing = reference(test, e, p0, psi0)
        r = PointStamped()
        r.header.stamp = now.to_msg()
        r.header.frame_id = 'px4_local_enu'
        r.point.x, r.point.y, r.point.z = ref
        self.pub_ref.publish(r)
        if self.mode and self.mode[0]:
            if t >= self.next_meas:   # camera-like measurement for the Kalman filter
                nxt = self.next_meas + self.mode[1]
                self.next_meas = nxt if nxt > t else t + self.mode[1]
                z = PointStamped()
                z.header.stamp = now.to_msg()
                z.header.frame_id = 'x500_depth_0_enu'
                z.point.x, z.point.y, z.point.z = (
                    ref[i] - self.p[i] + self.rng.gauss(0.0, self.mode[2]) for i in range(3))
                self.pub_meas.publish(z)
        else:
            o = Odometry()
            o.header.stamp = now.to_msg()
            o.header.frame_id = 'x500_depth_0_enu'
            o.child_frame_id = 'target_estimate'
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (
                ref[0] - self.p[0], ref[1] - self.p[1], ref[2] - self.p[2])
            o.pose.pose.orientation.w = 1.0
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = (
                vref[0] - self.v[0], vref[1] - self.v[1], vref[2] - self.v[2])
            self.pub.publish(o)
        self.write_csv(test, t, e, ref, vref, bearing)

    def write_csv(self, test, t, e, ref, vref, bearing):
        if self.csv:
            if test[0] == 'step':
                self.csv.write(f'{t:.4f},{e:.4f},{ref[0]:.4f},{ref[1]:.4f},{ref[2]:.4f},'
                               f'{self.p[0]:.4f},{self.p[1]:.4f},{self.p[2]:.4f},{self.psi or 0.0:.5f}\n')
            else:
                self.csv.write(f'{t:.4f},{e:.4f},{ref[0]:.4f},{ref[1]:.4f},{ref[2]:.4f},'
                               f'{vref[0]:.4f},{vref[1]:.4f},{vref[2]:.4f},{bearing:.5f},'
                               f'{self.p[0]:.4f},{self.p[1]:.4f},{self.p[2]:.4f},'
                               f'{self.v[0]:.4f},{self.v[1]:.4f},{self.v[2]:.4f},{self.psi or 0.0:.5f},'
                               + (','.join(f'{self.est[i]:.4f}' for i in range(3))
                                  if self.est else ',,') + '\n')


def main():
    rclpy.init()
    node = VirtualTarget()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.csv:
            node.csv.close()


if __name__ == '__main__':
    main()
