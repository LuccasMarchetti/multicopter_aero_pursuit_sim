#!/usr/bin/env python3
"""Virtual target for the sinusoidal reference tests (scenarios/studies/seno*.yaml).

Same idea as step_reference.py: while /scenario/status is RUNNING, publishes the relative state of a
virtual target on /target_3d_state_filtered (the law input; the real target is out of the camera and
the tracker never acquires, so the estimator publishes nothing). Acts only on runs whose id is
    seno_f<freq>_<axis>-A<k>_r<n>        e.g. seno_f0_05_x-A3_r1
(freq with '_' for the decimal point; axis x, y, z or rumo; amplitude index k = 1..4):

  x, y, z (target_distance 0): the point oscillates along that axis around the start position,
          offset = A sin(2 pi f (t - T_SETTLE)), A = 0.1, 1, 10, 20 m; velocity = its derivative.
  rumo    (target_distance 7): the point turns around the start position at 7 m,
          bearing = psi0 + A sin(...), A = 1, 10, 80, 180 deg, and is sent as STATIONARY (velocity 0,
          like the heading steps). The controllers keep the standoff along the line of sight, so the
          start position stays the equilibrium and the response is the heading loop alone; with the
          tangential velocity sent, the pursuer followed it sideways and the line of sight barely moved.

Before T_SETTLE the point stays at the start (offset 0). On x, y, z the virtual target's velocity is sent too,
as a real moving target would give it (v_rel = v_target - v_pursuer).

Reference and pursuer state go to /sine_reference (PointStamped) and <out>/<run_id>.csv.

  python3 sine_reference.py --ros-args -p use_sim_time:=true [-p out:=/home/aero/aero_pursuit/datasets/seno]
"""
import math
import os
import re
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from aero_pursuit.msg import ScenarioStatus

RUNNING = 3
T_SETTLE = 5.0
RUMO_D = 7.0
AMP_M = [0.1, 1.0, 10.0, 20.0]
AMP_DEG = [1.0, 10.0, 80.0, 180.0]
RUN_RE = re.compile(r'^seno_f([0-9_]+?)_(x|y|z|rumo)-A([1-4])_r\d+$')


def parse(run_id):
    m = RUN_RE.match(run_id)
    if not m:
        return None
    f = float(m.group(1).replace('_', '.'))
    axis, k = m.group(2), int(m.group(3)) - 1
    amp = math.radians(AMP_DEG[k]) if axis == 'rumo' else AMP_M[k]
    return f, axis, amp


class SineReference(Node):
    def __init__(self):
        super().__init__('sine_reference')
        self.out = self.declare_parameter('out', '/home/aero/aero_pursuit/datasets/seno').value
        self.pub = self.create_publisher(Odometry, '/target_3d_state_filtered', 10)
        self.pub_ref = self.create_publisher(PointStamped, '/sine_reference', 10)
        self.create_subscription(ScenarioStatus, '/scenario/status', self.on_status, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_lpos, qos_profile_sensor_data)
        self.p = self.v = None
        self.psi = None
        self.run = None        # (run_id, f, axis, amp, t0, p0, psi0)
        self.csv = None
        self.create_timer(0.01, self.tick)   # 100 Hz
        self.get_logger().info('sine_reference ready (waiting for a seno_* run)')

    def on_lpos(self, m):
        if not (m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid):
            return
        self.p = (m.y, m.x, -m.z)            # NED -> ENU
        self.v = (m.vy, m.vx, -m.vz)
        self.psi = math.pi / 2 - m.heading if math.isfinite(m.heading) else None

    def on_status(self, s):
        running = s.state == RUNNING
        cfg = parse(s.run_id) if running else None
        # elapsed < 2: a node (re)started in the middle of a run leaves that run alone.
        if cfg and (self.run is None or self.run[0] != s.run_id) and self.p is not None and s.elapsed < 2.0:
            t0 = self.get_clock().now().nanoseconds * 1e-9 - s.elapsed
            self.run = (s.run_id, *cfg, t0, self.p, self.psi or 0.0)
            os.makedirs(self.out, exist_ok=True)
            # Wall-clock prefix, like the session folders: the MPC and PD studies share run ids.
            name = time.strftime('%Y%m%d_%H%M%S_') + s.run_id + '.csv'
            self.csv = open(os.path.join(self.out, name), 'w')
            self.csv.write('t,elapsed,ref_x,ref_y,ref_z,ref_vx,ref_vy,ref_vz,bearing,'
                           'p_x,p_y,p_z,v_x,v_y,v_z,psi\n')
            self.get_logger().info(f'run {s.run_id}: f {cfg[0]} Hz, axis {cfg[1]}, A {cfg[2]:.4g}, '
                                   f'p0 {self.p}, psi0 {self.psi}')
        elif not running and self.run is not None:
            self.get_logger().info(f'run {self.run[0]} ended')
            self.run = None
            if self.csv:
                self.csv.close()
                self.csv = None

    def tick(self):
        if self.run is None or self.p is None:
            return
        run_id, f, axis, amp, t0, p0, psi0 = self.run
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        e = t - t0
        w = 2 * math.pi * f
        tau = max(0.0, e - T_SETTLE)
        s, c = (math.sin(w * tau), math.cos(w * tau)) if e >= T_SETTLE else (0.0, 0.0)
        ref, vref, bearing = list(p0), [0.0, 0.0, 0.0], psi0
        if axis == 'rumo':
            bearing = psi0 + amp * s
            ref = [p0[0] + RUMO_D * math.cos(bearing), p0[1] + RUMO_D * math.sin(bearing), p0[2]]
        else:
            i = 'xyz'.index(axis)
            ref[i] += amp * s
            vref[i] = amp * w * c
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
        r = PointStamped()
        r.header = o.header
        r.header.frame_id = 'px4_local_enu'
        r.point.x, r.point.y, r.point.z = ref
        self.pub_ref.publish(r)
        if self.csv:
            self.csv.write(f'{t:.4f},{e:.4f},{ref[0]:.4f},{ref[1]:.4f},{ref[2]:.4f},'
                           f'{vref[0]:.4f},{vref[1]:.4f},{vref[2]:.4f},{bearing:.5f},'
                           f'{self.p[0]:.4f},{self.p[1]:.4f},{self.p[2]:.4f},'
                           f'{self.v[0]:.4f},{self.v[1]:.4f},{self.v[2]:.4f},{self.psi or 0.0:.5f}\n')


def main():
    rclpy.init()
    rclpy.spin(SineReference())


if __name__ == '__main__':
    main()
