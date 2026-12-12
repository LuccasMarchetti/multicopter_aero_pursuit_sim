#!/usr/bin/env python3
"""Virtual target for the step tests (scenarios/studies/degraus.yaml).

While /scenario/status is RUNNING, publishes the relative state of a virtual, stationary target on
/target_3d_state_filtered (the MPC input, in place of the estimator: the real target is out of the
camera, so the estimator publishes nothing). The virtual target is placed relative to the pursuer
position and heading at the start of the run (PX4 local position, ENU):

  variant xyz  (target_distance 0): offset (0,0,0) -> +2 m x (6 s) -> +2 m y (16 s) -> +2 m z (26 s)
               -> (0,0,0) (36 s): the pursuer must go onto the point.
  variant rumo (target_distance 7): 7 m away from the pursuer's CURRENT position, at bearing psi0
       -> psi0+45 deg (6 s) -> psi0 (16 s)
               -> psi0-45 deg (26 s) -> psi0 (36 s), around the start point: heading steps only.

The reference (virtual target in the local ENU frame) is also published on /step_reference
(PointStamped) and appended to <out>/<run_id>.csv.

  python3 step_reference.py --ros-args -p use_sim_time:=true [-p out:=/home/aero/aero_pursuit/datasets/degraus]
"""
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleLocalPosition
from aero_pursuit.msg import ScenarioStatus

RUNNING = 3
XYZ = [(0.0, (0, 0, 0)), (6.0, (2, 0, 0)), (16.0, (2, 2, 0)), (26.0, (2, 2, 2)), (36.0, (0, 0, 0))]
RUMO_D = 7.0
RUMO = [(0.0, 0.0), (6.0, 45.0), (16.0, 0.0), (26.0, -45.0), (36.0, 0.0)]


def at(schedule, t):
    value = schedule[0][1]
    for t_k, v in schedule:
        if t >= t_k:
            value = v
    return value


class StepReference(Node):
    def __init__(self):
        super().__init__('step_reference')
        self.out = self.declare_parameter('out', '/home/aero/aero_pursuit/datasets/degraus').value
        self.pub = self.create_publisher(Odometry, '/target_3d_state_filtered', 10)
        self.pub_ref = self.create_publisher(PointStamped, '/step_reference', 10)
        self.create_subscription(ScenarioStatus, '/scenario/status', self.on_status, 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_lpos, qos_profile_sensor_data)
        self.p = self.v = None
        self.psi = None
        self.run = None        # (run_id, variant, t0, p0, psi0)
        self.csv = None
        self.create_timer(0.02, self.tick)   # 50 Hz
        self.get_logger().info('step_reference ready (waiting for RUNNING)')

    def on_lpos(self, m):
        if not (m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid):
            return
        self.p = (m.y, m.x, -m.z)            # NED -> ENU
        self.v = (m.vy, m.vx, -m.vz)
        self.psi = math.pi / 2 - m.heading if math.isfinite(m.heading) else None

    def on_status(self, s):
        running = s.state == RUNNING and not s.run_id.startswith('seno_')   # seno_*: sine_reference.py
        # elapsed < 2: a node (re)started in the middle of a run leaves that run alone.
        if running and (self.run is None or self.run[0] != s.run_id) and self.p is not None and s.elapsed < 2.0:
            t0 = self.get_clock().now().nanoseconds * 1e-9 - s.elapsed
            variant = 'rumo' if 'rumo' in s.run_id else 'xyz'
            self.run = (s.run_id, variant, t0, self.p, self.psi or 0.0)
            os.makedirs(self.out, exist_ok=True)
            # Wall-clock prefix, like the session folders: repeated studies share run ids.
            name = time.strftime('%Y%m%d_%H%M%S_') + s.run_id + '.csv'
            self.csv = open(os.path.join(self.out, name), 'w')
            self.csv.write('t,elapsed,ref_x,ref_y,ref_z,p_x,p_y,p_z,psi\n')
            self.get_logger().info(f'run {s.run_id}: variant {variant}, p0 {self.p}, psi0 {self.psi}')
        elif not running and self.run is not None:
            self.get_logger().info(f'run {self.run[0]} ended')
            self.run = None
            if self.csv:
                self.csv.close()
                self.csv = None

    def tick(self):
        if self.run is None or self.p is None:
            return
        run_id, variant, t0, p0, psi0 = self.run
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        e = t - t0
        if variant == 'xyz':
            off = at(XYZ, e)
            ref = tuple(p0[i] + off[i] for i in range(3))
        else:
            b = psi0 + math.radians(at(RUMO, e))
            # Around the pursuer's current position, moving with it: only the bearing changes, so the
            # position loop has nothing to do and the response is the heading loop alone.
            ref = (self.p[0] + RUMO_D * math.cos(b), self.p[1] + RUMO_D * math.sin(b), self.p[2])
        o = Odometry()
        o.header.stamp = now.to_msg()
        o.header.frame_id = 'x500_depth_0_enu'
        o.child_frame_id = 'target_estimate'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (
            ref[0] - self.p[0], ref[1] - self.p[1], ref[2] - self.p[2])
        o.pose.pose.orientation.w = 1.0
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = (
            (-self.v[0], -self.v[1], -self.v[2]) if variant == 'xyz' else (0.0, 0.0, 0.0))
        # xyz: stationary target, v_rel = -v_pursuer; rumo: the target moves with the pursuer, v_rel = 0
        self.pub.publish(o)
        r = PointStamped()
        r.header = o.header
        r.header.frame_id = 'px4_local_enu'
        r.point.x, r.point.y, r.point.z = ref
        self.pub_ref.publish(r)
        if self.csv:
            self.csv.write(f'{t:.4f},{e:.4f},{ref[0]:.4f},{ref[1]:.4f},{ref[2]:.4f},'
                           f'{self.p[0]:.4f},{self.p[1]:.4f},{self.p[2]:.4f},{self.psi or 0.0:.5f}\n')


def main():
    rclpy.init()
    rclpy.spin(StepReference())


if __name__ == '__main__':
    main()
