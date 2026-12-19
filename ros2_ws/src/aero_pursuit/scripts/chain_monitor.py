#!/usr/bin/env python3
"""Live checks of the perception -> estimation -> control chain, for the GCS Monitor tab.

Two outputs:

/monitor/kf (KfMonitor), one per filter estimate, simulation only:
    the estimate (/target_3d_state_filtered) against the simulator truth (/tf: world -> target and
    world -> pursuer). e = estimate - truth; sigma from the published covariance; NEES = e' P^-1 e.
    Window statistics: RMS, fraction of samples inside +-2 sigma on every axis, mean NEES. A
    consistent filter has ~95 % inside 2 sigma and a mean NEES near 3; much lower means the filter
    is too pessimistic (sigma too big), much higher means it trusts itself too much.
    Also the window mean of the error (bias, e.g. the camera depth bias) and the mean NEES with that
    mean taken out, which separates a constant offset from a filter that is too sure of itself.

/monitor/latency (LatencyMonitor), at 2 Hz:
    how old the information is when it reaches each stage. The image stamp travels down the chain
    (detection, 3D position and estimate keep it), so age = clock now - header.stamp is the time
    since the camera took the picture. Stages:
        camera       /camera/camera_info        (same stamp as the image, without the pixels)
        detection    /target_detection          (tracker output)
        position_3d  /target_3d_position        (tracker box + depth)
        estimate     /target_3d_state_filtered  (Kalman filter)
        control      /pursuit/status.target_age (age of the estimate when the control law ran)
    Ages use the ROS clock (simulation time in the simulators).

    ros2 run aero_pursuit chain_monitor.py --ros-args -p use_sim_time:=true
"""
from collections import deque
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo
from aero_pursuit.msg import KfMonitor, LatencyMonitor, PursuitStatus, TargetDetection


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class ChainMonitor(Node):
    def __init__(self):
        super().__init__('chain_monitor')
        self.world = self.declare_parameter('world_frame', 'lawn').value
        self.target = self.declare_parameter('target_frame', 'X4').value
        self.pursuer = self.declare_parameter('pursuer_frame', 'x500_depth_0').value
        self.window = self.declare_parameter('window', 10.0).value   # [s] statistics window

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub_kf = self.create_publisher(KfMonitor, '/monitor/kf', 10)
        self.pub_lat = self.create_publisher(LatencyMonitor, '/monitor/latency', 10)

        # Filter consistency: (time, |e_p|^2, |e_v|^2, inside 2 sigma p, inside v, nees_p, nees_v)
        self.kf_hist = deque()
        self.kf_vec = deque()    # (time, e_p, e_v, P_p^-1, P_v^-1): for the bias and the NEES without it
        self.create_subscription(Odometry, '/target_3d_state_filtered', self.on_estimate, 10)

        # Latency: stage -> deque of (receive time, age [s])
        self.stages = ['camera', 'detection', 'position_3d', 'estimate', 'control']
        self.lat = {s: deque() for s in self.stages}
        self.create_subscription(CameraInfo, '/camera/camera_info',
                                 lambda m: self.age('camera', m.header.stamp), qos_profile_sensor_data)
        self.create_subscription(TargetDetection, '/target_detection',
                                 lambda m: self.age('detection', m.header.stamp), 10)
        self.create_subscription(PointStamped, '/target_3d_position',
                                 lambda m: self.age('position_3d', m.header.stamp), 10)
        self.create_subscription(PursuitStatus, '/pursuit/status', self.on_status, 10)
        self.create_timer(0.5, self.publish_latency)

    # --- Latency ----------------------------------------------------------------------------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def age(self, stage, stamp, value=None):
        now = self.now_s()
        a = value if value is not None else now - stamp_s(stamp)
        q = self.lat[stage]
        q.append((now, a))
        while q and q[0][0] < now - self.window:
            q.popleft()

    def on_status(self, m):
        if m.target_age >= 0.0:
            self.age('control', None, float(m.target_age))

    def publish_latency(self):
        now = self.now_s()
        out = LatencyMonitor()
        out.header.stamp = self.get_clock().now().to_msg()
        out.window = float(self.window)
        for s in self.stages:
            q = [x for x in self.lat[s] if x[0] >= now - self.window]
            ages = np.array([a for _, a in q]) * 1e3
            times = np.array([t for t, _ in q])
            out.stage.append(s)
            if len(ages) == 0:
                for f in (out.age_last, out.age_mean, out.age_p99, out.age_max, out.max_gap):
                    f.append(math.nan)
                out.rate.append(0.0)
                continue
            out.age_last.append(float(ages[-1]))
            out.age_mean.append(float(ages.mean()))
            out.age_p99.append(float(np.percentile(ages, 99)))
            out.age_max.append(float(ages.max()))
            out.rate.append(len(ages) / self.window)
            out.max_gap.append(float(np.diff(times).max() * 1e3) if len(times) > 1 else math.nan)
        self.pub_lat.publish(out)

    # --- Filter consistency -----------------------------------------------------------------
    def truth_rel(self, t):
        """Target position relative to the pursuer (world axes) at time t [s], or None."""
        try:
            tt = Time(seconds=t, clock_type=self.get_clock().clock_type)
            a = self.tf.lookup_transform(self.world, self.target, tt).transform.translation
            b = self.tf.lookup_transform(self.world, self.pursuer, tt).transform.translation
        except Exception:  # noqa: BLE001 (no truth at that time: not in the simulator, or too old)
            return None
        return np.array([a.x - b.x, a.y - b.y, a.z - b.z])

    def on_estimate(self, m):
        self.age('estimate', m.header.stamp)
        t = stamp_s(m.header.stamp)
        p = self.truth_rel(t)
        if p is None:
            return
        # Truth velocity by central difference (falls back to backward when t + h is not there yet).
        h = 0.05
        p_after, p_before = self.truth_rel(t + h), self.truth_rel(t - h)
        if p_before is None:
            return
        v = (p_after - p_before) / (2 * h) if p_after is not None else (p - p_before) / h

        est_p = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
        est_v = np.array([m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z])
        P_p = np.array(m.pose.covariance).reshape(6, 6)[:3, :3]
        P_v = np.array(m.twist.covariance).reshape(6, 6)[:3, :3]
        e_p, e_v = est_p - p, est_v - v
        s_p, s_v = np.sqrt(np.maximum(np.diag(P_p), 0)), np.sqrt(np.maximum(np.diag(P_v), 0))
        try:
            Pi_p, Pi_v = np.linalg.inv(P_p), np.linalg.inv(P_v)
            nees_p, nees_v = float(e_p @ Pi_p @ e_p), float(e_v @ Pi_v @ e_v)
        except np.linalg.LinAlgError:
            Pi_p = Pi_v = None
            nees_p = nees_v = math.nan
        vq = self.kf_vec
        if Pi_p is not None:
            vq.append((t, e_p, e_v, Pi_p, Pi_v))
        while vq and vq[0][0] < t - self.window:
            vq.popleft()

        q = self.kf_hist
        q.append((t, e_p @ e_p, e_v @ e_v, bool(np.all(np.abs(e_p) <= 2 * s_p)),
                  bool(np.all(np.abs(e_v) <= 2 * s_v)), nees_p, nees_v))
        while q and q[0][0] < t - self.window:
            q.popleft()
        w = np.array([x[1:] for x in q], dtype=float)

        out = KfMonitor()
        out.header = m.header
        out.e_p, out.e_v = e_p.astype(float).tolist(), e_v.astype(float).tolist()
        out.sigma_p, out.sigma_v = s_p.astype(float).tolist(), s_v.astype(float).tolist()
        out.nees_p, out.nees_v = nees_p, nees_v
        out.window = float(self.window)
        out.rmse_p, out.rmse_v = float(np.sqrt(w[:, 0].mean())), float(np.sqrt(w[:, 1].mean()))
        out.in_2sigma_p, out.in_2sigma_v = float(w[:, 2].mean()), float(w[:, 3].mean())
        out.mean_nees_p, out.mean_nees_v = float(np.nanmean(w[:, 4])), float(np.nanmean(w[:, 5]))
        if vq:
            b_p = np.mean([x[1] for x in vq], axis=0)
            b_v = np.mean([x[2] for x in vq], axis=0)
            out.bias_p, out.bias_v = b_p.astype(float).tolist(), b_v.astype(float).tolist()
            out.mean_nees_p_unbiased = float(np.mean([(x[1] - b_p) @ x[3] @ (x[1] - b_p) for x in vq]))
            out.mean_nees_v_unbiased = float(np.mean([(x[2] - b_v) @ x[4] @ (x[2] - b_v) for x in vq]))
        else:
            out.mean_nees_p_unbiased = out.mean_nees_v_unbiased = math.nan
        self.pub_kf.publish(out)


def main():
    rclpy.init()
    rclpy.spin(ChainMonitor())


if __name__ == '__main__':
    main()
