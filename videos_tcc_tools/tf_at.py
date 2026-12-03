#!/usr/bin/env python3
"""Posições (TF world->frame) num instante de simulação de um MCAP: tf_at.py <sessão> <t>"""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf']))
t0 = float(sys.argv[2]); best = {}
while r.has_next():
    _, data, _ = r.read_next()
    for tr in deserialize_message(data, TFMessage).transforms:
        t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        k = (tr.header.frame_id, tr.child_frame_id)
        if abs(t - t0) < abs(best.get(k, (1e9,))[0] - t0):
            p = tr.transform.translation
            best[k] = (t, round(p.x, 2), round(p.y, 2), round(p.z, 2))
for k, v in sorted(best.items()):
    if abs(v[0] - t0) < 0.2 and k[0] in ('world', 'map', 'lawn', 'odom'):
        print(k, v)
