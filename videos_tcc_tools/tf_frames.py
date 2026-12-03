#!/usr/bin/env python3
import sys, collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static']))
c = collections.Counter()
while r.has_next():
    tp, data, _ = r.read_next()
    for tr in deserialize_message(data, TFMessage).transforms:
        c[(tp, tr.header.frame_id, tr.child_frame_id)] += 1
for k, v in sorted(c.items()):
    print(v, *k)
