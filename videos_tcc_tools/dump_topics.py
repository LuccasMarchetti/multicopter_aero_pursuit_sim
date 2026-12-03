#!/usr/bin/env python3
"""Lista mensagens de tópicos de uma sessão (stamp de gravação e campos principais)."""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py import message_to_yaml
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
topics = sys.argv[2].split(',')
r.set_filter(rosbag2_py.StorageFilter(topics=topics))
lim = int(sys.argv[3]) if len(sys.argv) > 3 else 20
n = {}
while r.has_next():
    tp, data, t = r.read_next()
    n[tp] = n.get(tp, 0) + 1
    if n[tp] > lim:
        continue
    m = deserialize_message(data, get_message(types[tp]))
    print(f'{t*1e-9:.3f} {tp}: ' + message_to_yaml(m).replace('\n', ' ')[:300])
