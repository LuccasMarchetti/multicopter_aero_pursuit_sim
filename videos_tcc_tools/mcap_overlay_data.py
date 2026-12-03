#!/usr/bin/env python3
"""Extrai de uma sessão (MCAP) o que o overlay de vídeo da GCS usa, em JSON:
  detection: /target_detection (stamp do header = quadro processado, mais o instante gravado)
  status:    /pursuit/status (instante gravado; o HUD da GCS mostra o último recebido)
Os instantes estão em tempo de simulação (s).

  mcap_overlay_data.py <sessão> <saída.json>
"""
import json
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def num(v):
    v = float(v)
    return None if math.isnan(v) or math.isinf(v) else v


def main():
    session, out = sys.argv[1], sys.argv[2]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=session, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/target_detection', '/pursuit/status']))
    Det = get_message('aero_pursuit/msg/TargetDetection')
    St = get_message('aero_pursuit/msg/PursuitStatus')
    det, st = [], []
    while r.has_next():
        topic, data, t_log = r.read_next()
        t_log *= 1e-9
        if topic == '/target_detection':
            m = deserialize_message(data, Det)
            det.append({'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 't': t_log,
                        'status': m.status, 'score': num(m.score), 'x': m.x, 'y': m.y, 'width': m.width,
                        'height': m.height, 'image_width': m.image_width, 'image_height': m.image_height,
                        'has_depth': m.has_depth, 'depth': num(m.depth),
                        'processing_time_ms': num(m.processing_time_ms)})
        else:
            m = deserialize_message(data, St)
            st.append({'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 't': t_log,
                       'mode_name': m.mode_name, 'controller': m.controller, 'range': num(m.range),
                       'chaser_velocity': [num(x) for x in m.chaser_velocity],
                       'chaser_yaw_rate': num(m.chaser_yaw_rate),
                       'target_velocity': [num(x) for x in m.target_velocity],
                       'target_turn_rate': num(m.target_turn_rate)})
    json.dump({'detection': det, 'status': st}, open(out, 'w'))
    print(f'{len(det)} detecções, {len(st)} status -> {out}')


if __name__ == '__main__':
    main()
