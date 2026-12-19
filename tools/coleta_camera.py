#!/usr/bin/env python3
"""Bias and noise of the vision measurement at each stop of the camera collection scenarios
(scenarios/studies/coleta_camera*: still pursuer, target stopping at 3-15 m).

    tools/coleta_camera.py <session folders or study folders> [--csv out.csv]

For each stop (target still, from /scenario/status ground truth) it compares the measured target
position (/target_3d_position, pursuer camera frame) with the truth:
  - range: |measurement| against the true distance between the two drones (frame independent);
  - bias = mean of (measured - true) range, noise = its standard deviation (the R of the filter);
  - rate = measurements per second at the stop (lost target, depth not available...).
Needs the ROS 2 environment (rosbag2_py and the aero_pursuit messages).
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from geometry_msgs.msg import PointStamped
from aero_pursuit.msg import ScenarioStatus

STILL = 0.15     # [m/s] target speed below which it is at a stop
SETTLE = 1.0     # [s] skipped at the start of each stop


def stamp(h) -> float:
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read(session: Path):
    r = SequentialReader()
    r.open(StorageOptions(uri=str(session), storage_id='mcap'), ConverterOptions('', ''))
    meas, truth = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/target_3d_position':
            m = deserialize_message(data, PointStamped)
            meas.append((stamp(m.header), m.point.x, m.point.y, m.point.z))
        elif topic == '/scenario/status':
            m = deserialize_message(data, ScenarioStatus)
            roles = {d.role: d for d in m.drones}
            if m.state == ScenarioStatus.RUNNING and {'target', 'pursuer'} <= roles.keys():
                a, b = roles['target'], roles['pursuer']
                truth.append((stamp(m.header), a.position.x, a.position.y, a.position.z,
                              b.position.x, b.position.y, b.position.z,
                              np.linalg.norm([a.velocity.x, a.velocity.y, a.velocity.z])))
    return np.array(meas).reshape(-1, 4), np.array(truth).reshape(-1, 8)


def stops(truth):
    """(t0, t1) of each interval with the target still."""
    still = truth[:, 7] < STILL
    out, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = i
        if (not s or i == len(still) - 1) and start is not None:
            end = i if s else i - 1
            if truth[end, 0] - truth[start, 0] > 2 * SETTLE:
                out.append((truth[start, 0] + SETTLE, truth[end, 0]))
            start = None
    return out


def analyse(session: Path):
    info = yaml.safe_load((session / 'session_info.yaml').read_text()) or {}
    meas, truth = read(session)
    rows = []
    if not len(truth):
        return rows
    rng = np.linalg.norm(truth[:, 1:4] - truth[:, 4:7], axis=1)
    for t0, t1 in stops(truth):
        sel = (meas[:, 0] >= t0) & (meas[:, 0] <= t1) if len(meas) else np.array([], bool)
        mid = (t0 + t1) / 2
        k = np.searchsorted(truth[:, 0], mid)
        row = {'session': session.name, 'scenario': info.get('scenario', ''),
               'target_x': round(truth[k, 1], 2), 'target_y': round(truth[k, 2], 2), 'target_z': round(truth[k, 3], 2),
               'range_true': round(float(np.interp(mid, truth[:, 0], rng)), 2),
               'duration': round(t1 - t0, 1), 'measurements': int(sel.sum()),
               'rate_hz': round(sel.sum() / (t1 - t0), 1), 'bias_cm': '', 'noise_cm': ''}
        if sel.sum() >= 5:
            err = np.linalg.norm(meas[sel, 1:4], axis=1) - np.interp(meas[sel, 0], truth[:, 0], rng)
            row['bias_cm'] = round(100 * err.mean(), 1)
            row['noise_cm'] = round(100 * err.std(), 1)
        rows.append(row)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folders', nargs='+', type=Path)
    ap.add_argument('--csv', type=Path)
    args = ap.parse_args()
    sessions = []
    for f in args.folders:
        if (f / 'summary.csv').exists():   # a study folder: its sessions, found by name in the datasets folder
            with open(f / 'summary.csv', newline='') as fh:
                for r in csv.DictReader(fh):
                    name = Path(r.get('session') or '').name
                    for root in (f.parent.parent, f.parent):
                        if name and (root / name).is_dir():
                            sessions.append(root / name)
                            break
        elif (f / 'session_info.yaml').exists():
            sessions.append(f)
    if not sessions:
        sys.exit('no session found')
    rows = [r for s in sessions for r in analyse(s)]
    print(f"{'scenario':18} {'range':>6} {'y':>5} {'meas':>5} {'Hz':>5} {'bias cm':>8} {'noise cm':>9}")
    for r in rows:
        print(f"{r['scenario']:18} {r['range_true']:6.1f} {r['target_y']:5.1f} {r['measurements']:5d} {r['rate_hz']:5.1f} "
              f"{str(r['bias_cm']):>8} {str(r['noise_cm']):>9}")
    if args.csv:
        with open(args.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f'-> {args.csv}')


if __name__ == '__main__':
    main()
