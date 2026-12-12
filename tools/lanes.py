#!/usr/bin/env python3
"""Runs studies on N copies of the Gazebo simulation at the same time ("lanes"), to finish sooner.

    tools/lanes.py scenarios/studies/seno.yaml [b.yaml ...] --lanes 4 [--repetitions 1] [--tag gazebo]

Each lane is a container of the aero-pursuit image with everything inside it (Gazebo, PX4, the
XRCE agent, the pursuit nodes and run_study.py), the same code and install as the GCS container
(aero-gcs), but its own network and ROS domain, so the lanes never see each other (nor the GCS):
no topic, port or Gazebo partition is shared. Nothing in the nodes changes.

Lane K runs `run_study.py <studies> --shard K/N`: the combinations K, K+N, K+2N... of each study.
The sessions go to the same <repo>/datasets as always. At the end the lane folders of each study
(<study>_<tag>-laneK_<date>) are merged into one <study>_<tag>_<date>/summary.csv.

Progress: <repo>/datasets/study_progress.json (all lanes, read by `aero study status`), and per lane
study_progress_laneK.json; log of lane K: `docker logs -f aero-lane-K` or logs/lanes/K/.
Stop: Ctrl+C here, or `docker rm -f $(docker ps -q --filter name=aero-lane-)`.

How many lanes: each one is a full Gazebo with the depth camera plus a PX4; on this machine
(16 cores, 2 GPUs) 4 lanes keep the real-time factor at ~0.98 (README, "Simulações em paralelo").
"""
import argparse
import csv
import json
import shutil
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
IN_REPO = '/home/aero/aero_pursuit'           # the repository inside the containers
GCS = 'aero-gcs'
DOMAIN0 = 100                                  # ROS_DOMAIN_ID of lane 0 (the GCS uses 42)
# Mounts of the GCS container a lane does not need (the GCS's own state, Isaac, Tailscale, X11).
SKIP_MOUNTS = ('/home/aero/.config/aero_gcs', '/home/aero/.local/state/aero/isaac', '/var/run/tailscale',
               '/tmp/.X11-unix')
# Environment passed on from the GCS container (GPU driver selection).
KEEP_ENV = ('NVIDIA_DRIVER_CAPABILITIES', '__GLX_VENDOR_LIBRARY_NAME', '__EGL_VENDOR_LIBRARY_FILENAMES')


def gcs_config() -> dict:
    out = subprocess.run(['docker', 'inspect', GCS], capture_output=True, text=True)
    if out.returncode != 0:
        sys.exit(f'{GCS} not found: start the GCS first (aero gcs start); the lanes copy its setup.')
    return json.loads(out.stdout)[0]


def lane_command(cfg: dict, k: int, n: int, studies: list, args) -> list:
    """docker run for lane k: the GCS container's image, mounts, devices and GPU environment."""
    cmd = ['docker', 'run', '-d', '--name', f'aero-lane-{k}', '--init', '--ipc', 'private',
           '--network', 'bridge']
    for m in cfg['Mounts']:
        if m['Destination'] in SKIP_MOUNTS:
            continue
        src = m['Name'] if m['Type'] == 'volume' else m['Source']
        cmd += ['-v', f"{src}:{m['Destination']}{'' if m.get('RW', True) else ':ro'}"]
    for d in cfg['HostConfig'].get('Devices') or []:
        cmd += ['--device', f"{d['PathOnHost']}:{d['PathInContainer']}"]
    for g in cfg['HostConfig'].get('GroupAdd') or []:
        cmd += ['--group-add', g]
    env = dict(e.split('=', 1) for e in cfg['Config']['Env'])
    for key in KEEP_ENV:
        if key in env:
            cmd += ['-e', f'{key}={env[key]}']
    cmd += ['-e', f'ROS_DOMAIN_ID={DOMAIN0 + k}', '-e', 'GZ_HEADLESS=1',
            '-e', f'LOG_ROOT={IN_REPO}/logs/lanes/{k}',
            '-e', f'AERO_PROGRESS={IN_REPO}/datasets/study_progress_lane{k}.json',
            cfg['Config']['Image'], 'study',
            *[f'{IN_REPO}/{Path(s).resolve().relative_to(REPO)}' for s in studies],
            '--shard', f'{k}/{n}', '--tag', f'{args.tag}-lane{k}']
    if args.repetitions:
        cmd += ['--repetitions', str(args.repetitions)]
    return cmd


def progress_total(n: int, tag: str):
    """Sums the lanes' progress files into datasets/study_progress.json. Returns (done, states)."""
    lanes = []
    for k in range(n):
        try:
            lanes.append(json.loads((REPO / 'datasets' / f'study_progress_lane{k}.json').read_text()))
        except (OSError, ValueError):
            lanes.append({})
    done = sum(x.get('done', 0) for x in lanes)
    total = sum(x.get('total', 0) for x in lanes)
    eta = max((x.get('eta_s') or 0 for x in lanes), default=0)
    states = [x.get('state', 'starting') for x in lanes]
    doc = {'state': 'running' if 'running' in states or 'starting' in states else states[0],
           'tag': f'{tag} ({n} lanes)', 'done': done, 'total': total,
           'percent': round(100.0 * done / max(1, total), 1), 'eta_s': eta or None,
           'finish_estimate': datetime.fromtimestamp(time.time() + eta).isoformat(timespec='minutes') if eta else None,
           'updated': datetime.now().isoformat(timespec='seconds'),
           'lanes': [f"{x.get('done', 0)}/{x.get('total', '?')} {x.get('run_id', '')}" for x in lanes]}
    (REPO / 'datasets' / 'study_progress.json').write_text(json.dumps(doc, indent=1))
    return done, total, states


def merge(studies: list, n: int, tag: str, since: float):
    """One folder per study with the lanes' summary.csv together (and their combination files)."""
    for s in studies:
        name = (yaml.safe_load(Path(s).read_text()) or {}).get('name', Path(s).stem)
        parts = [d for k in range(n) for d in sorted((REPO / 'datasets' / 'studies').glob(f'{name}_{tag}-lane{k}_*'))
                 if d.stat().st_mtime >= since]
        if not parts:
            print(f'{name}: no lane folder found')
            continue
        out = REPO / 'datasets' / 'studies' / f"{name}_{tag}_{datetime.utcnow().strftime('%Y%m%d_%H%M%S')}"  # UTC, like the lanes' folders
        out.mkdir(parents=True)
        rows = []
        for d in parts:
            for f in d.glob('*.yaml'):
                shutil.copy2(f, out / f.name)
            if (d / 'summary.csv').exists():
                with open(d / 'summary.csv', newline='') as fh:
                    rows += [dict(r, simulator=tag, lane=d.name.split('-lane')[1].split('_')[0]) for r in csv.DictReader(fh)]
        if rows:
            keys = list(dict.fromkeys(k for r in rows for k in r))
            with open(out / 'summary.csv', 'w', newline='') as fh:
                w = csv.DictWriter(fh, fieldnames=keys)
                w.writeheader()
                w.writerows(rows)
        (out / 'lanes.txt').write_text('\n'.join(str(d) for d in parts) + '\n')
        print(f'{name}: {len(rows)} runs from {len(parts)} lanes -> {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('study', nargs='+')
    ap.add_argument('--lanes', type=int, default=3)
    ap.add_argument('--repetitions', type=int)
    ap.add_argument('--tag', default='gazebo')
    args = ap.parse_args()
    cfg = gcs_config()
    since = time.time()
    for k in range(args.lanes):
        subprocess.run(['docker', 'rm', '-f', f'aero-lane-{k}'], capture_output=True)
        (REPO / 'datasets' / f'study_progress_lane{k}.json').unlink(missing_ok=True)
        subprocess.run(lane_command(cfg, k, args.lanes, args.study, args), check=True, capture_output=True)
        print(f'lane {k}: started (docker logs -f aero-lane-{k})')
        time.sleep(20)   # staggered starts: PX4 builds its parameters and Gazebo loads the models
    try:
        while True:
            running = subprocess.run(['docker', 'ps', '-q', '--filter', 'name=aero-lane-'],
                                     capture_output=True, text=True).stdout.split()
            done, total, states = progress_total(args.lanes, args.tag)
            print(f'\r{done}/{total} runs, lanes: {" ".join(states)}   ', end='', flush=True)
            if not running:
                break
            time.sleep(30)
    except KeyboardInterrupt:
        print('\nstopping the lanes...')
        subprocess.run(['docker', 'stop', '-t', '30', *[f'aero-lane-{k}' for k in range(args.lanes)]],
                       capture_output=True)
    print()
    for k in range(args.lanes):
        code = subprocess.run(['docker', 'inspect', '-f', '{{.State.ExitCode}}', f'aero-lane-{k}'],
                              capture_output=True, text=True).stdout.strip()
        print(f'lane {k}: exit {code}')
    merge(args.study, args.lanes, args.tag, since)
    return 0


if __name__ == '__main__':
    sys.exit(main())
