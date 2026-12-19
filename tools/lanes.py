#!/usr/bin/env python3
"""Runs studies on N copies of the simulation at the same time ("lanes"), to finish sooner.

    tools/lanes.py scenarios/studies/seno.yaml [b.yaml ...] --lanes 4 [--repetitions 1] [--sim gazebo|isaac]
                   [--first-lane F] [--tag TAG]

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

Isaac (--sim isaac): only for studies without vision (virtual target: seno*, degraus*). Lane K is
an Isaac world on the host WITHOUT cameras and without target drones (isaac/run_world.sh --camera none,
PX4 instance K+1: MAVLink 4561+K, XRCE agent UDP 8889+K, ROS domain 100+K) plus a container of the
GCS image on the host network (shared memory with the world) with the ROS side of isaac_world.launch.xml
and `run_study.py --external-sim --shard K/N`. Without rendering a world runs up to RTF ~1.24 alone:
its limit is the physics/PX4 loop, so N worlds give ~N times the speed while the CPU lasts.

Native install (AERO_MODE=native in ~/.config/aero/aero.env; Gazebo only): lane K is a set of host
processes (sim_manager.sh + run_study.py) apart by environment instead of a container: ROS domain
100+K with localhost discovery, gz partition <host>-laneK, PX4 instance K+1 (rootfs/K+1, MAVLink ports
of that instance, MAV_SYS_ID 1), XRCE agent UDP 8900+K, logs in logs/lanes/K/, no GCS video streamers.
The GCS's own simulation (instance 0, port 8888, domain of the GCS) can keep running beside them.

Two batches at once (say Gazebo and Isaac on one high-end machine, or two Gazebo batches): give
the second one --first-lane past the first one's lanes and its own --tag. A batch of N lanes from F
holds the host lanes F..F+N-1 (ROS domain, PX4 instance, ports, gz partition, container name, logs,
progress file are all of the host lane) and splits its studies in N shards as always:

    tools/lanes.py seno.yaml --sim gazebo --lanes 4                  # host lanes 0-3, tag gazebo
    tools/lanes.py seno.yaml --sim isaac --lanes 2 --first-lane 4    # host lanes 4-5, tag isaac

A batch refuses to start on a host lane that is in use, or with the tag of a running batch. Its own
progress is datasets/study_progress_<tag>.json; datasets/study_progress.json sums the running batches.

How many lanes: each one is a full Gazebo with the depth camera plus a PX4; on Bismarck
(16 cores, 2 GPUs) 4 lanes keep the real-time factor at ~0.98 (README, "Simulações em paralelo").
"""
import argparse
import csv
import json
import os
import shutil
import signal
import socket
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


NATIVE_XRCE0 = 8900   # XRCE agent of native lane K: UDP 8900+K (the GCS's simulation uses 8888)


def native_install() -> bool:
    """True on a native install (aero install without --docker): the lanes are host processes."""
    conf = Path.home() / '.config' / 'aero' / 'aero.env'
    mode = ''
    if conf.is_file():
        for line in conf.read_text().splitlines():
            if line.startswith('AERO_MODE='):
                mode = line.split('=', 1)[1].strip().strip('"\'')
    if mode:
        return mode == 'native'
    return shutil.which('docker') is None or subprocess.run(
        ['docker', 'inspect', GCS], capture_output=True).returncode != 0


def native_env(k: int) -> dict:
    """Environment of native lane k: everything a second simulation on this host must not share."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN0 + k), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               LOG_ROOT=str(REPO / 'logs' / 'lanes' / str(k)),
               AERO_GZ_PARTITION=f'{socket.gethostname()}-lane{k}',
               AERO_XRCE_PORT=str(NATIVE_XRCE0 + k), AERO_PX4_INSTANCE=str(k + 1),
               AERO_LAUNCH_ARGS='gcs_stream:=false spectator:=false', GZ_HEADLESS='1',
               AERO_PROGRESS=str(REPO / 'datasets' / f'study_progress_lane{k}.json'))
    for key in ('ROS_LOCALHOST_ONLY', 'SCENARIO', 'AERO_GZ_TAILSCALE'):
        env.pop(key, None)
    return env


def study_args(k: int, n: int, studies: list, args, root: str) -> list:
    """run_study.py arguments of shard k of the batch, with the study paths under `root` (the repo
    where it runs). The folder suffix -laneK is the shard, whatever host lane runs it."""
    study = [*[f'{root}/{Path(s).resolve().relative_to(REPO)}' for s in studies],
             '--shard', f'{k}/{n}', '--tag', f'{args.tag}-lane{k}']
    if args.repetitions:
        study += ['--repetitions', str(args.repetitions)]
    return study


def native_lane(k: int, g: int, n: int, studies: list, args) -> subprocess.Popen:
    """Shard k on host lane g: run_study.py in its own process group, starting its own simulation."""
    log = REPO / 'logs' / 'lanes' / str(g)
    log.mkdir(parents=True, exist_ok=True)
    distro = os.environ.get('ROS_DISTRO', 'jazzy')
    script = (f'source /opt/ros/{distro}/setup.bash && source {REPO}/ros2_ws/install/setup.bash && '
              f'exec python3 {REPO}/ros2_ws/run_study.py "$@"')
    return subprocess.Popen(['bash', '-c', script, 'lane', *study_args(k, n, studies, args, str(REPO))],
                            env=native_env(g), stdout=open(log / 'study.log', 'w'), stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, start_new_session=True)


def stop_native(lanes: list, ids: list, timeout: float = 90.0):
    """SIGINT to each lane (run_study stops its simulation), SIGKILL after `timeout`; then
    sim_manager.sh stop with the lane's environment, for a simulation left behind."""
    for p in lanes:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    end = time.time() + timeout
    for p in lanes:
        try:
            p.wait(timeout=max(1.0, end - time.time()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    stop_native_sims(ids)


def stop_native_sims(ids: list):
    for g in ids:
        subprocess.run([str(REPO / 'ros2_ws' / 'sim_manager.sh'), 'stop'], env=native_env(g),
                       capture_output=True)


def alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
        return int(pid) > 0
    except (OSError, ValueError, TypeError):
        return False


def read_json(path: Path) -> dict:
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def native_busy(ids: list) -> list:
    """Host lanes of `ids` in use: a live run_study.py wrote its progress file, or PX4 instance g+1
    (whatever started it) is running."""
    busy = []
    for g in ids:
        doc = read_json(REPO / 'datasets' / f'study_progress_lane{g}.json')
        px4 = subprocess.run(['pgrep', '-f', f'bin/[p]x4 .*-i {g + 1}( |$)'], capture_output=True).returncode == 0
        if (doc.get('state') in ('running', 'starting') and alive(doc.get('pid'))) or px4:
            busy.append(f'lane {g}' + (f" (run_study pid {doc.get('pid')})" if alive(doc.get('pid')) else ' (PX4 instance %d)' % (g + 1)))
    return busy


def batch_file(tag: str) -> Path:
    return REPO / 'datasets' / f'study_progress_{tag}.json'


def tag_busy(tag: str) -> bool:
    doc = read_json(batch_file(tag))
    return doc.get('state') == 'running' and alive(doc.get('pid')) and doc.get('pid') != os.getpid()


def gcs_config() -> dict:
    out = subprocess.run(['docker', 'inspect', GCS], capture_output=True, text=True)
    if out.returncode != 0:
        sys.exit(f'{GCS} not found: start the GCS first (aero gcs start); the lanes copy its setup.')
    return json.loads(out.stdout)[0]


ISAAC_RUN = 'isaac/run_world.sh'
ISAAC_WORLD_ARGS = ['--camera', 'none', '--depth', 'none', '--render-every', '1000000',
                    '--base-drones', '--spare-targets', 'x4', '--single-gpu']
# Lane K in the container (Isaac): ROS side of the world, wait for the PX4 topics, then the study.
ISAAC_LANE = r"""
export FASTRTPS_DEFAULT_PROFILES_FILE=$AERO_REPO/isaac/fastdds_shm.xml
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
mkdir -p "$LOG_ROOT"
ros2 launch $AERO_REPO/ros2_ws/src/aero_pursuit/launch/isaac_world.launch.xml xrce_port:=$XRCE_PORT \
    spectator:=false gcs_stream:=false > "$LOG_ROOT/ros.log" 2>&1 &
L=$!
for i in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -q /fmu/out/vehicle_status && break; sleep 2
done
python3 $AERO_REPO/ros2_ws/run_study.py "$@"; code=$?
kill -INT $L; sleep 5      # the launch does not always exit on SIGINT: the container's end stops the rest
exit $code
"""


def isaac_world(k: int) -> subprocess.Popen:
    """Isaac world of host lane k (own process group, stopped by stop_isaac)."""
    log = REPO / 'logs' / 'lanes' / f'isaac{k}'
    log.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, AERO_ISAAC_LANE=str(k), ROS_DOMAIN_ID=str(DOMAIN0 + k), AERO_ISAAC_MEM_MAX='16G')
    return subprocess.Popen(['bash', str(REPO / ISAAC_RUN), *ISAAC_WORLD_ARGS, '--vehicle-id', str(k + 1)],
                            env=env, stdout=open(log / 'world.log', 'w'), stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, start_new_session=True)


def wait_world(k: int, world: subprocess.Popen, timeout: float = 300.0) -> bool:
    """True once lane k's world simulates (its first real-time-factor report); False if it
    exits or takes longer than `timeout`."""
    log = REPO / 'logs' / 'lanes' / f'isaac{k}' / 'world.log'
    end = time.time() + timeout
    while time.time() < end and world.poll() is None:
        if 'RTF=' in log.read_text(errors='replace'):
            return True
        time.sleep(3)
    return False


def stop_isaac(worlds: list, ids: list):
    for w in worlds:
        try:
            os.killpg(w.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    time.sleep(10)
    for k, w in zip(ids, worlds):
        try:
            os.killpg(w.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        # Pegasus leaves its PX4 running when Isaac dies: the host's instance k+1 only.
        subprocess.run(['pkill', '-f', f'PX4-Autopilot/build/px4_sitl_default/bin/[p]x4 .* -i {k + 1} '])


def lane_command(cfg: dict, k: int, g: int, n: int, studies: list, args) -> list:
    """docker run for shard k on host lane g: the GCS container's image, mounts, devices and GPU
    environment."""
    isaac = args.sim == 'isaac'
    cmd = ['docker', 'run', '-d', '--name', f'aero-lane-{g}', '--init',
           '--ipc', 'host' if isaac else 'private', '--network', 'host' if isaac else 'bridge']
    for m in cfg['Mounts']:
        if m['Destination'] in SKIP_MOUNTS:
            continue
        src = m['Name'] if m['Type'] == 'volume' else m['Source']
        cmd += ['-v', f"{src}:{m['Destination']}{'' if m.get('RW', True) else ':ro'}"]
    for d in cfg['HostConfig'].get('Devices') or []:
        cmd += ['--device', f"{d['PathOnHost']}:{d['PathInContainer']}"]
    for grp in cfg['HostConfig'].get('GroupAdd') or []:
        cmd += ['--group-add', grp]
    env = dict(e.split('=', 1) for e in cfg['Config']['Env'])
    for key in KEEP_ENV:
        if key in env:
            cmd += ['-e', f'{key}={env[key]}']
    cmd += ['-e', f'ROS_DOMAIN_ID={DOMAIN0 + g}', '-e', 'GZ_HEADLESS=1',
            '-e', f'LOG_ROOT={IN_REPO}/logs/lanes/{g}',
            '-e', f'AERO_PROGRESS={IN_REPO}/datasets/study_progress_lane{g}.json',
            '-e', f'AERO_REPO={IN_REPO}', '-e', f'XRCE_PORT={8889 + g}', cfg['Config']['Image']]
    study = study_args(k, n, studies, args, IN_REPO)
    if isaac:
        return cmd + ['bash', '-c', ISAAC_LANE, 'lane', *study, '--external-sim']
    return cmd + ['study', *study]


def progress_total(ids: list, tag: str, final: bool = False):
    """Sums the batch's lane progress files into datasets/study_progress_<tag>.json, and the running
    batches' files into datasets/study_progress.json. Returns (done, total, states)."""
    lanes = [read_json(REPO / 'datasets' / f'study_progress_lane{g}.json') for g in ids]
    n = len(ids)
    done = sum(x.get('done', 0) for x in lanes)
    total = sum(x.get('total', 0) for x in lanes)
    eta = max((x.get('eta_s') or 0 for x in lanes), default=0)
    states = [x.get('state', 'starting') for x in lanes]
    if not final and ('running' in states or 'starting' in states):
        state = 'running'
    else:
        state = 'finished' if all(s == 'finished' for s in states) else 'stopped'
    doc = {'state': state, 'pid': os.getpid(), 'host_lanes': [ids[0], ids[-1]],
           'tag': f'{tag} ({n} lanes)', 'done': done, 'total': total,
           'percent': round(100.0 * done / max(1, total), 1), 'eta_s': eta or None,
           'finish_estimate': datetime.fromtimestamp(time.time() + eta).isoformat(timespec='minutes') if eta else None,
           'updated': datetime.now().isoformat(timespec='seconds'),
           'lanes': [f"{x.get('done', 0)}/{x.get('total', '?')} {x.get('run_id', '')}" for x in lanes]}
    batch_file(tag).write_text(json.dumps(doc, indent=1))
    # All batches of this host that are still running, this one included (also when it just ended).
    docs = [doc] + [d for f in sorted((REPO / 'datasets').glob('study_progress_*.json'))
                    if not f.name.startswith('study_progress_lane') and f != batch_file(tag)
                    for d in [read_json(f)] if d.get('state') == 'running' and alive(d.get('pid'))]
    if len(docs) == 1:
        total_doc = {k: v for k, v in doc.items() if k != 'pid'}   # no pid: no run_study of the GCS's own sim
    else:
        d_all, t_all = sum(d.get('done', 0) for d in docs), sum(d.get('total', 0) for d in docs)
        etas = [d.get('eta_s') or 0 for d in docs]
        total_doc = {'state': 'running' if any(d.get('state') == 'running' for d in docs) else doc['state'],
                     'tag': ' + '.join(d.get('tag', '?') for d in docs), 'done': d_all, 'total': t_all,
                     'percent': round(100.0 * d_all / max(1, t_all), 1), 'eta_s': max(etas) or None,
                     'finish_estimate': datetime.fromtimestamp(time.time() + max(etas)).isoformat(timespec='minutes') if max(etas) else None,
                     'updated': doc['updated'], 'lanes': [x for d in docs for x in d.get('lanes', [])]}
    (REPO / 'datasets' / 'study_progress.json').write_text(json.dumps(total_doc, indent=1))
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
        # Same clock as the lanes' folders (run_study.py: local time of where it ran; UTC in a container).
        stamp = (datetime.now() if native_install() else datetime.utcnow()).strftime('%Y%m%d_%H%M%S')
        out = REPO / 'datasets' / 'studies' / f"{name}_{tag}_{stamp}"
        out.mkdir(parents=True)
        rows = []
        for d in parts:
            for f in d.glob('*.yaml'):
                shutil.copy2(f, out / f.name)
            for f in (d / 'virtual').glob('*.csv'):   # virtual_target.py CSVs of the lane's runs
                (out / 'virtual').mkdir(exist_ok=True)
                shutil.copy2(f, out / 'virtual' / f.name)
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
    ap.add_argument('--sim', choices=['gazebo', 'isaac'], default='gazebo')
    ap.add_argument('--tag', help='label of the batch (default: the simulator)')
    ap.add_argument('--first-lane', type=int, default=0,
                    help='first host lane of this batch (another batch running on lanes 0..F-1)')
    args = ap.parse_args()
    args.tag = args.tag or args.sim
    if args.lanes < 1 or args.first_lane < 0:
        sys.exit('--lanes >= 1 and --first-lane >= 0')
    if not all(c.isalnum() or c in '-_' for c in args.tag) or args.tag.startswith('lane'):
        sys.exit(f'--tag {args.tag!r}: letters, digits, - and _ only, not starting with "lane"')
    if tag_busy(args.tag):
        sys.exit(f'a batch with tag {args.tag!r} is running ({batch_file(args.tag).name}): give this one another --tag')
    ids = list(range(args.first_lane, args.first_lane + args.lanes))
    if native_install():
        if args.sim == 'isaac':
            sys.exit('Isaac lanes need the GCS in Docker (aero install --docker)')
        return main_native(args, ids)
    names = [f'aero-lane-{g}' for g in ids]
    busy = [x for x in subprocess.run(['docker', 'ps', '--format', '{{.Names}}', '--filter', 'name=aero-lane-'],
                                      capture_output=True, text=True).stdout.split() if x in names]
    if args.sim == 'isaac':
        busy += native_busy(ids)   # an Isaac world's PX4 runs on the host
    if busy:
        sys.exit(f'host lanes in use: {" ".join(busy)} (give this batch --first-lane past them)')
    cfg = gcs_config()
    since = time.time()
    worlds = []
    try:
        if args.sim == 'isaac':
            # All the worlds first, one at a time: Kit's start takes ~30 s alone and minutes when
            # several start together, and a world that starts slows the running ones.
            for g in ids:
                worlds.append(isaac_world(g))
                if not wait_world(g, worlds[-1]):
                    sys.exit(f'lane {g}: the Isaac world did not start (logs/lanes/isaac{g}/world.log)')
                print(f'lane {g}: Isaac world simulating (logs/lanes/isaac{g}/world.log)', flush=True)
        for k, g in enumerate(ids):
            subprocess.run(['docker', 'rm', '-f', f'aero-lane-{g}'], capture_output=True)
            (REPO / 'datasets' / f'study_progress_lane{g}.json').unlink(missing_ok=True)
            subprocess.run(lane_command(cfg, k, g, args.lanes, args.study, args), check=True, capture_output=True)
            print(f'lane {g}: started (docker logs -f aero-lane-{g})', flush=True)
            if args.sim == 'gazebo':
                time.sleep(20)   # staggered starts: PX4 builds its parameters and Gazebo loads the models
        while True:
            running = [x for x in subprocess.run(['docker', 'ps', '--format', '{{.Names}}', '--filter', 'name=aero-lane-'],
                                                 capture_output=True, text=True).stdout.split() if x in names]
            done, total, states = progress_total(ids, args.tag)
            print(f'\r{done}/{total} runs, lanes: {" ".join(states)}   ', end='', flush=True)
            if not running:
                break
            time.sleep(30)
    except KeyboardInterrupt:
        print('\nstopping the lanes...')
        subprocess.run(['docker', 'stop', '-t', '30', *names], capture_output=True)
    finally:
        if worlds:
            stop_isaac(worlds, ids)   # also when a world or a container failed to start
        progress_total(ids, args.tag, final=True)
    print()
    for g in ids:
        code = subprocess.run(['docker', 'inspect', '-f', '{{.State.ExitCode}}', f'aero-lane-{g}'],
                              capture_output=True, text=True).stdout.strip()
        print(f'lane {g}: exit {code}')
    merge(args.study, args.lanes, args.tag, since)
    return 0


def main_native(args, ids: list) -> int:
    busy = native_busy(ids)
    if busy:
        sys.exit(f'host lanes in use: {", ".join(busy)} (give this batch --first-lane past them)')
    since = time.time()
    lanes = []
    try:
        for k, g in enumerate(ids):
            (REPO / 'datasets' / f'study_progress_lane{g}.json').unlink(missing_ok=True)
            lanes.append(native_lane(k, g, args.lanes, args.study, args))
            print(f'lane {g}: started (logs/lanes/{g}/study.log)', flush=True)
            time.sleep(20)   # staggered starts: PX4 builds its parameters and Gazebo loads the models
        while True:
            done, total, states = progress_total(ids, args.tag)
            print(f'\r{done}/{total} runs, lanes: {" ".join(states)}   ', end='', flush=True)
            if all(p.poll() is not None for p in lanes):
                break
            time.sleep(30)
    except KeyboardInterrupt:
        print('\nstopping the lanes...')
        stop_native(lanes, ids)
    finally:
        stop_native_sims(ids)   # a lane that died without stopping its simulation
        progress_total(ids, args.tag, final=True)
    print()
    for g, p in zip(ids, lanes):
        print(f'lane {g}: exit {p.poll()}')
    merge(args.study, args.lanes, args.tag, since)
    return 0 if all(p.poll() == 0 for p in lanes) else 1


if __name__ == '__main__':
    sys.exit(main())
