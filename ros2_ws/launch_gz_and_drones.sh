#!/bin/bash
# Gazebo + PX4 SITL (pursuer x500_gimbal_depth: camera on a pitch gimbal) + target drones (default: X4).
# Usage: ./launch_gz_and_drones.sh [world]   (default: lawn)
#   SKIP_PX4_BUILD=1  skips `make px4_sitl`
#   PX4_DIR=...       path of PX4-Autopilot (default: ~/PX4-Autopilot)
#   GZ_RENDER_API=opengl|vulkan   OGRE2 backend (default: opengl)
#   GZ_HEADLESS=1     server without GUI, sensors rendered on the GPU through EGL
#                     (automatic in SSH sessions)
#   GZ_DRI_PRIME=1    hybrid laptops: forces the dedicated GPU (Mesa)
#   GZ_SIM_VERBOSE=0..4   Gazebo verbosity (default: 1 = errors only; GZ_VERBOSE is accepted
#                     for compatibility, but is NOT passed on: see below)
#   GZ_TRANSPORT_VERBOSE=1   turns on gz-transport's debug mode (discovery, very verbose)
#   PX4_QUIET=1       silences the PX4 console (log in $LOG_DIR/px4.log)
#   KILL_STALE=0     does not kill px4/gz sim from previous runs (default: kills the ones of this
#                     simulation: same gz partition, or a px4 holding this PX4 instance)
#   AERO_PX4_INSTANCE=K  PX4 instance (default 0). K > 0 for several simulations on one host:
#                     own MAVLink ports and rootfs/K, MAV_SYS_ID kept at 1, /fmu/... topics
#   AERO_CAMERAS=0   pursuer without camera sensors (virtual-target studies: same dynamics, far
#                     less CPU; run_study.py sets it when every study has virtual_target: true)
#   GZ_STOP_TIMEOUT=s wait for the graceful shutdown before SIGKILL (default: 5)
#   AERO_BASE_DRONES="X4:x4:5:-2:1 ..."  target drones of the base world (default: only the X4).
#   AERO_SCENERY=none|forest_edge    scenery (config/scenery/<name>.json; also in Isaac Sim).
#   AERO_REPLAY=1    world without gravity for the session replay (GCS: recorded poses teleported).
#
# Output: the full Gazebo and spawn log goes to $LOG_DIR/gazebo.log; the terminal
# shows only Gazebo's error lines and the PX4 console.
#
# ros_gz_bridge and the camera TFs are started by aero_pursuit_sim.launch.xml.
# The model TFs come from the PosePublisher attached by gz_pose_tf.sh (default) or from the
# gazebo_tf_bridge node (tf_source:=node); the model names below must match
# config/gz_bridge_<world>_tf.yaml and `gazebo_tf_bridge.models`.

WORLD_NAME=${1:-"lawn"}
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORLD_SDF="$PX4_DIR/Tools/simulation/gz/worlds/$WORLD_NAME.sdf"
GZ_STOP_TIMEOUT=${GZ_STOP_TIMEOUT:-5}

if [ ! -f "$WORLD_SDF" ]; then
  echo "World not found: $WORLD_SDF" >&2
  exit 1
fi
# Session replay (GCS, world_replay node): the models are teleported to their recorded poses every
# frame, and Gazebo keeps a body's velocity across a teleport, so gravity would accelerate them
# between frames. The replay world has no gravity (nothing else moves them: PX4 is off).
if [ "${AERO_REPLAY:-}" = "1" ]; then
  replay_sdf="${XDG_RUNTIME_DIR:-/tmp}/aero_${WORLD_NAME}_replay.sdf"
  sed 's|<gravity>[^<]*</gravity>|<gravity>0 0 0</gravity>|' "$WORLD_SDF" > "$replay_sdf" && WORLD_SDF="$replay_sdf"
  # Propellers: world_replay commands a hover speed to the x500 motors (PX4 is off) so they spin as
  # in the live run; this x500 copy, found first on the resource path, has no thrust or torque.
  replay_models="${XDG_RUNTIME_DIR:-/tmp}/aero_replay_models"
  rm -rf "$replay_models" && mkdir -p "$replay_models" && cp -r "$PX4_DIR/Tools/simulation/gz/models/x500" "$replay_models/" &&
    sed -i -E 's#<(motorConstant|momentConstant|rotorDragCoefficient|rollingMomentCoefficient)>[^<]*<#<\1>0<#' \
      "$replay_models/x500/model.sdf" &&
    export GZ_SIM_RESOURCE_PATH="$replay_models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
fi
# Scenery (trees around the flight area, config/scenery/<name>.json, the same in Isaac Sim): a
# copy of the world with the models included; the world keeps its name.
if [ -n "${AERO_SCENERY:-}" ] && [ "$AERO_SCENERY" != "none" ]; then
  scenery_file="$WS_DIR/src/aero_pursuit/config/scenery/$AERO_SCENERY.json"
  scenery_sdf="${XDG_RUNTIME_DIR:-/tmp}/aero_${WORLD_NAME}_${AERO_SCENERY}.sdf"
  if [ -f "$scenery_file" ] && python3 "$WS_DIR/tools/scenery_world.py" "$WORLD_SDF" "$scenery_file" "$scenery_sdf"; then
    WORLD_SDF="$scenery_sdf"
  else
    echo "Warning: scenery '$AERO_SCENERY' unavailable ($scenery_file); world without it." >&2
  fi
fi
if [ ! -f "$WS_DIR/src/aero_pursuit/config/gz_bridge_$WORLD_NAME.yaml" ]; then
  echo "Warning: no config/gz_bridge_$WORLD_NAME.yaml in aero_pursuit (the bridge will not start)." >&2
fi

# --- Shutdown -------------------------------------------------------------------
# Lists all descendants of <pid> (gz sim and its forks, PX4, gz_pose_tf.sh and its
# subshells, `gz service`...), except the subshell that runs the query itself.
descendants() {
  ps -e -o pid= -o ppid= | awk -v root="$1" -v self="$BASHPID" '
    { parent[$1] = $2 }
    END {
      for (p in parent) {
        if (p == self) continue
        q = parent[p]
        while (q > 1) {
          if (q == self) break
          if (q == root) { print p; break }
          q = parent[q]
        }
      }
    }'
}

alive() {  # alive <pid...>: prints those that still exist
  local p
  for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done
}

# SIGTERM -> wait GZ_STOP_TIMEOUT -> SIGKILL. The Gazebo server can hang in its
# own shutdown (SIGTERM/SIGINT stay blocked in the main thread and the
# process never exits), so the SIGKILL is mandatory and cannot be interrupted.
terminate() {  # terminate <pid...>
  [ $# -eq 0 ] && return 0
  kill -TERM "$@" 2>/dev/null
  local left=("$@") _
  for _ in $(seq 1 $((GZ_STOP_TIMEOUT * 4))); do
    mapfile -t left < <(alive "${left[@]}")
    [ ${#left[@]} -eq 0 ] && return 0
    sleep 0.25
  done
  echo "Forcing the shutdown (SIGKILL): ${left[*]}" >&2
  kill -KILL "${left[@]}" 2>/dev/null
}

cleanup() {
  # Repeated Ctrl+C, SIGTERM or closing tmux (SIGHUP) during cleanup must not
  # abort it: that is what left gz sim orphaned.
  trap '' INT TERM HUP
  trap - EXIT
  echo "Stopping Gazebo/PX4..." >&2
  local px4_pids=() pids p
  # PX4 first, with SIGINT (clean shutdown of the modules and the log).
  for p in $(descendants $$); do
    [ "$(cat "/proc/$p/comm" 2>/dev/null)" = px4 ] && px4_pids+=("$p")
  done
  if [ ${#px4_pids[@]} -gt 0 ]; then
    kill -INT "${px4_pids[@]}" 2>/dev/null
    for _ in $(seq 1 8); do
      [ -z "$(alive "${px4_pids[@]}")" ] && break
      sleep 0.25
    done
  fi
  mapfile -t pids < <(descendants $$)
  terminate "${pids[@]}"
  # Grandchildren that had already been reparented along the way.
  mapfile -t pids < <(descendants $$)
  [ ${#pids[@]} -gt 0 ] && kill -KILL "${pids[@]}" 2>/dev/null
  wait 2>/dev/null
  echo "Encerrado." >&2
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

# Leftovers of a previous run (e.g. terminal closed with SIGKILL) break the new one:
# PX4 connects to the first world it finds on gz-transport and refuses to start if another
# instance holds the lock. Kill them before starting, but only those of this simulation: other
# simulations of the host (lanes, the GCS's) have their own partition and PX4 instance.
PX4_INSTANCE=${AERO_PX4_INSTANCE:-0}
SELF_PARTITION="${AERO_GZ_PARTITION:-$(hostname)}"
same_sim() {  # same_sim <pid>
  tr '\0' '\n' < "/proc/$1/environ" 2>/dev/null | grep -qx "GZ_PARTITION=$SELF_PARTITION" && return 0
  [ "$(cat "/proc/$1/comm" 2>/dev/null)" = px4 ] || return 1
  local inst
  inst=$(tr '\0' ' ' < "/proc/$1/cmdline" 2>/dev/null | grep -oP '(?<= -i )\d+' || true)
  [ "${inst:-0}" = "$PX4_INSTANCE" ]
}
STALE=()
if [ "${KILL_STALE:-1}" = "1" ]; then
  for p in $({ pgrep -x px4; pgrep -f '^(ruby[^ ]* [^ ]*/)?gz sim'; } | sort -u); do
    same_sim "$p" && STALE+=("$p")
  done
fi
if [ ${#STALE[@]} -gt 0 ]; then
  echo "Warning: stopping processes of a previous simulation:" >&2
  ps -o pid=,etime=,cmd= -p "$(IFS=,; echo "${STALE[*]}")" | cut -c1-120 >&2
  terminate "${STALE[@]}"
fi

cd "$PX4_DIR" || exit 1
if [ -z "$SKIP_PX4_BUILD" ]; then
  make px4_sitl || exit 1
fi

# PX4's Gazebo plugins and resources
source "$PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$PX4_DIR/Tools/simulation/gz/models

# gz-transport on the loopback: Gazebo and the PX4 gz_bridge run on this computer. With GZ_IP on
# the Tailscale address (tailscale0 carries no multicast), the topic discovery sometimes missed a
# sensor: the PX4 started without the magnetometer, barometer or GPS ("Found 0 compass",
# "barometer 0 missing"), never got a position and never took off. AERO_GZ_TAILSCALE=1 brings the
# Tailscale address back (e.g. for a remote Gazebo GUI), with that risk.
# Each computer has its own gz-transport partition (default: its hostname): two GCSs on the same
# network would otherwise mix their worlds (same world and model names: the PX4 received the IMU of
# both and never flew).
export GZ_IP=127.0.0.1
if [ "${AERO_GZ_TAILSCALE:-0}" = "1" ] && command -v tailscale &> /dev/null \
  && TS_IP=$(tailscale ip -4 2>/dev/null) && [ -n "$TS_IP" ]; then
  export GZ_IP=$TS_IP
fi
export GZ_PARTITION="${AERO_GZ_PARTITION:-$(hostname)}"

# --- Verbosity ------------------------------------------------------------------
# The GZ_VERBOSE=1 environment variable is NOT Gazebo's verbosity: gz-transport
# reads it and enters debug mode, printing every topic and service advertisement/connection
# ("Advertise options", "Process UUID", "Connection callback"...) in ALL
# gz processes (gz sim, gz service, PX4's gz_bridge). It was the source of the flood.
GZ_SIM_VERBOSE=${GZ_SIM_VERBOSE:-${GZ_VERBOSE:-1}}
unset GZ_VERBOSE
if [ "${GZ_TRANSPORT_VERBOSE:-0}" = "1" ]; then
  export GZ_VERBOSE=1
fi

# --- GPU rendering --------------------------------------------------------------
# The sensors (RGB and depth cameras) are rendered by the Sensors system
# with OGRE2 (PX4's server.config). OGRE2 uses the GPU as long as the OpenGL /
# Vulkan driver is a hardware one; with llvmpipe (software) everything runs on the CPU.
GZ_RENDER_API=${GZ_RENDER_API:-opengl}
LOG_DIR=${LOG_DIR:-$(dirname "$WS_DIR")/logs/latest}
mkdir -p "$LOG_DIR"
GZ_LOG="$LOG_DIR/gazebo.log"
: > "$GZ_LOG"
if [ -n "$GZ_DRI_PRIME" ]; then
  export DRI_PRIME=1
fi
if [ -n "$LIBGL_ALWAYS_SOFTWARE" ] && [ "$LIBGL_ALWAYS_SOFTWARE" != "0" ]; then
  echo "Warning: LIBGL_ALWAYS_SOFTWARE=$LIBGL_ALWAYS_SOFTWARE forces CPU rendering." >&2
fi
if command -v glxinfo &> /dev/null && [ -n "$DISPLAY" ]; then
  RENDERER=$(glxinfo -B 2>/dev/null | grep -m1 "OpenGL renderer" | cut -d: -f2-)
  echo "OpenGL renderer:${RENDERER:- desconhecido}"
  if echo "$RENDERER" | grep -qi "llvmpipe\|softpipe\|software"; then
    echo "Warning: software renderer; the cameras will render on the CPU." >&2
  fi
fi
# gz_ogre_next_vendor's RenderSystem_Vulkan (Jazzy) may ship with unresolved glslang
# symbols; in that case Gazebo aborts, so it falls back to OpenGL.
if [ "$GZ_RENDER_API" = "vulkan" ]; then
  VK_PLUGIN=$(find /opt/ros/*/opt/gz_ogre_next_vendor /usr/lib -name "RenderSystem_Vulkan.so*" 2>/dev/null | head -n1)
  if [ -z "$VK_PLUGIN" ] || ldd -r "$VK_PLUGIN" 2>&1 | grep -q "undefined symbol"; then
    echo "Warning: OGRE2 Vulkan backend unavailable/broken ($VK_PLUGIN); using OpenGL." >&2
    GZ_RENDER_API=opengl
  fi
fi
GZ_ARGS=(-r -v "$GZ_SIM_VERBOSE" --render-engine ogre2)
if [ "$GZ_RENDER_API" = "vulkan" ]; then
  GZ_ARGS+=(--render-engine-api-backend vulkan)
fi

# Full log in $GZ_LOG; in the terminal, only errors (without the color codes) and failures.
show_errors() {
  tee -a "$GZ_LOG" | sed -u 's/\x1b\[[0-9;]*m//g' | \
    grep --line-buffered -E '\[Err\]|\[Error\]|Error |[Ee]rror:|Segmentation|Aborted|terminate called' | \
    sed -u 's/^/[gazebo] /' >&2
}

if [ -n "$SSH_CLIENT" ] || [ -n "$GZ_HEADLESS" ] || { [ -z "$DISPLAY" ] && [ -z "$WAYLAND_DISPLAY" ]; }; then
  echo "Gazebo headless (server + EGL rendering on the GPU, API: $GZ_RENDER_API), log: $GZ_LOG"
  gz sim -s --headless-rendering "${GZ_ARGS[@]}" "$WORLD_SDF" > >(show_errors) 2>&1 &
else
  echo "Gazebo (OGRE2, API: $GZ_RENDER_API), log: $GZ_LOG"
  gz sim "${GZ_ARGS[@]}" "$WORLD_SDF" > >(show_errors) 2>&1 &
fi
GZ_PID=$!

# Waits for the entity creation service before inserting the models.
ready=
for _ in $(seq 1 120); do
  if ! kill -0 "$GZ_PID" 2>/dev/null; then
    echo "Error: Gazebo exited during start-up (see $GZ_LOG)." >&2
    exit 1
  fi
  gz service -l 2>/dev/null | grep -q "^/world/$WORLD_NAME/create$" && { ready=1; break; }
  sleep 0.5
done
if [ -z "$ready" ]; then
  echo "Error: /world/$WORLD_NAME/create did not appear in 60 s (see $GZ_LOG)." >&2
  exit 1
fi

MODELS_DIR="$WS_DIR/src/aero_pursuit/gz_models"
# AERO_CAMERAS=0: copy of a target drone model without its camera sensors (the X4 of Fuel has a
# 1280x960 front camera rendered at 20 Hz), Fuel includes resolved from the local cache. Prints the
# path of the copy, or the original if anything is missing.
nocam_model() {  # nocam_model <model folder>
  local src="$MODELS_DIR/$1/model.sdf" dst="$LOG_DIR/models/$1"
  mkdir -p "$dst"
  python3 - "$src" "$dst" <<'PYEOF' 2>>"$GZ_LOG" || echo "$src"
import os, re, sys
from pathlib import Path
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
CAM = re.compile(r'<sensor\b[^>]*type=["\'](camera|depth_camera|rgbd_camera|depth)["\'].*?</sensor>', re.S)
cache = Path(os.environ.get('GZ_FUEL_CACHE_PATH', Path.home() / '.gz' / 'fuel'))
def fuel(m):
    url = m.group(1)
    host, rest = url.split('://', 1)[1].split('/', 1)
    owner, _, name = rest.split('/', 1)[1].split('/', 2) if rest.startswith('1.0/') else rest.split('/', 2)
    d = cache / host.lower() / owner.lower() / 'models' / name.lower()
    versions = sorted((v for v in d.iterdir() if v.name.isdigit()), key=lambda v: int(v.name))
    sdf = versions[-1] / 'model.sdf'
    out = dst / f'fuel_{len(list(dst.glob("fuel_*.sdf")))}.sdf'
    out.write_text(CAM.sub('', sdf.read_text()))
    return f'<uri>file://{out}</uri>'
text = re.sub(r'<uri>(https://fuel[^<]+)</uri>', fuel, src.read_text())
(dst / 'model.sdf').write_text(CAM.sub('', text))
print(dst / 'model.sdf')
PYEOF
}

spawn() {  # spawn <model folder> <name> <x> <y> <z>
  local sdf="$MODELS_DIR/$1/model.sdf"
  [ "${AERO_CAMERAS:-1}" = "0" ] && sdf=$(nocam_model "$1")
  if gz service -s "/world/$WORLD_NAME/create" \
      --reqtype gz.msgs.EntityFactory \
      --reptype gz.msgs.Boolean \
      --timeout 10000 \
      --req "sdf_filename: \"$sdf\", name: \"$2\", pose: {position: {x: $3, y: $4, z: $5}}" \
      2>&1 | tee -a "$GZ_LOG" | grep -q "data: true"; then
    echo "Model $2 inserted."
  else
    echo "Error: could not insert model $2 (see $GZ_LOG)." >&2
  fi
}
# Base drones: "<name>:<model folder>:<x>:<y>:<z>" separated by spaces. Default: only the X4;
# the others (X3, Tiltrotor, X5) can be added live in the GCS Drones tab.
AERO_BASE_DRONES=${AERO_BASE_DRONES:-"X4:x4:5:-2:1"}
BASE_NAMES=()
for entry in $AERO_BASE_DRONES; do
  IFS=: read -r b_name b_model b_x b_y b_z <<< "$entry"
  spawn "$b_model" "$b_name" "$b_x" "$b_y" "$b_z"
  BASE_NAMES+=("$b_name")
done

# The targets' velocity controllers (MulticopterVelocityControl) start
# disabled: without the enable, the Twist from the joystick/evader policy is ignored. Repeated
# a few times because the first message may arrive before gz-transport discovery.
# Toggling at run time: /<ns>/enable (std_msgs/Bool) through the bridge or the GCS.
(for _ in 1 2 3; do
  for ns in "${BASE_NAMES[@]}"; do
    gz topic -t "/$ns/enable" -m gz.msgs.Boolean -p "data: true" >> "$GZ_LOG" 2>&1
  done
  sleep 1
done) &

# Native TFs: PosePublisher on each model (x500_depth_0 appears with PX4).
"$WS_DIR/gz_pose_tf.sh" "$WORLD_NAME" x500_depth_0 "${BASE_NAMES[@]}" > "$LOG_DIR/gz_pose_tf.log" 2>&1 &

# PX4 SITL with depth camera (detects the world already running).
# Runs in the background + `wait`: `wait` is interrupted by the trapped signals, so
# cleanup starts right away (with PX4 in the foreground, bash only handled SIGTERM
# after PX4 exited). `0<&0` keeps stdin (terminal or sim_manager's FIFO)
# on `cat`, which forwards the typed commands to the PX4 console.
export PX4_SYS_AUTOSTART=4002 PX4_SIM_MODEL=gz_x500_depth PX4_GZ_WORLD=$WORLD_NAME
# Pursuer: x500_gimbal_depth (camera on a pitch gimbal; a "fixed" camera is the gimbal held still,
# gimbal_node). Inserted here under the x500_depth name (same frames, topics and bridge), and the
# PX4 attaches to it instead of spawning its own model (same airframe 4002).
pursuer_sdf="$MODELS_DIR/x500_gimbal_depth/model.sdf"
if [ "${AERO_CAMERAS:-1}" = "0" ]; then
  # Same pursuer without the camera sensors (RGB 1920x1080 and depth 640x480 at 30 Hz, most of
  # the CPU of a simulation): the OakD-Lite link keeps its mass, inertia, visual and collision,
  # so the dynamics do not change. For the virtual-target studies (seno*, degraus*), which never
  # use the camera. Both files are generated from the originals at every start.
  nocam="$LOG_DIR/models"
  mkdir -p "$nocam/OakD-Lite-nosensor"
  python3 - "$PX4_DIR/Tools/simulation/gz/models/OakD-Lite/model.sdf" "$nocam/OakD-Lite-nosensor/model.sdf" \
      "$pursuer_sdf" "$nocam/x500_gimbal_nocam.sdf" <<'PYEOF'
import re, sys
oak_in, oak_out, pur_in, pur_out = sys.argv[1:]
oak, n = re.subn(r'<sensor\b.*?</sensor>', '', open(oak_in).read(), flags=re.S)
assert n == 2, f'expected 2 sensors in {oak_in}, found {n}'
open(oak_out, 'w').write(oak)
pur, n = re.subn(r'model://OakD-Lite\b', f'file://{oak_out}', open(pur_in).read())
assert n == 1, f'expected 1 OakD-Lite include in {pur_in}, found {n}'
open(pur_out, 'w').write(pur)
PYEOF
  pursuer_sdf="$nocam/x500_gimbal_nocam.sdf"
  echo "Pursuer without camera sensors (AERO_CAMERAS=0)."
fi
gimbal_sdf="<sdf version=\"1.9\"><include><uri>file://$pursuer_sdf</uri></include></sdf>"
if gz service -s "/world/$WORLD_NAME/create" --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 10000 \
    --req "name: \"x500_depth_0\", allow_renaming: false, sdf: '$gimbal_sdf'" \
    2>&1 | tee -a "$GZ_LOG" | grep -q "data: true"; then
  echo "Pursuer x500_gimbal_depth inserted as x500_depth_0."
  export PX4_GZ_MODEL_NAME=x500_depth_0
  sleep 1
else
  echo "Error: could not insert x500_gimbal_depth (see $GZ_LOG)." >&2
  exit 1
fi
PX4_ARGS=()
if [ "$PX4_INSTANCE" != "0" ]; then
  # rcS sets MAV_SYS_ID to instance+1 and the /px4_K namespace; offboard_control commands system 1
  # on /fmu/... (each simulation has its own ROS domain, so the same names do not clash).
  PX4_ARGS=(-i "$PX4_INSTANCE")
  export PX4_PARAM_MAV_SYS_ID=1 PX4_UXRCE_DDS_NS=""
fi
if [ -n "$PX4_QUIET" ]; then
  (sleep 4; echo "param set NAV_DLL_ACT 0"; exec cat) 0<&0 | \
    ./build/px4_sitl_default/bin/px4 "${PX4_ARGS[@]}" > "$LOG_DIR/px4.log" 2>&1 &
else
  (sleep 4; echo "param set NAV_DLL_ACT 0"; exec cat) 0<&0 | \
    ./build/px4_sitl_default/bin/px4 "${PX4_ARGS[@]}" &
fi
PX4_PID=$!

wait "$PX4_PID"
echo "PX4 exited (code $?)." >&2
