#!/bin/bash
# Simulation manager that does not tie the processes to a terminal. Each process runs in the
# background, in its own process group,
# with its output in a separate log file:
#
#   <repo>/logs/<date_time>/{gazebo_px4,xrce_agent,aero_pursuit}.log
#   <repo>/logs/<date_time>/ros/        (per-process ROS 2 logs, ROS_LOG_DIR)
#   <repo>/logs/latest -> current run
#
# Usage:
#   ./sim_manager.sh start [launch args]       e.g. start record:=false
#   ./sim_manager.sh stop                      SIGINT -> SIGTERM -> SIGKILL (only the registered groups)
#   ./sim_manager.sh status
#   ./sim_manager.sh logs                      list the logs of the current run
#   ./sim_manager.sh logs <process> [filter]   tail -f (e.g. logs aero_pursuit pursuit_controller_node)
#   ./sim_manager.sh px4 "<command>"           send a command to the PX4 console (e.g. "commander status")
#   ./sim_manager.sh view                      read-only tmux: one pane per log (closing it does not stop the simulation)
#
# Variables: SCENARIO (file in <repo>/scenarios, run at start), WORLD_NAME (lawn), LOG_LEVEL (warn),
#            XRCE_VERBOSE (3), SKIP_PX4_BUILD, GZ_SIM_VERBOSE, GZ_RENDER_API, GZ_HEADLESS,
#            AERO_BASE_DRONES (target drones of the base world, default "X4:x4:5:-2:1").
#            Several simulations on one host (tools/lanes.py on a native install): LOG_ROOT,
#            AERO_GZ_PARTITION, ROS_DOMAIN_ID, AERO_XRCE_PORT (8888), AERO_PX4_INSTANCE (0),
#            AERO_LAUNCH_ARGS (extra launch arguments) and KILL_STALE=0, one set per simulation.

set -u
WS_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Logs and datasets live at the repository root (works for any clone folder).
REPO_ROOT="$(dirname "$WS_PATH")"
LOG_ROOT=${LOG_ROOT:-$REPO_ROOT/logs}
WORLD_NAME=${WORLD_NAME:-lawn}
LOG_LEVEL=${LOG_LEVEL:-warn}
XRCE_VERBOSE=${XRCE_VERBOSE:-3}
PROCS=(gazebo_px4 xrce_agent aero_pursuit)

# shellcheck source=scenario_env.sh
source "$WS_PATH/scenario_env.sh"

run_dir() {
  readlink -f "$LOG_ROOT/latest" 2>/dev/null
}

# latest -> <dir>. If latest is a plain directory (created by old versions of
# launch_gz_and_drones.sh), `ln -sfn` would create the link INSIDE it and the .pid files would go
# to different places: stop did not find px4_stdin_holder and the `sleep` was left orphaned.
link_latest() {  # link_latest <dir>
  local latest="$LOG_ROOT/latest"
  if [ -d "$latest" ] && [ ! -L "$latest" ]; then
    mv "$latest" "$LOG_ROOT/legacy_$(date -r "$latest" +%Y%m%d_%H%M%S)"
  fi
  ln -sfn "$(basename "$1")" "$latest"   # relative: works on the host and in the container
}

group_alive() {  # group_alive <pgid>: some process of the group still exists
  kill -0 -- "-$1" 2>/dev/null
}

is_running() {  # is_running <process>
  local pidfile
  pidfile="$(run_dir)/$1.pid"
  [ -f "$pidfile" ] && group_alive "$(cat "$pidfile")"
}

spawn() {  # spawn <process> <command> [stdin]
  local name=$1 cmd=$2 input=${3:-/dev/null} dir
  dir=$(run_dir)
  # setsid: own process group => stop signals the process and all its children.
  setsid bash -c "$cmd" > "$dir/$name.log" 2>&1 < "$input" &
  echo $! > "$dir/$name.pid"
  echo "  $name (pid $!) -> $dir/$name.log"
}

cmd_start() {
  local p
  for p in "${PROCS[@]}"; do
    if is_running "$p"; then
      echo "Simulation already running ($p). Use '$0 stop' first." >&2
      exit 1
    fi
  done
  if [ ! -f "$WS_PATH/install/setup.bash" ]; then
    echo "Workspace not built: run 'colcon build' in $WS_PATH" >&2
    exit 1
  fi

  local dir="$LOG_ROOT/$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$dir/ros"
  link_latest "$dir"
  # Own gz-transport partition per computer, on the loopback (see launch_gz_and_drones.sh): the
  # ROS side (scenario runner, pose bridge) talks to the same Gazebo.
  export ROS_LOG_DIR="$dir/ros" LOG_DIR="$dir" GZ_PARTITION="${AERO_GZ_PARTITION:-$(hostname)}"
  export GZ_IP=127.0.0.1
  [ "${AERO_GZ_TAILSCALE:-0}" = "1" ] && command -v tailscale &> /dev/null \
    && TS_IP=$(tailscale ip -4 2>/dev/null) && [ -n "$TS_IP" ] && export GZ_IP=$TS_IP
  # An exported GZ_VERBOSE=1 turned on gz-transport's debug mode (flood in gazebo_px4.log).
  export SKIP_PX4_BUILD="${SKIP_PX4_BUILD:-}" GZ_SIM_VERBOSE="${GZ_SIM_VERBOSE:-${GZ_VERBOSE:-1}}"
  unset GZ_VERBOSE
  export GZ_RENDER_API="${GZ_RENDER_API:-opengl}" GZ_HEADLESS="${GZ_HEADLESS:-}"
  local setup="source $WS_PATH/install/setup.bash"
  local scenario_args="scenario_dir:=$REPO_ROOT/scenarios"
  scenario_env "$REPO_ROOT" "$WS_PATH" || exit 1
  [ -n "${SCENARIO_PATH:-}" ] && scenario_args+=" scenario:=$SCENARIO_PATH"

  # PX4 console through a FIFO, kept open by a `sleep` (no EOF on stdin).
  mkfifo "$dir/px4.stdin"
  setsid sleep infinity > "$dir/px4.stdin" 2> /dev/null < /dev/null &
  echo $! > "$dir/px4_stdin_holder.pid"

  local xrce_port=${AERO_XRCE_PORT:-8888}
  export PX4_UXRCE_DDS_PORT=$xrce_port
  echo "Starting the simulation ($WORLD_NAME, logs in $dir):"
  spawn xrce_agent "MicroXRCEAgent udp4 -p $xrce_port -v $XRCE_VERBOSE"
  spawn gazebo_px4 "cd $WS_PATH && ./launch_gz_and_drones.sh $WORLD_NAME" "$dir/px4.stdin"
  spawn aero_pursuit "$setup && ros2 launch aero_pursuit aero_pursuit_sim.launch.xml \
world_name:=$WORLD_NAME log_level:=$LOG_LEVEL dataset_dir:=$REPO_ROOT/datasets $scenario_args ${AERO_LAUNCH_ARGS:-} $*"
  echo "Follow it with: $0 logs <process> | $0 view | $0 status"
}

stop_group() {  # stop_group <pidfile>
  local pid
  [ -f "$1" ] || return 0
  pid=$(cat "$1")
  # The whole group is tracked: the leader (bash -c) may exit before its children,
  # which would be left orphaned if only the leader were checked.
  group_alive "$pid" || return 0
  kill -INT -- "-$pid" 2>/dev/null
  for _ in $(seq 1 20); do
    group_alive "$pid" || return 0
    sleep 0.5
  done
  kill -TERM -- "-$pid" 2>/dev/null
  for _ in $(seq 1 6); do
    group_alive "$pid" || return 0
    sleep 0.5
  done
  echo "  forcing the shutdown of group $pid (SIGKILL)"
  kill -KILL -- "-$pid" 2>/dev/null
}

cmd_stop() {
  local dir p
  dir=$(run_dir)
  [ -n "$dir" ] || { echo "No run recorded."; return 0; }
  # Reverse order: aero_pursuit closes the rosbag before Gazebo goes away.
  for p in aero_pursuit gazebo_px4 xrce_agent; do
    if is_running "$p"; then
      echo "Stopping $p..."
      stop_group "$dir/$p.pid"
    fi
  done
  stop_group "$dir/px4_stdin_holder.pid"
  echo "Simulation stopped. Logs: $dir"
}

cmd_status() {
  local dir p
  dir=$(run_dir)
  [ -n "$dir" ] || { echo "No run recorded."; return 0; }
  echo "Run: $dir"
  for p in "${PROCS[@]}"; do
    if is_running "$p"; then
      printf "  %-13s running (pid %s, log %s)\n" "$p" "$(cat "$dir/$p.pid")" \
        "$(du -h "$dir/$p.log" 2>/dev/null | cut -f1)"
    else
      printf "  %-13s stopped\n" "$p"
    fi
  done
}

cmd_logs() {
  local dir
  dir=$(run_dir)
  [ -n "$dir" ] || { echo "No run recorded."; return 1; }
  if [ $# -eq 0 ]; then
    ls -la "$dir"/*.log
    echo "Logs ROS 2 por processo: $dir/ros"
    return 0
  fi
  local file="$dir/$1.log"
  [ -f "$file" ] || { echo "Log inexistente: $file" >&2; return 1; }
  if [ $# -ge 2 ]; then
    tail -n 200 -f "$file" | grep --line-buffered -- "$2"
  else
    tail -n 200 -f "$file"
  fi
}

cmd_px4() {
  local fifo
  fifo="$(run_dir)/px4.stdin"
  [ -p "$fifo" ] && is_running gazebo_px4 || { echo "PX4 is not running." >&2; return 1; }
  echo "$*" > "$fifo"
  echo "Sent to the PX4: $* (output: $0 logs gazebo_px4)"
}

cmd_view() {
  local dir session=sim_logs p
  dir=$(run_dir)
  [ -n "$dir" ] || { echo "No run recorded."; return 1; }
  command -v tmux &> /dev/null || { echo "tmux not installed." >&2; return 1; }
  tmux kill-session -t $session 2>/dev/null
  tmux new-session -d -s $session -n logs "tail -n 100 -f $dir/${PROCS[0]}.log"
  for p in "${PROCS[@]:1}"; do
    tmux split-window -t $session:logs "tail -n 100 -f $dir/$p.log"
    tmux select-layout -t $session:logs tiled
  done
  tmux attach-session -t $session
}

case "${1:-}" in
  start) shift; cmd_start "$@" ;;
  stop) cmd_stop ;;
  status) cmd_status ;;
  logs) shift; cmd_logs "$@" ;;
  px4) shift; cmd_px4 "$@" ;;
  view) cmd_view ;;
  *) sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
