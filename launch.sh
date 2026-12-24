#!/usr/bin/env bash
# Starts the full Helios stack in a tmux session, one window per layer, in the
# order launch_helios.md gives. Each layer waits until the one before it is up.
#
#   ./launch.sh             start and attach (mapping with slam_toolbox)
#   ./launch.sh --map NAME  AMCL on saved map NAME instead, with its object memory
#   ./launch.sh --record    also record a bag to datasets/cosmos_runs/
#   ./launch.sh --rviz      also open Nav2's RViz
#   ./launch.sh stop        stop everything, last layer first
#
# Inside tmux: Ctrl+b then a window number to look at a layer, Ctrl+b d to
# detach and leave it running. A layer that fails stays open in its window.
set -euo pipefail

WS="$(cd "$(dirname "$0")" && pwd)"
SESSION=helios
SETUP="source $WS/install/setup.bash"
COSMOS_DIR="$WS/src/cosmos_pkg/cosmos_server"
POLICY="$WS/src/rl_pkg/rl_sim/policies/tracker_v3.onnx"
MAPS="$WS/src/mapping_localization_pkg/slam_toolbox/maps"

RECORD_TOPICS=(
  /cmd_vel /cmd_vel_joy /cmd_vel_mux /cmd_vel_rl /cmd_vel_safe /cmd_vel_smoothed
  /collision_monitor_state /cosmos/decision /cosmos/thoughts /cosmos/goal_text /exploration/frontiers
  /global_costmap/costmap /local_costmap/costmap /joy /map /mission/goal_pose
  /amcl_pose /odometry/filtered /people/keep_out /people/personal_space /plan /rl/route /rl/status
  /rosout /scan /supervisor/status /tf /tf_static
  /zed/zed_node/rgb/color/rect/image/compressed
  /zed/zed_node/depth/depth_registered   # raw, about 50 MB/s
)

# Window names, in start order; stop walks them backwards.
WINDOWS=(motors sensors joystick map nav2 rl supervisor cosmos bridge frontiers record)

say() { printf '\n\033[1m[launch] %s\033[0m\n' "$*"; }

stop_all() {
  if ! tmux has-session -t "$SESSION" 2>/dev/null; then
    say "no '$SESSION' session running"
  else
    local i w
    for ((i = ${#WINDOWS[@]} - 1; i >= 0; i--)); do
      w="$SESSION:${WINDOWS[i]}"
      tmux list-windows -t "$SESSION" -F '#W' | grep -x "${WINDOWS[i]}" >/dev/null || continue
      say "stopping ${WINDOWS[i]}"
      tmux send-keys -t "$w" C-c
      # Ctrl+C lets the bag recorder close its file; give each layer time to exit.
      for _ in $(seq 20); do
        [[ "$(tmux display -p -t "$w" '#{pane_current_command}')" == bash ]] && break
        sleep 0.5
      done
    done
  fi
  (cd "$COSMOS_DIR" && docker compose down) || true
  # Last, because when stop runs inside the session this also ends the script.
  tmux kill-session -t "$SESSION" 2>/dev/null || true
}

# Runs a command in a new window of the session.
start() {
  local name=$1 cmd=$2
  say "starting $name"
  tmux new-window -t "$SESSION" -n "$name"
  tmux send-keys -t "$SESSION:$name" "$SETUP && $cmd" Enter
}

# grep -q would exit early and, under pipefail, fail the pipe with SIGPIPE.
has_topic() { ros2 topic list | grep -x "$1" >/dev/null; }
nav2_active() { ros2 lifecycle get /bt_navigator | grep '^active' >/dev/null; }
has_node() { ros2 node list | grep -x "$1" >/dev/null; }
cosmos_healthy() { curl -sf http://127.0.0.1:8000/health; }

# Waits until a check passes; stops the script, leaving the session up to inspect.
wait_for() {
  local what=$1 limit=$2
  shift 2
  for ((t = 0; t < limit; t += 2)); do
    "$@" >/dev/null 2>&1 && { say "$what is up"; return; }
    sleep 2
  done
  say "$what is not up after ${limit} s: see 'tmux attach -t $SESSION', then './launch.sh stop'"
  exit 1
}

if [[ "${1:-}" == stop ]]; then
  stop_all
  exit 0
fi

RECORD=false
RVIZ=false
MAP=""
while (($#)); do
  case $1 in
    --record) RECORD=true ;;
    --rviz) RVIZ=true ;;
    --map) MAP=${2:?--map needs a saved map name, e.g. myhome}; shift ;;
    *) echo "unknown option: $1 (use --record, --rviz, --map NAME or stop)" >&2; exit 2 ;;
  esac
  shift
done
if [[ -n $MAP && ! -f $MAPS/slam_toolbox_$MAP.yaml ]]; then
  echo "no saved map $MAPS/slam_toolbox_$MAP.yaml" >&2
  exit 2
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "'$SESSION' is already running: 'tmux attach -t $SESSION', or './launch.sh stop' first" >&2
  exit 1
fi

# These reset on reboot and cost frames when wrong; warn, never change them here.
if (($(sysctl -n net.core.rmem_max) < 33554432)); then
  say "WARNING: socket buffer is small; run: sudo sysctl -w net.core.rmem_max=33554432 net.core.rmem_default=33554432"
fi
if ! nvpmodel -q 2>/dev/null | grep 50W >/dev/null; then
  say "WARNING: could not confirm the 50 W power mode (sudo nvpmodel -q)"
fi

# shellcheck disable=SC1091
set +u   # ROS setup scripts read unset variables
source "$WS/install/setup.bash"
set -u
ros2 daemon start >/dev/null 2>&1 || true

tmux new-session -d -s "$SESSION" -n shell
tmux send-keys -t "$SESSION:shell" "$SETUP" Enter

# The reasoner takes minutes to load, so start it first and check it last.
start cosmos "cd $COSMOS_DIR && docker compose up -d && docker compose logs -f"

start motors "ros2 launch low_level_control_pkg roboclaw_driver.launch.py"
wait_for "motors" 30 has_topic /roboclaw/wheel_encoders

say "keep the rover still while the sensors start"
start sensors "ros2 launch sensor_fusion bringup.launch.py"
wait_for "sensors + EKF" 90 has_topic /odometry/filtered

start joystick "ros2 launch low_level_control_pkg joy_teleop.launch.py"
wait_for "joystick" 30 has_topic /joy

if [[ -n $MAP ]]; then
  start map "ros2 launch mapping_localization_pkg amcl_localization.launch.py map:=$MAPS/slam_toolbox_$MAP.yaml"
  wait_for "AMCL on $MAP" 60 has_topic /map
  MEMORY="memory_file:=$MAPS/slam_toolbox_$MAP.objects.json"
else
  start map "ros2 launch mapping_localization_pkg slam_toolbox.launch.py rviz:=false"
  wait_for "slam_toolbox" 60 has_topic /map
  # A fresh file per mapping run: positions only hold on the map being built now.
  MEMORY="memory_file:=$MAPS/live_$(date +%Y%m%d_%H%M%S).objects.json localization_pose_topic:=/pose"
fi

start nav2 "ros2 launch navigation_pkg navigation.launch.py rviz:=$RVIZ"
wait_for "Nav2" 120 nav2_active

start rl "ros2 launch rl_bridge rl_bridge.launch.py policy:=$POLICY"
wait_for "RL bridge" 60 has_topic /rl/status

start supervisor "ros2 launch rl_supervisor rl_supervisor.launch.py"
wait_for "supervisor" 30 has_topic /supervisor/status

wait_for "Cosmos server" 600 cosmos_healthy
start bridge "ros2 launch cosmos_bridge cosmos_bridge.launch.py $MEMORY"
wait_for "cosmos_bridge" 60 has_node /cosmos_bridge

start frontiers "ros2 launch mapping_localization_pkg exploration.launch.py selector:=false"
wait_for "frontier detector" 60 has_topic /exploration/frontiers

if $RECORD; then
  out="$WS/datasets/cosmos_runs/$(date +%Y%m%d_%H%M%S)_ground"
  mkdir -p "$out"
  start record "ros2 bag record -s mcap -o $out/bag ${RECORD_TOPICS[*]}"
fi

say "stack is up. Home is where the rover is at its first goal. Send goals from the 'shell' window, e.g.
  ros2 run cosmos_bridge send_goal explore
  ros2 run cosmos_bridge send_goal the trash can
  ros2 run cosmos_bridge send_goal stop
Stop everything with ./launch.sh stop (the bag closes cleanly)."
tmux select-window -t "$SESSION:shell"
if [[ -t 1 ]]; then
  tmux attach -t "$SESSION" || true
  # Replace the stale startup text this terminal shows again once tmux leaves.
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    say "detached; the stack is still running ('tmux attach -t $SESSION' to return)"
  else
    say "stack stopped"
  fi
fi
