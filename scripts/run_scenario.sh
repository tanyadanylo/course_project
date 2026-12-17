#!/usr/bin/env bash
# One experiment: Gazebo + ArduPilot SITL + DDS agent + ROS 2 mission.
#
#   scripts/run_scenario.sh <scenario> [smoothing_mode] [run_name]
#
#   scenario:  t1_check | t2_baseline | t3_static | t4_dynamic | video_obstacles
#   smoothing: off | one_iteration | until_stable (default from variant6.yaml)
#   env:       GUI=0 (no Gazebo/RViz windows), SEED=<n> (dynamic obstacle)
#
# The world is the unchanged lab world iris_maze_lab2.sdf; the drone starts
# at (0; 0). Logs: runs/<date>_<name>/. All processes stop when it ends.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/setup_env.sh"

SCENARIO="${1:-t2_baseline}"
SMOOTHING="${2:-}"
NAME="${3:-${SCENARIO}${SMOOTHING:+_$SMOOTHING}}"
GUI="${GUI:-1}"
RVIZ="${RVIZ:-$GUI}"
SEED="${SEED:-}"
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="$ROOT/runs/${STAMP}_${NAME}"
PID_FILE="$ROOT/runs/.pids"

if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "ERROR: build the package first: scripts/build.sh" >&2; exit 1
fi
if pgrep -f "gz sim" >/dev/null || pgrep -f "sitl/bin/arducopter" >/dev/null \
    || pgrep -x MicroXRCEAgent >/dev/null; then
  echo "ERROR: Gazebo, SITL or the DDS agent is already running." >&2
  echo "Stop the previous run (scripts/stop.sh) and try again." >&2
  exit 1
fi
WORLD="${WORLD_FILE:-$ARDUPILOT_GAZEBO_DIR/worlds/iris_maze_lab2.sdf}"
if [[ ! -f "$WORLD" ]]; then
  WORLD="$ROOT/install/drone_navigation/share/drone_navigation/worlds/iris_maze_lab2.sdf"
fi
SITL_BIN="$ARDUPILOT_DIR/build/sitl/bin/arducopter"
PARAMS="$ARDUPILOT_DIR/Tools/autotest/default_params"
for f in "$SITL_BIN" "$PARAMS/copter.parm" "$PARAMS/gazebo-iris.parm" \
         "$ARDUPILOT_GAZEBO_DIR/build/libArduPilotPlugin.so"; do
  [[ -e "$f" ]] || { echo "ERROR: missing $f" >&2; exit 1; }
done
command -v MicroXRCEAgent >/dev/null || { echo "ERROR: MicroXRCEAgent not found" >&2; exit 1; }

mkdir -p "$RUN_DIR/sitl"
: > "$PID_FILE"
echo "Run directory: $RUN_DIR"
{
  echo "scenario=$SCENARIO smoothing=${SMOOTHING:-default} name=$NAME seed=${SEED:-random}"
  echo "world=$WORLD"; echo "date=$(date -Is)"; uname -a
} > "$RUN_DIR/run_info.txt"

cleanup() {
  trap - EXIT INT TERM
  echo "Stopping simulation processes..."
  while read -r pgid; do
    [[ -n "$pgid" ]] && kill -TERM -- "-$pgid" 2>/dev/null || true
  done < "$PID_FILE"
  sleep 3
  while read -r pgid; do
    [[ -n "$pgid" ]] && kill -KILL -- "-$pgid" 2>/dev/null || true
  done < "$PID_FILE"
  rm -f "$PID_FILE"
  # SITL may leave its process group, so stop the remaining programs by name.
  for pattern in "ros2 launch drone_navigation" "drone_navigation/lib" \
      async_slam_toolbox_node parameter_bridge "gz sim" "sitl/bin/arducopter" \
      MicroXRCEAgent; do
    pkill -KILL -f "$pattern" 2>/dev/null || true
  done
  if [[ -n "${SITL_DIR:-}" ]]; then cp -r "$SITL_DIR/." "$RUN_DIR/sitl/" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start() {  # start <log> <command...> in its own process group
  local log="$1"; shift
  setsid "$@" >"$log" 2>&1 </dev/null &
  echo $! >> "$PID_FILE"
}


"$ROOT/scripts/start_sim.sh" "$RUN_DIR" "$GUI"
cat "$RUN_DIR/sim.pids" >> "$PID_FILE"
SITL_DIR="$(cat "$RUN_DIR/sim_tmpdir")/sitl"

sim_time() {  # current simulation time of Gazebo, whole seconds
  timeout 6 gz topic -e -t /stats -n 1 2>/dev/null \
    | awk '/sim_time/{f=1} f&&/^ *sec:/{print $2; exit} f&&/}/{print 0; exit}' || true
}
echo "Waiting for Gazebo and SITL..."
# No gz CLI queries while the world loads: on WSL they stalled the
# Gazebo/SITL lockstep. Wait first, then check that simulation time runs.
sleep "${GZ_STARTUP_WAIT:-25}"
T=""
for _ in $(seq 1 30); do
  T="$(sim_time)"
  echo "  sim time: ${T:-none}"
  if [[ -n "$T" && "$T" -ge 5 ]]; then break; fi
  sleep 3
done
echo "Gazebo simulation time: ${T:-none} s"
if [[ -z "$T" || "$T" -lt 5 ]]; then
  echo "ERROR: simulation does not run, see gazebo.log and sitl.log" >&2
  tail -5 "$RUN_DIR/sitl.log" >&2
  exit 1
fi

echo "Starting ROS 2 nodes (scenario $SCENARIO)..."
# ros2 launch rejects empty values: pass optional arguments only when set.
LAUNCH_ARGS=("scenario:=$SCENARIO" "run_name:=$NAME" "log_dir:=$RUN_DIR"
             "rviz:=$([[ "$RVIZ" == 1 ]] && echo true || echo false)")
[[ -n "$SMOOTHING" ]] && LAUNCH_ARGS+=("smoothing_mode:=$SMOOTHING")
[[ -n "$SEED" ]] && LAUNCH_ARGS+=("seed:=$SEED")
# Background launch: Ctrl+C and MAX_TIME are handled by this script.
setsid ros2 launch drone_navigation mission.launch.py "${LAUNCH_ARGS[@]}" \
  > "$RUN_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!
echo "$LAUNCH_PID" >> "$PID_FILE"
MAX_TIME="${MAX_TIME:-1500}"
ELAPSED=0
while kill -0 "$LAUNCH_PID" 2>/dev/null; do
  sleep 5
  ELAPSED=$((ELAPSED + 5))
  if (( ELAPSED % 15 == 0 )); then
    grep -E "mission_node.*(->|Waiting|Waypoint|ready|WARN|ERROR|summary)" \
      "$RUN_DIR/launch.log" | tail -1 || true
  fi
  if (( ELAPSED >= MAX_TIME )); then
    echo "ERROR: scenario exceeded MAX_TIME=${MAX_TIME}s" >&2
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null; sleep 8
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null
    break
  fi
done
wait "$LAUNCH_PID" 2>/dev/null
STATUS=$?
(( ELAPSED >= MAX_TIME )) && STATUS=124
SUMMARY=$(find "$RUN_DIR" -name summary.json | head -1)
if [[ -n "$SUMMARY" ]]; then
  echo "===== Mission summary ($SUMMARY)"; cat "$SUMMARY"
fi
exit "$STATUS"
