#!/usr/bin/env bash
# Start Gazebo (lab world), the DDS agent and ArduPilot SITL in the
# background. Usage: start_sim.sh <run_dir> <gui:0|1>
# Prints the PIDs (process groups) of the started programs to <run_dir>/sim.pids.
# Temporary working directories in /tmp; no `set -e`, the caller checks
# that the simulation time advances.
RUN_DIR="$1"
GUI="${2:-1}"
set +u
source "$(dirname "$0")/setup_env.sh"
D=$(mktemp -d /tmp/dn_sim_XXXX)
M=$D/models
mkdir -p "$M" "$D/sitl"
# Run-local copy of the drone model without the unused gimbal camera
# (saves rendering time; geometry and physics unchanged).
for model in gimbal_small_3d iris_with_gimbal; do
  mkdir -p "$M/$model"
  for item in "$ARDUPILOT_GAZEBO_DIR/models/$model"/*; do
    case $(basename "$item") in
      model.sdf|model.config) cp "$item" "$M/$model/" ;;
      *) ln -s "$item" "$M/$model/" ;;
    esac
  done
done
sed -i '/<sensor name="camera"/,/<\/sensor>/d' "$M/gimbal_small_3d/model.sdf"
export GZ_SIM_RESOURCE_PATH="$M:$GZ_SIM_RESOURCE_PATH"
WORLD="${WORLD_FILE:-$ARDUPILOT_GAZEBO_DIR/worlds/iris_maze_lab2.sdf}"
P=$ARDUPILOT_DIR/Tools/autotest/default_params
printf 'DDS_ENABLE 1\nDDS_DOMAIN_ID %s\nDDS_UDP_PORT %s\n' \
  "${ROS_DOMAIN_ID:-0}" "$DDS_UDP_PORT" > "$D/sitl/dds.parm"
if [[ "$GUI" == 1 ]]; then
  setsid gz sim -r -v3 "$WORLD" > "$RUN_DIR/gazebo.log" 2>&1 &
else
  setsid gz sim -s -r -v3 --headless-rendering "$WORLD" > "$RUN_DIR/gazebo.log" 2>&1 &
fi
echo $! > "$RUN_DIR/sim.pids"
setsid MicroXRCEAgent udp4 -p "$DDS_UDP_PORT" > "$RUN_DIR/agent.log" 2>&1 &
echo $! >> "$RUN_DIR/sim.pids"
(cd "$D/sitl" && setsid "$ARDUPILOT_DIR/build/sitl/bin/arducopter" -I0 --model JSON \
   --serial0=tcp:0:nowait --defaults "$P/copter.parm,$P/gazebo-iris.parm,dds.parm" \
   > "$RUN_DIR/sitl.log" 2>&1 & echo $! >> "$RUN_DIR/sim.pids")
echo "$D" > "$RUN_DIR/sim_tmpdir"
