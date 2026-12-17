#!/usr/bin/env bash
# Environment of the course project. Source it: `source scripts/setup_env.sh`.
# Paths can be overridden by variables set before sourcing.
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PROJECT_ROOT
export ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export ARDUPILOT_MSGS_SETUP="${ARDUPILOT_MSGS_SETUP:-$HOME/fpv_labs/install/setup.bash}"
export ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
export ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
export DDS_UDP_PORT="${DDS_UDP_PORT:-2019}"

# ROS setup scripts use unset variables: disable `set -u` while sourcing.
_NOUNSET=0
if [[ $- == *u* ]]; then _NOUNSET=1; set +u; fi
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
[[ -f "$ARDUPILOT_MSGS_SETUP" ]] && source "$ARDUPILOT_MSGS_SETUP"
# shellcheck disable=SC1091
[[ -f "$PROJECT_ROOT/install/setup.bash" ]] && source "$PROJECT_ROOT/install/setup.bash"
if [[ $_NOUNSET == 1 ]]; then set -u; fi

export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
# WSL: GPU LiDAR is rendered in software (stable in WSLg). Set SOFTWARE_GL=0 to disable.
if [[ "${SOFTWARE_GL:-1}" == 1 ]]; then
  # Few render threads leave CPU time for ArduPilot SITL (lockstep).
  export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
fi
