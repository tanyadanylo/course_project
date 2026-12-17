#!/usr/bin/env bash
# Course project, variant 6. FLIGHT 2: static obstacle + dynamic obstacle during the flight
# Usage:  cd course_project && ./flight2.sh
# Opens Gazebo (simulator) and RViz (map, planned path, trajectory).
# After landing all processes stop automatically and the mission
# summary is printed. Press Ctrl+C to stop early.
set -uo pipefail
cd "$(dirname "$0")"
echo "============================================================"
echo "  Course project, variant 6 (route R06)"
echo "  FLIGHT 2: static obstacle + dynamic obstacle during the flight"
echo "  Algorithm B: A*, diagonal heuristic, 8 neighbours, w = 1.0"
echo "  Safety margin 0.5 m, speed 0.7 m/s, tolerance 0.2 m"
echo "  Static obstacle (red box) is placed on the drone path BEFORE takeoff."
echo "  Dynamic obstacle appears at a random place on the drone path during"
echo "  the flight (not on a wall, not on the drone). The drone avoids it."
echo "============================================================"
[[ -f install/setup.bash ]] || scripts/build.sh
scripts/stop.sh >/dev/null 2>&1 || true
GUI=1 MAX_TIME=2400 scripts/run_scenario.sh video_obstacles "" VIDEO2_obstacles
STATUS=$?
RUN=$(ls -td runs/*_VIDEO2_obstacles 2>/dev/null | head -1)
[[ -n "$RUN" ]] && python3 scripts/print_summary.py "$RUN"
exit $STATUS
