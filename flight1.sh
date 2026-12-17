#!/usr/bin/env bash
# Course project, variant 6. FLIGHT 1: maze traversal without additional obstacles
# Usage:  cd course_project && ./flight1.sh
# Opens Gazebo (simulator) and RViz (map, planned path, trajectory).
# After landing all processes stop automatically and the mission
# summary is printed. Press Ctrl+C to stop early.
set -uo pipefail
cd "$(dirname "$0")"
echo "============================================================"
echo "  Course project, variant 6 (route R06)"
echo "  FLIGHT 1: maze traversal without additional obstacles"
echo "  Algorithm B: A*, diagonal heuristic, 8 neighbours, w = 1.0"
echo "  Safety margin 0.5 m, speed 0.7 m/s, tolerance 0.2 m"

echo "============================================================"
[[ -f install/setup.bash ]] || scripts/build.sh
scripts/stop.sh >/dev/null 2>&1 || true
GUI=1 MAX_TIME=2400 scripts/run_scenario.sh t2_baseline "" VIDEO1_maze
STATUS=$?
RUN=$(ls -td runs/*_VIDEO1_maze 2>/dev/null | head -1)
[[ -n "$RUN" ]] && python3 scripts/print_summary.py "$RUN"
exit $STATUS
