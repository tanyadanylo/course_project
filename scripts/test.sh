#!/usr/bin/env bash
# Unit tests + coverage of own code; Gazebo is not required.
set -Eeuo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT/src/drone_navigation"
mkdir -p "$ROOT/results"
if python3 -c "import coverage" 2>/dev/null; then
  python3 -m coverage run --branch --source=drone_navigation \
    --omit='drone_navigation/ros/*' -m pytest test -q "$@" | tee "$ROOT/results/tests.txt"
  python3 -m coverage report -m | tee "$ROOT/results/coverage.txt"
else
  python3 -m pytest test -q "$@" | tee "$ROOT/results/tests.txt"
fi
