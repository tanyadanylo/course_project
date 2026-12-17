#!/usr/bin/env bash
# Build the ROS 2 package (run from any directory).
set -Eeuo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck disable=SC1091
source "$ROOT/scripts/setup_env.sh"
cd "$ROOT"
colcon build --symlink-install --packages-select drone_navigation
echo "Build finished. Run: source $ROOT/install/setup.bash"
