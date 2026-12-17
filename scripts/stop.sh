#!/usr/bin/env bash
# Stop process groups started by run_scenario.sh (stored in runs/.pids).
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PID_FILE="$ROOT/runs/.pids"
if [[ ! -f "$PID_FILE" ]]; then
  echo "No running scenario recorded."; exit 0
fi
while read -r pid; do
  [[ -n "$pid" ]] && kill -TERM -- "-$pid" 2>/dev/null
done < "$PID_FILE"
sleep 3
while read -r pid; do
  [[ -n "$pid" ]] && kill -KILL -- "-$pid" 2>/dev/null
done < "$PID_FILE"
rm -f "$PID_FILE"
echo "Stopped."
