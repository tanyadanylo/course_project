#!/usr/bin/env bash
# Experiment series of section 9 (T1-T5) one after another, without windows.
#   scripts/run_series.sh            # all
#   scripts/run_series.sh T5         # only the smoothing study
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export GUI="${GUI:-0}"
ONLY="${1:-all}"
run() { "$ROOT/scripts/run_scenario.sh" "$@" || echo "Run $* ended with an error"; sleep 5; }
if [[ "$ONLY" == all || "$ONLY" == T1 ]]; then run t1_check "" T1_check; fi
if [[ "$ONLY" == all || "$ONLY" == T2 ]]; then run t2_baseline "" T2_baseline; fi
if [[ "$ONLY" == all || "$ONLY" == T3 ]]; then run t3_static "" T3_static; fi
if [[ "$ONLY" == all || "$ONLY" == T4 ]]; then run t4_dynamic "" T4_dynamic; fi
if [[ "$ONLY" == all || "$ONLY" == T5 ]]; then
  for mode in off one_iteration until_stable; do run t2_baseline "$mode" "T5_$mode"; done
fi
python3 "$ROOT/tools/analyze_runs.py" "$ROOT/runs" || true
