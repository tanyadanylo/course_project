#!/usr/bin/env python3
"""Print the flight log and the mission summary of a run."""
import csv
import json
import pathlib
import sys

KEYS_TO_SKIP = ('world_x', 'world_y', 'notes', 'axial', 'diagonal')


def describe(event: str, d: dict) -> str:
    """Turn one logged event into a short English sentence."""
    if event == 'STATE':
        text = f"{d.get('previous')} -> {d.get('new')}"
        return text + (f" ({d['reason']})" if d.get('reason') else '')
    if event == 'WAYPOINT':
        t, a = d.get('target', [0, 0]), d.get('actual', [0, 0])
        return (f"Waypoint P{d.get('index')} reached: target ({t[0]:.2f}; {t[1]:.2f}), "
                f"actual ({a[0]:.2f}; {a[1]:.2f}), error {d.get('error'):.3f} m")
    if event == 'STATIC_SPAWNED':
        return (f"Static obstacle placed at ({d.get('x')}; {d.get('y')}), "
                f"size {d.get('size')} m")
    if event == 'DYNAMIC_SPAWNED':
        drone = d.get('drone', [0, 0])
        return (f"Dynamic obstacle appeared at ({d.get('x'):.2f}; {d.get('y'):.2f}), "
                f'drone at ({drone[0]:.2f}; {drone[1]:.2f})')
    if event == 'BLOCKED':
        return f"Path to P{d.get('waypoint')} blocked: {d.get('reason')} -> braking"
    if event == 'READY':
        return f"System ready: start {d.get('start')}, {len(d.get('targets', []))} waypoints"
    if event in ('PLAN', 'RESUMED'):
        verb = 'Path planned' if event == 'PLAN' else 'New path built, mission resumed'
        return (f"{verb} to P{d.get('waypoint')}: length {d.get('length_m')} m, "
                f"{d.get('planning_ms')} ms, {d.get('expanded')} cells expanded")
    if event == 'PLAN_FAILED':
        return f"No path to P{d.get('waypoint')}: {d.get('reason')}"
    if event == 'LANDED':
        return 'Landed' + (' successfully' if d.get('success') else ' (mission not completed)')
    parts = [f'{k}={v}' for k, v in d.items() if k not in KEYS_TO_SKIP]
    return event.replace('_', ' ').capitalize() + (': ' + ', '.join(parts) if parts else '')


def print_log(events_file: pathlib.Path) -> None:
    """Print every logged mission event as one line."""
    print('=' * 60)
    print('FLIGHT LOG (time is simulation time, s)')
    print('=' * 60)
    with events_file.open(newline='') as handle:
        for row in csv.DictReader(handle):
            if row['event'] == 'STATE':
                continue  # the state column already shows the transitions
            try:
                details = json.loads(row['details'] or '{}')
            except json.JSONDecodeError:
                details = {}
            print(f"{float(row['time_s']):8.1f}  {row['state']:<19} "
                  f"{describe(row['event'], details)}")


def print_summary(s: dict, folder: pathlib.Path) -> None:
    """Print the main mission metrics."""
    ok = 'SUCCESS' if s.get('success') else 'NOT COMPLETED (' + str(s.get('result')) + ')'
    print('=' * 60)
    print('MISSION SUMMARY')
    print('=' * 60)
    print(f'Mission result:              {ok}')
    print(f"Planner:                     {s.get('planner')}")
    print(f"Path smoothing:              {s.get('smoothing_mode')}")
    print(f"Distance travelled, m:       {s.get('travelled_m')}")
    print(f"Duration (sim time), s:      {s.get('duration_s')}")
    print(f"Replans:                     {s.get('replans')}")
    print(f"Min LiDAR distance, m:       {s.get('min_lidar_m')}")
    for i, (target, err) in enumerate(zip(s.get('targets', []),
                                          s.get('waypoint_errors_m', [])), 1):
        print(f'  P{i} ({target[0]:6.2f}; {target[1]:6.2f})  error {err:.3f} m')
    print(f"Mean / max error, m:         {s.get('mean_error_m')} / {s.get('max_error_m')}")
    print('Logs:', folder)
    print('=' * 60)


def main() -> int:
    """Find the mission files under the given run directory and print them."""
    root = pathlib.Path(sys.argv[1])
    found = sorted(root.rglob('summary.json'))
    if not found:
        print('Mission summary not found:', root)
        return 1
    folder = found[-1].parent
    if (folder / 'events.csv').exists():
        print_log(folder / 'events.csv')
    print_summary(json.loads(found[-1].read_text()), folder)
    return 0


if __name__ == '__main__':
    sys.exit(main())
