#!/usr/bin/env python3
"""Collect mission summaries into a table and draw figures.

    python3 tools/analyze_runs.py [runs_dir] [--out results]

For every run directory (runs/<date>_<name>/<date>_<name>/summary.json) the
script writes one row to results/experiments.csv and a map figure with the
planned paths, the flown trajectory, control points and obstacles. Runs of
the smoothing study (names containing T5_) are compared in results/t5_smoothing.png.
"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

COLUMNS = [
    'run', 'scenario', 'smoothing_mode', 'result', 'success', 'final_state',
    'planned_length_m', 'initial_planned_length_m', 'travelled_m',
    'planning_time_ms', 'expanded_cells', 'plans', 'replans',
    'initial_axial_moves', 'initial_diagonal_moves', 'initial_turns',
    'turns_total', 'duration_s', 'min_lidar_m', 'mean_error_m', 'max_error_m',
    'waypoint_errors_m',
]
T5_ORDER = ['off', 'one_iteration', 'until_stable']


def load_runs(runs_dir: Path) -> list[dict]:
    """Find summary.json files and attach events, paths and telemetry."""
    runs = []
    for summary_path in sorted(runs_dir.glob('*/*/summary.json')):
        directory = summary_path.parent
        summary = json.loads(summary_path.read_text(encoding='utf-8'))
        name = directory.parent.name.split('_', 2)[-1]
        summary['run'] = directory.parent.name
        summary['scenario'] = name
        summary['dir'] = directory
        runs.append(summary)
    return runs


def read_events(directory: Path) -> list[dict]:
    """Return the events of a run."""
    path = directory / 'events.csv'
    if not path.exists():
        return []
    with path.open(encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def read_paths(directory: Path) -> list[dict]:
    """Return the published paths of a run."""
    path = directory / 'paths.jsonl'
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line]


def read_trajectory(directory: Path) -> list[tuple[float, float]]:
    """Return the flown XY trajectory."""
    path = directory / 'telemetry.csv'
    if not path.exists():
        return []
    with path.open(encoding='utf-8') as stream:
        return [(float(r['x']), float(r['y'])) for r in csv.DictReader(stream)]


def obstacles(events: list[dict]) -> list[tuple[str, float, float, float]]:
    """Spawned obstacles (kind, x, y, size) in the map frame."""
    found = []
    for event in events:
        if event['event'] in ('STATIC_SPAWNED', 'DYNAMIC_SPAWNED'):
            details = json.loads(event['details'])
            found.append((event['event'].split('_')[0], details['x'],
                          details['y'], details.get('size', 0.6)))
    return found


def draw_run(run: dict, out: Path, walls=None) -> Path:
    """Map figure of one run."""
    directory = run['dir']
    fig, ax = plt.subplots(figsize=(7, 7))
    if walls:
        for wall in walls:
            ax.fill([wall.x_min, wall.x_max, wall.x_max, wall.x_min],
                    [wall.y_min, wall.y_min, wall.y_max, wall.y_max],
                    color='0.25', zorder=1)
    for index, path in enumerate(read_paths(directory)):
        xs, ys = zip(*path['points'])
        ax.plot(xs, ys, '--', color='tab:green', lw=0.8, alpha=0.6,
                label='planned paths' if index == 0 else None, zorder=2)
    trajectory = read_trajectory(directory)
    if trajectory:
        xs, ys = zip(*trajectory)
        ax.plot(xs, ys, color='tab:blue', lw=1.6, label='flown trajectory', zorder=3)
        ax.plot(xs[0], ys[0], 'k^', ms=9, label='start', zorder=4)
    for index, target in enumerate(run.get('targets', [])):
        ax.add_patch(plt.Circle(target, run.get('waypoint_tolerance', 0.2),
                                color='tab:pink', alpha=0.7, zorder=4))
        ax.annotate(f'P{index + 1}', target, xytext=(5, 5),
                    textcoords='offset points', fontsize=10, zorder=5)
    for kind, x, y, size in obstacles(read_events(directory)):
        color = 'tab:red' if kind == 'DYNAMIC' else 'tab:orange'
        ax.add_patch(plt.Rectangle((x - size / 2, y - size / 2), size, size,
                                   color=color, zorder=4,
                                   label=f'{kind.lower()} obstacle'))
    ax.set_aspect('equal')
    ax.set_xlabel('x, m (map)')
    ax.set_ylabel('y, m (map)')
    ax.set_title(f"{run['scenario']}: {run['result']}")
    ax.grid(alpha=0.3)
    ax.legend(loc='lower right', fontsize=8)
    target = out / f"map_{run['run']}.png"
    fig.savefig(target, dpi=120, bbox_inches='tight')
    plt.close(fig)
    return target


def write_table(runs: list[dict], out: Path) -> Path:
    """experiments.csv with the indicators of Table 7."""
    target = out / 'experiments.csv'
    with target.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, COLUMNS, extrasaction='ignore')
        writer.writeheader()
        for run in runs:
            row = dict(run)
            row['waypoint_errors_m'] = ';'.join(
                f'{e:.3f}' for e in run.get('waypoint_errors_m', []))
            writer.writerow(row)
    return target


def draw_t5(runs: list[dict], out: Path):
    """Comparison of the smoothing modes (latest run of each mode)."""
    latest = {}
    for run in runs:
        if 'T5_' in run['scenario']:
            latest[run['smoothing_mode']] = run
    modes = [m for m in T5_ORDER if m in latest]
    if not modes:
        return None
    metrics = [('initial_turns', 'Turns of the first path'),
               ('planned_length_m', 'Planned length, m'),
               ('travelled_m', 'Travelled distance, m'),
               ('duration_s', 'Mission time, s'),
               ('planning_time_ms', 'Planning time, ms'),
               ('mean_error_m', 'Mean waypoint error, m')]
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.5))
    for ax, (key, title) in zip(axes.flat, metrics):
        values = [latest[m].get(key) or 0 for m in modes]
        bars = ax.bar(modes, values, color=['#9aa5b1', '#5b8def', '#1f4fbf'][:len(modes)])
        ax.bar_label(bars, fmt='%.2f' if max(values) < 10 else '%.0f', fontsize=8)
        ax.set_title(title, fontsize=10)
        ax.grid(axis='y', alpha=0.3)
    fig.suptitle('Smoothing mode study (T5), variant 6')
    fig.tight_layout()
    target = out / 't5_smoothing.png'
    fig.savefig(target, dpi=130)
    plt.close(fig)
    return target


def draw_t5_paths(runs: list[dict], out: Path, walls=None):
    """First planned path to P1 for every smoothing mode (same start map)."""
    latest = {}
    for run in runs:
        if 'T5_' in run['scenario']:
            latest[run['smoothing_mode']] = run
    modes = [m for m in T5_ORDER if m in latest]
    if not modes:
        return None
    fig, axes = plt.subplots(1, len(modes), figsize=(4.6 * len(modes), 4.8),
                             sharey=True)
    if len(modes) == 1:
        axes = [axes]
    for ax, mode in zip(axes, modes):
        if walls:
            for wall in walls:
                ax.fill([wall.x_min, wall.x_max, wall.x_max, wall.x_min],
                        [wall.y_min, wall.y_min, wall.y_max, wall.y_max],
                        color='0.25')
        paths = read_paths(latest[mode]['dir'])
        if paths:
            xs, ys = zip(*paths[0]['points'])
            stats = paths[0]['stats']
            ax.plot(xs, ys, '-o', ms=2.5, color='tab:green', lw=1.3)
            ax.set_title(f"{mode}: {stats['turns']} turns, "
                         f"{stats['length_m']:.2f} m, {stats['vertices']} vertices",
                         fontsize=9)
        ax.plot(0, 0, 'k^', ms=8)
        ax.set_xlim(-6.5, 2.5)
        ax.set_ylim(-1.5, 8.5)
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
    fig.suptitle('First planned path (start -> P1) for each smoothing mode')
    fig.tight_layout()
    target = out / 't5_first_paths.png'
    fig.savefig(target, dpi=130)
    plt.close(fig)
    return target


def main() -> None:
    """Parse arguments and process all runs."""
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[1]
    parser.add_argument('runs_dir', nargs='?', default=str(root / 'runs'))
    parser.add_argument('--out', default=str(root / 'results'))
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    runs = load_runs(Path(args.runs_dir))
    if not runs:
        print('No runs with summary.json found')
        return
    walls = None
    try:
        import sys
        sys.path.insert(0, str(root / 'src' / 'drone_navigation'))
        from drone_navigation.core.world_walls import load_walls
        walls = load_walls(str(root / 'src' / 'drone_navigation' / 'worlds'
                               / 'iris_maze_lab2.sdf'))
    except (ImportError, OSError):
        walls = None
    print('Table:', write_table(runs, out))
    for run in runs:
        print('Figure:', draw_run(run, out, walls))
    t5 = draw_t5(runs, out)
    if t5:
        print('T5 figure:', t5)
        print('T5 paths:', draw_t5_paths(runs, out, walls))


if __name__ == '__main__':
    main()
