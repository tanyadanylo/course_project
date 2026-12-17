"""Mission journal: events, telemetry, paths and the summary (FR-13)."""

from __future__ import annotations

import csv
from datetime import datetime
import json
import os
from pathlib import Path
from typing import Any, Optional


class MissionLogger:
    """Writes one run directory with CSV/JSON files."""

    def __init__(self, base_dir: str, run_name: Optional[str] = None) -> None:
        """Create the run directory."""
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        name = run_name or 'mission'
        self.directory = Path(os.path.expanduser(base_dir)) / f'{stamp}_{name}'
        self.directory.mkdir(parents=True, exist_ok=True)
        self._events = (self.directory / 'events.csv').open(
            'w', newline='', encoding='utf-8')
        self._events_writer = csv.writer(self._events)
        self._events_writer.writerow(['time_s', 'state', 'event', 'details'])
        self._telemetry = (self.directory / 'telemetry.csv').open(
            'w', newline='', encoding='utf-8')
        self._telemetry_writer = csv.writer(self._telemetry)
        self._telemetry_writer.writerow(
            ['time_s', 'x', 'y', 'z', 'vx_cmd', 'vy_cmd', 'lidar_min', 'state'])
        self._paths = (self.directory / 'paths.jsonl').open('w', encoding='utf-8')

    def event(self, stamp: float, state: str, name: str, **details: Any) -> None:
        """Record a state change, command, error or result."""
        self._events_writer.writerow(
            [f'{stamp:.3f}', state, name, json.dumps(details, ensure_ascii=False)])
        self._events.flush()

    def telemetry(self, stamp: float, x: float, y: float, z: float,
                  vx: float, vy: float, lidar_min: Optional[float],
                  state: str) -> None:
        """Record one telemetry sample."""
        self._telemetry_writer.writerow([
            f'{stamp:.3f}', f'{x:.3f}', f'{y:.3f}', f'{z:.3f}',
            f'{vx:.3f}', f'{vy:.3f}',
            '' if lidar_min is None else f'{lidar_min:.3f}', state])

    def path(self, stamp: float, waypoint: int, points, stats: dict,
             reason: str) -> None:
        """Record a published path."""
        record = {'time_s': round(stamp, 3), 'waypoint': waypoint,
                  'reason': reason, 'stats': stats,
                  'points': [[round(p[0], 3), round(p[1], 3)] for p in points]}
        self._paths.write(json.dumps(record) + '\n')
        self._paths.flush()

    def write_json(self, name: str, data: dict) -> Path:
        """Write a JSON document into the run directory."""
        target = self.directory / name
        target.write_text(json.dumps(data, indent=2, ensure_ascii=False),
                          encoding='utf-8')
        return target

    def close(self) -> None:
        """Flush and close all files."""
        for stream in (self._events, self._telemetry, self._paths):
            if not stream.closed:
                stream.flush()
                stream.close()
