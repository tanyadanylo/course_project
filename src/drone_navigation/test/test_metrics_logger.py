"""Tests of mission metrics and the journal."""

import csv
import json

import pytest

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.metrics import MissionMetrics
from drone_navigation.core.mission_logger import MissionLogger

STATS = {'length_m': 5.0, 'planning_ms': 12.0, 'expanded': 100, 'axial': 3,
         'diagonal': 4, 'turns': 2, 'vertices': 4, 'passes': 1}


def test_metrics_accumulate():
    metrics = MissionMetrics()
    metrics.add_plan(STATS, False)
    metrics.add_plan(dict(STATS, axial=9), True)
    assert metrics.plans == 2 and metrics.replans == 1
    assert metrics.initial_axial == 3
    assert metrics.expanded == 200
    metrics.update_position(Point2D(0, 0))
    metrics.update_position(Point2D(3, 4))
    metrics.update_position(Point2D(3, 4.01))
    assert metrics.travelled == pytest.approx(5.0)
    metrics.update_clearance(None)
    metrics.update_clearance(float('nan'))
    metrics.update_clearance(0.8)
    metrics.update_clearance(1.2)
    assert metrics.min_clearance == 0.8
    assert metrics.duration is None
    metrics.takeoff_time, metrics.landed_time = 10.0, 70.0
    metrics.waypoint_errors = [0.1, 0.3]
    summary = metrics.summary()
    assert summary['duration_s'] == 60.0
    assert summary['mean_error_m'] == pytest.approx(0.2)
    assert summary['max_error_m'] == pytest.approx(0.3)


def test_empty_summary():
    summary = MissionMetrics().summary()
    assert summary['mean_error_m'] is None and summary['min_lidar_m'] is None


def test_logger_writes_files(tmp_path):
    logger = MissionLogger(str(tmp_path), 'unit')
    logger.event(1.0, 'FOLLOWING', 'PLAN', length=3.2)
    logger.telemetry(1.0, 0.0, 1.0, 2.0, 0.5, 0.0, None, 'FOLLOWING')
    logger.path(1.0, 1, [(0, 0), (1, 1)], STATS, 'initial')
    logger.write_json('summary.json', {'ok': True})
    logger.close()
    logger.close()
    rows = list(csv.reader((logger.directory / 'events.csv').open()))
    assert rows[1][2] == 'PLAN' and json.loads(rows[1][3]) == {'length': 3.2}
    path = json.loads((logger.directory / 'paths.jsonl').read_text())
    assert path['points'] == [[0, 0], [1, 1]]
    assert json.loads((logger.directory / 'summary.json').read_text())['ok']
