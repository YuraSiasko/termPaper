import math

import pytest

from uav_maze.core.metrics import MissionMetrics
from uav_maze.core.mission import WaypointTracker
from uav_maze.core.safety import SafetyConfig, SafetyRules, sector_minimum, valid_ranges


def test_waypoint_needs_settling_inside_tolerance():
    tracker = WaypointTracker([(1.0, 0.0), (2.0, 0.0)], tolerance=0.2, settle_time=1.0)
    assert not tracker.update((0.9, 0.0), 0.0)
    assert not tracker.update((0.5, 0.0), 0.5)  # вихід з допуску скидає відлік
    assert not tracker.update((0.9, 0.0), 1.0)
    assert tracker.update((0.9, 0.0), 2.0)
    assert tracker.index == 1 and tracker.errors == [pytest.approx(0.1)]
    assert tracker.current == (2.0, 0.0)


def test_mission_completion():
    tracker = WaypointTracker([(0.0, 0.0)], settle_time=0.0)
    assert tracker.update((0.2, 0.0), 0.0)  # межа допуску включена
    assert tracker.done and tracker.current is None
    assert not tracker.update((0.0, 0.0), 1.0)


def rules():
    return SafetyRules(SafetyConfig(data_timeout={"scan": 2.0, "map": 10.0}))


def test_missing_and_stale_data():
    safety = rules()
    assert safety.missing() == ["scan", "map"]
    assert safety.violation(0.0) == "no data: scan"
    safety.mark("scan", 0.0)
    safety.mark("map", 0.0)
    assert safety.missing() == [] and safety.violation(2.0) is None
    assert "timeout: scan" in safety.violation(2.1)


def test_critical_distance_needs_consecutive_scans():
    safety = rules()
    safety.mark("scan", 0.0)
    safety.mark("map", 0.0)
    for value in (0.2, 0.2, 0.5, 0.2, 0.2):
        safety.add_distance(value)
    assert safety.violation(0.0) is None
    safety.add_distance(0.2)
    assert "critical distance" in safety.violation(0.0)
    assert set(SafetyConfig().data_timeout) == {"odometry", "scan", "map", "tf"}


def test_range_filters():
    assert valid_ranges([math.inf, math.nan, 0.01, 0.5, 11.0], 0.08, 10.0) == [0.5]
    ranges = [0.3, 2.0, 1.0, math.inf]
    step = math.pi / 2
    assert sector_minimum(ranges, -math.pi, step, 0.0, 0.5, 0.08) == 1.0
    assert sector_minimum(ranges, -math.pi, step, math.pi, 0.5, 0.08) == 0.3
    assert sector_minimum(ranges, -math.pi, step, math.pi / 2, 0.5, 0.08) == math.inf


def test_metrics():
    metrics = MissionMetrics()
    assert math.isnan(metrics.duration)
    for point in ((0, 0), (3, 4), (3, 5)):
        metrics.add_position(point)
    plan = dict(planning_ms=10.0, expanded=100, length=5.0, straight_moves=3,
                diagonal_moves=2, turns=1, replan=False)
    metrics.add_plan(plan)
    metrics.add_plan({**plan, "replan": True, "planning_ms": 20.0})
    metrics.add_range(0.7)
    metrics.add_range(0.9)
    metrics.started_at, metrics.finished_at = 10.0, 70.0
    data = metrics.summary()
    assert data["travelled"] == 6.0 and data["planned_length"] == 5.0
    assert data["replans"] == 1 and data["planning_ms_mean"] == 15.0
    assert data["expanded_total"] == 200 and data["min_distance"] == 0.7
    assert data["duration"] == 60.0 and "_previous" not in data
