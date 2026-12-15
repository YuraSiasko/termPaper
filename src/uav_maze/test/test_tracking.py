import math

import pytest

from uav_maze.core.geometry import project_on_path
from uav_maze.core.tracking import PathTracker, TrackerConfig, limit_vector

PATH = [(0.0, 0.0), (3.0, 0.0), (3.0, 3.0)]


def fly(path, seconds=60.0, dt=0.05, lag=0.4):
    """Проста модель дрона: швидкість відпрацьовується з інерцією lag."""
    tracker = PathTracker(TrackerConfig())
    tracker.set_path(path)
    x, y, vx, vy, trace = path[0][0], path[0][1], 0.0, 0.0, []
    for _ in range(int(seconds / dt)):
        cx, cy = tracker.command((x, y), dt)
        assert math.hypot(cx, cy) <= tracker.config.max_speed + 1e-9
        vx, vy = vx + (cx - vx) * dt / lag, vy + (cy - vy) * dt / lag
        x, y = x + vx * dt, y + vy * dt
        trace.append((x, y))
    return trace


def test_reaches_goal_and_stays_near_path():
    trace = fly(PATH)
    assert math.dist(trace[-1], PATH[-1]) < 0.03
    assert max(project_on_path(point, PATH).offset for point in trace) < 0.15


def test_slows_down_before_goal_and_corner():
    tracker = PathTracker(TrackerConfig())
    tracker.set_path(PATH)
    for _ in range(100):
        cruise = math.hypot(*tracker.command((1.0, 0.0), 0.05))
    assert cruise == pytest.approx(0.5)
    assert math.hypot(*tracker.command((2.8, 0.0), 0.05)) < 0.3


def test_small_turn_keeps_speed():
    tracker = PathTracker(TrackerConfig())
    tracker.set_path([(0, 0), (2, 0), (4, 0.2)])
    for _ in range(100):
        speed = math.hypot(*tracker.command((1.7, 0.0), 0.05))
    assert speed == pytest.approx(0.5)


def test_acceleration_is_limited():
    tracker = PathTracker(TrackerConfig())
    tracker.set_path(PATH)
    assert math.hypot(*tracker.command((0.0, 0.0), 0.1)) == pytest.approx(0.04)


def test_cancelled_path_gives_zero_command():
    tracker = PathTracker(TrackerConfig())
    tracker.set_path(PATH)
    tracker.clear()
    assert not tracker.active and tracker.command((1.0, 0.0), 0.05) == (0.0, 0.0)


def test_segment_switching_and_limit():
    tracker = PathTracker(TrackerConfig())
    tracker.set_path(PATH)
    tracker.command((2.95, 0.0), 0.05)
    assert tracker.segment == 1
    assert limit_vector(3.0, 4.0, 1.0) == pytest.approx((0.6, 0.8))
