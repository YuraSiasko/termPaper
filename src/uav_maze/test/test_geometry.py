import math

import pytest

from uav_maze.core import geometry as g

CORNER = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]


def test_absolute_targets_subtract_deltas():
    assert g.absolute_targets((1.0, 2.0), [(4.6, 0.5), (6.4, -1.4)]) == [
        pytest.approx((-3.6, 1.5)), pytest.approx((-5.4, 3.4))]


def test_waypoint_error_formula():
    assert g.distance((0.0, 0.0), (3.0, 4.0)) == 5.0


def test_path_length_and_turns():
    assert g.path_length(CORNER) == 4.0
    assert g.path_length([]) == 0.0
    assert g.count_turns(CORNER) == 1
    assert g.count_turns([(0, 0), (1, 0), (2, 0)]) == 0


def test_turn_angle_wraps_through_pi():
    path = [(0, 0), (-1, 0.1), (-2, 0.0)]
    assert g.turn_angles(path)[0] == pytest.approx(2 * math.atan(0.1))


def test_projection_respects_first_segment():
    assert g.project_on_path((1.0, 0.5), CORNER).point == (1.0, 0.0)
    assert g.project_on_path((1.0, 0.5), CORNER, 1).point == (2.0, 0.5)


def test_projection_needs_segment():
    with pytest.raises(ValueError):
        g.project_on_path((0, 0), [(1, 1)])


def test_projection_on_degenerate_segment():
    assert g.project_on_path((0, 1), [(0, 0), (0, 0)]).offset == 1.0


def test_remaining_path_and_point_along():
    assert g.remaining_path((1.0, 0.2), CORNER) == [(1.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
    assert g.point_along(CORNER, 3.0) == (2.0, 1.0)
    assert g.point_along(CORNER, 99.0) == (2.0, 2.0)
