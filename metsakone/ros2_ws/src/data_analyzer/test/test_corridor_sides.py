import math

import pytest

from data_analyzer.corridor_sides import nearest_per_side, yaw_from_quaternion

EAST = 0.0
NORTH = math.pi / 2
WEST = math.pi
SOUTH = -math.pi / 2


def test_heading_east_north_is_left_south_is_right():
    left, right = nearest_per_side((0.0, 0.0), EAST, [(0.0, 10.0), (0.0, -20.0)])
    assert left == pytest.approx(10.0)
    assert right == pytest.approx(20.0)


def test_turning_around_swaps_the_sides():
    left, right = nearest_per_side((0.0, 0.0), WEST, [(0.0, 10.0), (0.0, -20.0)])
    assert left == pytest.approx(20.0)
    assert right == pytest.approx(10.0)


def test_heading_north_east_is_right_west_is_left():
    left, right = nearest_per_side((0.0, 0.0), NORTH, [(49.7, 0.0), (-50.9, 0.0)])
    assert left == pytest.approx(50.9)
    assert right == pytest.approx(49.7)


def test_nearest_on_each_side_wins():
    # Three corridors, two of them on the left: the nearer left one is reported.
    points = [(0.0, 30.0), (0.0, 12.0), (0.0, -45.0)]
    left, right = nearest_per_side((0.0, 0.0), EAST, points)
    assert left == pytest.approx(12.0)
    assert right == pytest.approx(45.0)


def test_one_side_missing():
    left, right = nearest_per_side((0.0, 0.0), EAST, [(5.0, 8.0), (-3.0, 4.0)])
    assert left == pytest.approx(5.0)  # (-3, 4) is nearer than (5, 8), both on the left
    assert right is None


def test_no_corridors():
    assert nearest_per_side((0.0, 0.0), EAST, []) == (None, None)


def test_distance_is_measured_from_the_machine_not_the_origin():
    # Real map coordinates are far from the datum; only the offset matters.
    machine = (1234.5, -678.9)
    left, right = nearest_per_side(machine, SOUTH, [(1234.5 + 7.0, -678.9)])
    # Heading south, a point to the east is on the left.
    assert left == pytest.approx(7.0)
    assert right is None


def test_point_dead_ahead_counts_as_left():
    assert nearest_per_side((0.0, 0.0), EAST, [(15.0, 0.0)]) == (pytest.approx(15.0), None)


@pytest.mark.parametrize('yaw', [0.0, 0.3, NORTH, 2.5, -1.0, SOUTH])
def test_yaw_from_quaternion_round_trip(yaw):
    # Pure rotation about z, as TF gives for map -> base_footprint in 2D mode.
    q = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    assert yaw_from_quaternion(*q) == pytest.approx(yaw)
