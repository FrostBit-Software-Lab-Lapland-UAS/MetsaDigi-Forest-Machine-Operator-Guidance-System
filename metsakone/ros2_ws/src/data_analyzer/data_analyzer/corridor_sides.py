"""
Which nearby corridor is on the machine's left, and which on its right.

Pure maths, no ROS imports, so it can be tested anywhere.

Everything is in the RViz ``map`` frame: x east, y north, metres, with yaw
measured counter-clockwise from +x (ROS REP 103). The points are the closest
point on each nearby corridor, as published by path-assistant on
``/nearby_corridors``.
"""

import math


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Heading (rotation about z) in radians from a ROS orientation quaternion."""
    return math.atan2(2.0 * ((w * z) + (x * y)), 1.0 - (2.0 * ((y * y) + (z * z))))


def nearest_per_side(machine_xy, yaw: float, points):
    """
    Distance in metres to the nearest point on the left and on the right.

    A point is on the left when it lies counter-clockwise of the heading, i.e.
    the 2D cross product of the heading and the machine-to-point vector is
    positive. A point dead ahead or dead behind (cross product exactly zero)
    counts as left; in practice that is a corridor the machine is crossing,
    and either side is as good as the other.

    :param machine_xy: machine position (x, y)
    :param yaw: machine heading in radians
    :param points: iterable of (x, y) closest points, in any order
    :return: (left_m, right_m), each None when no point is on that side
    """
    hx, hy = math.cos(yaw), math.sin(yaw)
    mx, my = machine_xy
    left = right = None
    for px, py in points:
        vx, vy = px - mx, py - my
        distance = math.hypot(vx, vy)
        if (hx * vy) - (hy * vx) >= 0.0:
            if left is None or distance < left:
                left = distance
        elif right is None or distance < right:
            right = distance
    return left, right
