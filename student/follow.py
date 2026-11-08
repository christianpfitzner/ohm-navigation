"""Task 3, drive the path: carrot chasing, and what the laser sees that the map does not know.

    pose     (x, y, phi) of the robot in the hall, m and rad
    path     list of points (x, y) in the hall, from the start to the goal

    1  drive_to    the velocity command towards one point, the carrot                    STUDENT 3.1
    2  scan_points the echoes of one scan as points in the hall                          STUDENT 3.2

Replace each `raise NotImplementedError("STUDENT ...")` by your code: the comment above it says in words
what goes there, the task in the handout gives the equation.
"""
import math

import numpy as np


def carrot(path, pose, lookahead, index):
    """The index of the carrot: the first point from `index` on that is at least `lookahead` from the robot.

    The point closest to the robot is found first, from `index` on, so the carrot never goes back along the path.
    Returns (closest, carrot), two indices into path; the carrot is the last point near the end.
    """
    x, y, _ = pose
    window = range(index, min(index + 40, len(path)))           # 40 points ahead are enough to find the robot
    closest = min(window, key=lambda i: math.hypot(path[i][0] - x, path[i][1] - y))
    for i in range(closest, len(path)):
        if math.hypot(path[i][0] - x, path[i][1] - y) >= lookahead:
            return closest, i
    return closest, len(path) - 1


def drive_to(pose, target, v_max=0.4, k_turn=1.5):
    """(v, omega) towards target (x, y): turn by the heading error, slow down while it is large."""
    x, y, phi = pose
    # delta_phi = phi_z - phi_r: the direction to the target (math.atan2) minus the heading, wrapped into
    # (-pi, pi] with wrap(); omega = k_turn * delta_phi; v = v_max * cos(delta_phi), never below 0
    # TODO STUDENT 3.1
    raise NotImplementedError("STUDENT 3.1")
    return v, omega


def scan_points(pose, angles, ranges, range_max):
    """The echoes of one scan as an N x 2 array of points (x, y) in the hall; beams without an echo are dropped.

    The laser sits in the centre of the robot, so beam i hits at (r_i cos phi_i, r_i sin phi_i) in the frame of
    the robot; rotate that by the heading phi and add the position of the robot.
    """
    x, y, phi = pose
    hit = ranges < range_max                                    # range_max = no echo
    r, a = ranges[hit], angles[hit]
    # one line each for the x and the y of all hits in the hall: the angle of beam i in the hall is phi + phi_i
    # TODO STUDENT 3.2
    raise NotImplementedError("STUDENT 3.2")
    return np.column_stack((px, py))


def wrap(angle):
    """angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
