"""Task 1, reactive navigation: from one laser scan straight to a velocity command, no map, no memory.

    angles   numpy array, the angle phi_i of every beam in the frame of the robot, in (-pi, pi], 0 = ahead
    ranges   numpy array, the range r_i of every beam in m; a beam without an echo is range_max

The robot drives where there is the most free space in front of it (script, section "Reactive obstacle
avoidance"):

    1  weights     f1(phi) prefers the beams ahead, f2(r) says how close an obstacle is      STUDENT 1.1
    2  steer       the direction alpha from the weighted sum of all beams, the speed v        STUDENT 1.2

Replace each `raise NotImplementedError("STUDENT ...")` by your code: the comment above it says in words
what goes there, the task in the handout gives the equation. numpy works on whole arrays: `np.cos(angles)`
is the cosine of every angle, `a * b` multiplies element by element, `np.sum(a)` adds all entries up,
`np.exp(x)` is e^x.
"""
import math

import numpy as np

ROBOT_RADIUS = 0.21             # m, the robot is a circle of this radius around its centre


def weights(angles, ranges):
    """f1(phi_i) and f2(r_i) of every beam, two arrays of the length of `angles`.

    f1 is 1 straight ahead and 0 at the side; a beam behind the robot (|phi| > 90 deg) gets 0 as well.
    f2 is about 1 for an obstacle right at the robot, 0.5 at 1 m and about 0 from 2 m on.
    """
    # f1 = (cos(2 phi) + 1) / 2, and 0 where |phi| > pi/2 (np.where(condition, a, b));
    # f2 = 1 - 1 / (1 + e^(-5 r + 5))
    # TODO STUDENT 1.1
    raise NotImplementedError("STUDENT 1.1")
    return f1, f2


def steer(angles, ranges, v_max=0.4, d_max=1.0, sector=math.radians(30.0), goal=None, goal_weight=0.0):
    """(alpha, v): the direction to drive (rad, 0 = straight on, left positive) and the speed (m/s).

    goal         the direction of the goal in the frame of the robot (rad), or None
    goal_weight  the goal counts like this many free beams straight ahead (task 1.2, second run)
    """
    f1, f2 = weights(angles, ranges)
    free = f1 * (1.0 - f2)                      # beam i: ahead and free -> close to 1
    gx, gy = (goal_weight * math.cos(goal), goal_weight * math.sin(goal)) if goal is not None else (0.0, 0.0)
    ahead = np.abs(angles) <= sector
    # alpha: atan2 of the weighted sums of sin(phi_i) and cos(phi_i), with the weight `free` of every beam;
    # the goal is one more beam: add gy to the sine sum and gx to the cosine sum.
    # d: the smallest range of the beams `ahead`, minus ROBOT_RADIUS (the free way in front of the robot);
    # v = v_max * d / d_max while d < d_max, else v_max; never below 0
    # TODO STUDENT 1.2
    raise NotImplementedError("STUDENT 1.2")
    return alpha, v
