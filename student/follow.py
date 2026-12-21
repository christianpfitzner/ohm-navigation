"""Task 2: drive to a point, follow a path with a carrot, shorten the RRT path.

    pose     (x, y, phi) of the robot, m and rad
    path     list of points (x, y) from the start to the end
    visible  visible(a, b) is True if the straight line from a to b is free (collision_free of task 1)

    drive_to  velocity command towards a point                                     STUDENT 2.1
    carrot    the point of the path closest to the robot, and the carrot           STUDENT 2.2
    shortcut  remove the corners the robot can drive past in a straight line       STUDENT 2.3

Replace each `raise NotImplementedError("STUDENT ...")` with your code; the handout has the pseudo code.
"""
import math

WINDOW = 40                     # points searched for the closest point, from `index` on: 2 m at 5 cm spacing


def drive_to(pose, target, v_max=0.4, k_turn=1.5):
    """(v, omega) towards target (x, y)."""
    x, y, phi = pose
    # dphi = wrap(direction to the target - phi); omega = k_turn * dphi; v = v_max * cos(dphi), not below 0
    # TODO STUDENT 2.1
    raise NotImplementedError("STUDENT 2.1")
    return v, omega


def carrot(path, pose, lookahead, index):
    """(closest, carrot), two indices into path.

    closest  the point nearest to the robot in path[index:index + WINDOW]
    carrot   the first point from closest on that is at least `lookahead` from the robot, else the last point
    """
    x, y, _ = pose
    window = range(index, min(index + WINDOW, len(path)))
    # closest: the index in window with the smallest distance to (x, y); then go forward from closest while the
    # point is nearer than lookahead and not the last point
    # TODO STUDENT 2.2
    raise NotImplementedError("STUDENT 2.2")


def shortcut(path, visible):
    """From each point, go straight to the farthest later point that is visible. First and last point stay."""
    if len(path) < 3:
        return list(path)
    out = [path[0]]
    i = 0
    # while i < last index: j from the last index down to i + 1, the first j with visible(path[i], path[j]);
    # append path[j], continue with i = j
    # TODO STUDENT 2.3
    raise NotImplementedError("STUDENT 2.3")
    return out


def resample(path, spacing=0.05):
    """The path with a point every `spacing` m; the corners stay."""
    if not path:
        return []
    out = [tuple(path[0])]
    for a, b in zip(path, path[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / spacing)))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return out


def wrap(angle):
    """angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))
