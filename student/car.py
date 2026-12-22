"""Task 4: an RRT for a car with Ackermann steering.

    q        pose (x, y, phi) of the centre of the rear axle, m and rad
    arc      list of poses (x, y, phi) along one edge of the tree, without its start
    free, grid, rng, start, goal, step, goal_bias, iterations: as in rrt.py

The car follows the kinematic bicycle model

    x' = v cos(phi)     y' = v sin(phi)     phi' = v tan(delta) / wheelbase

With a fixed steering angle delta it drives a circle of radius wheelbase / tan(delta).

    arc       drive `length` m with a fixed steering angle                         STUDENT 4.1
    steer     of the arcs with ANGLES steering angles, the one that ends closest  STUDENT 4.2
    nearest   the node with the smallest distance plus heading_weight * heading error (given)
    rrt       the RRT of task 1 with arcs as edges (given)
    path      the poses from the start to the goal (given)

Replace each `raise NotImplementedError("STUDENT ...")` with your code; the handout has the pseudo code.
"""
import math
import time
from dataclasses import dataclass

import numpy as np

import rrt as task1

DS = 0.05                       # m, longest step of arc()
ANGLES = 5                      # steering angles of steer(), from -steer_max to steer_max
GOAL_RADIUS = 0.3               # m: the tree has reached the goal when a node is this close to it


@dataclass
class Tree:
    nodes: np.ndarray           # N x 3, poses (x, y, phi) in the order they were added
    parent: np.ndarray          # N, -1 for the start
    edges: list                 # edges[i]: the arc from nodes[parent[i]] to nodes[i]; edges[0] = []
    goal: int                   # index of the node at the goal, -1 if it was not reached
    iterations: int             # rounds of the loop
    ms: float = 0.0             # run time of rrt()


def arc(q, delta, length, wheelbase):
    """The poses after each of n equal steps of at most DS when the car drives `length` m from q with the
    steering angle delta. The last pose is the end of the arc; q is not in the list."""
    x, y, phi = q
    n = max(1, math.ceil(length / DS))
    ds = length / n
    out = []
    # n times: x += ds cos(phi), y += ds sin(phi), phi += ds tan(delta) / wheelbase, append (x, y, phi)
    # TODO STUDENT 4.1
    raise NotImplementedError("STUDENT 4.1")
    return out


def steer(near, point, step, steer_max, wheelbase):
    """Of the arcs of length `step` from near with the ANGLES steering angles from -steer_max to steer_max, the one
    whose end is closest to point (x, y)."""
    # for delta in np.linspace(-steer_max, steer_max, ANGLES): the arc and the distance from its last pose to the
    # point; return the arc with the smallest distance
    # TODO STUDENT 4.2
    raise NotImplementedError("STUDENT 4.2")


def nearest(nodes, point, heading_weight):
    """Index of the node with the smallest distance to point plus heading_weight times the angle between its
    heading and the direction to point. With heading_weight 0 this is nearest() of task 1."""
    dx, dy = point[0] - nodes[:, 0], point[1] - nodes[:, 1]
    error = np.arctan2(dy, dx) - nodes[:, 2]
    error = np.abs(np.arctan2(np.sin(error), np.cos(error)))
    return int(np.argmin(np.hypot(dx, dy) + heading_weight * error))


def rrt(free, grid, start, goal, step=0.5, goal_bias=0.05, iterations=10000, rng=None,
        steer_max=math.radians(30.0), wheelbase=0.4, heading_weight=0.5):
    """The RRT of task 1 for the car, from start (x, y, phi) to goal (x, y). Returns a Tree.

    The differences: the nearest node takes the heading into account, an edge is an arc of steer(), the collision
    check runs from pose to pose along the arc, and the goal is reached when a node is within GOAL_RADIUS.
    """
    begin = time.perf_counter()
    rng = rng if rng is not None else np.random.default_rng()
    nodes = np.zeros((iterations + 1, 3))
    parent = np.full(iterations + 1, -1, dtype=int)
    edges = [[]]
    nodes[0] = start
    n, reached, k = 1, -1, 0
    for k in range(1, iterations + 1):
        q_rand = task1.sample(rng, grid.bounds, goal, goal_bias)
        i_near = nearest(nodes[:n], q_rand, heading_weight)
        edge = steer(tuple(nodes[i_near]), q_rand, step, steer_max, wheelbase)
        poses = [tuple(nodes[i_near])] + edge
        if not all(task1.collision_free(a, b, free, grid) for a, b in zip(poses, poses[1:])):
            continue
        nodes[n], parent[n] = edge[-1], i_near
        edges.append(edge)
        n += 1
        if math.dist(edge[-1][:2], goal) <= GOAL_RADIUS:
            reached = n - 1
            break
    return Tree(nodes[:n].copy(), parent[:n].copy(), edges, reached, k, (time.perf_counter() - begin) * 1e3)


def path(tree):
    """The poses from the start to the goal along the arcs; [] if the goal was not reached."""
    if tree.goal < 0:
        return []
    arcs, i = [], tree.goal
    while i > 0:
        arcs.append(tree.edges[i])
        i = tree.parent[i]
    poses = [tuple(tree.nodes[0])] + [q for a in reversed(arcs) for q in a]
    return [(float(x), float(y), float(phi)) for x, y, phi in poses]
