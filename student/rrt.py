"""Task 1: a path from the start to the goal with a Rapidly-exploring Random Tree (RRT).

    free     bool array rows x cols, True where the centre of the robot may be (map inflated by the robot radius)
    grid     grid.cell(x, y) -> (row, col), grid.inside(row, col), grid.bounds, grid.resolution
    point    tuple (x, y) in m
    nodes    array N x 2, the points of the tree; nodes[0] is the start
    parent   int array of length N; parent[i] is the index of the node before node i, parent[0] = -1

    sample          random point in the hall, the goal with probability goal_bias      STUDENT 1.1
    nearest         index of the node closest to a point                              STUDENT 1.2
    steer           one step of at most `step` from a node towards a point            STUDENT 1.3
    collision_free  is the straight line from a to b free?                            STUDENT 1.4
    rrt             add the new node, add the goal when it is in reach                STUDENT 1.5
    backtrack       path from the start to the goal along the parents                 STUDENT 1.6

Replace each `raise NotImplementedError("STUDENT ...")` with your code; the handout has the pseudo code.
`rng.random()` is a number in [0, 1), `rng.uniform(a, b)` one in [a, b). `nodes[:, 0]` is the x of all nodes,
`np.hypot(dx, dy)` the length of each (dx, dy), `np.argmin(d)` the index of the smallest entry.
"""
import math
import time
from dataclasses import dataclass

import numpy as np


@dataclass
class Tree:
    nodes: np.ndarray           # N x 2, in the order they were added
    parent: np.ndarray          # N, -1 for the start
    goal: int                   # index of the goal in nodes, -1 if it was not reached
    iterations: int             # rounds of the loop
    ms: float = 0.0             # run time of rrt()


def sample(rng, bounds, goal, goal_bias):
    """A random point (x, y) in bounds = (x_min, y_min, x_max, y_max), or the goal with probability goal_bias."""
    x_min, y_min, x_max, y_max = bounds
    # if rng.random() < goal_bias: the goal; else x uniform in [x_min, x_max) and y uniform in [y_min, y_max)
    # TODO STUDENT 1.1
    raise NotImplementedError("STUDENT 1.1")


def nearest(nodes, point):
    """Index of the row of nodes (N x 2) closest to point."""
    # the distance of every node to the point with numpy (no loop), then the index of the smallest
    # TODO STUDENT 1.2
    raise NotImplementedError("STUDENT 1.2")


def steer(near, point, step):
    """The point at distance `step` from near towards point; point itself if it is not farther than step."""
    dx, dy = point[0] - near[0], point[1] - near[1]
    d = math.hypot(dx, dy)
    # d <= step: return point; else near + step * (dx, dy) / d
    # TODO STUDENT 1.3
    raise NotImplementedError("STUDENT 1.3")


def collision_free(a, b, free, grid):
    """True if every cell on the straight line from a to b is on the map and free.

    The line is checked every half cell, both ends included.
    """
    n = int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (0.5 * grid.resolution))) + 1
    # for t in np.linspace(0, 1, n): the cell of a + t (b - a); False if it is off the map or not free
    # TODO STUDENT 1.4
    raise NotImplementedError("STUDENT 1.4")


def rrt(free, grid, start, goal, step=0.5, goal_bias=0.05, iterations=10000, rng=None):
    """Grow a tree from start (x, y) until it reaches goal (x, y), at most `iterations` rounds. Returns a Tree."""
    begin = time.perf_counter()
    rng = rng if rng is not None else np.random.default_rng()
    nodes = np.zeros((iterations + 2, 2))
    parent = np.full(iterations + 2, -1, dtype=int)
    nodes[0] = start
    n = 1                                                    # the tree is nodes[:n]
    reached = -1
    k = 0
    for k in range(1, iterations + 1):
        q_rand = sample(rng, grid.bounds, goal, goal_bias)
        i_near = nearest(nodes[:n], q_rand)
        q_new = steer(nodes[i_near], q_rand, step)
        if not collision_free(nodes[i_near], q_new, free, grid):
            continue
        # add q_new as nodes[n] with the parent i_near, n += 1. If the goal is at most `step` from q_new and the
        # line to it is free: add the goal with the parent n - 1, reached = its index, n += 1, break
        # TODO STUDENT 1.5
        raise NotImplementedError("STUDENT 1.5")
    return Tree(nodes[:n].copy(), parent[:n].copy(), reached, k, (time.perf_counter() - begin) * 1e3)


def backtrack(nodes, parent, goal):
    """The path [(x, y), ...] from node 0 to node `goal`; [] if goal is -1."""
    path = []
    i = goal
    # follow parent from the goal until -1, append each node as a tuple of two floats, then reverse the list
    # TODO STUDENT 1.6
    raise NotImplementedError("STUDENT 1.6")
    return path


def path_length(path):
    """Length of a path of points in m."""
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))
