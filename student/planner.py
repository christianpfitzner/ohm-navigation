"""Task 2, global navigation: the shortest path through an occupancy grid with Dijkstra's algorithm.

    occupied  numpy bool array, rows x cols: True = wall. Row 0 is the bottom of the hall, column 0 its left edge
    cell      a tuple (row, col); occupied[cell] is the value of that cell
    free      the opposite of occupied after the inflation: where the centre of the robot may be

Every cell is a node of the graph, the edges go to the 8 neighbours (script, "Introduction to graph theory"):
1 cell straight, sqrt(2) cells diagonal, times the resolution in m.

    1  inflate     every wall grows by the radius of the robot (dilation)               STUDENT 2.1
    2  dijkstra    take the open cell with the smallest cost and close it                STUDENT 2.2
                   relax its neighbours: a cheaper way to them goes through this cell    STUDENT 2.3
    3  backtrack   the path from the goal back to the start, along the predecessors      STUDENT 2.4
       distance    the estimate h of A*, the Euclidean distance                          extra task Z.1

Replace each `raise NotImplementedError("STUDENT ...")` by your code: the comment above it says in words
what goes there, the task in the handout gives the steps. `heapq` is a priority queue in a plain list:
`heapq.heappush(queue, (cost, cell))` puts an entry in, `cost, cell = heapq.heappop(queue)` takes out the
one with the smallest cost. `a | b` is the element-wise or of two bool arrays.
"""
import heapq
import math

import numpy as np

SQRT2 = math.sqrt(2.0)
NEIGHBOURS = ((0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0),        # (d_row, d_col, length in cells)
              (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))


def inflate(occupied, radius, resolution):
    """The occupied cells grown by `radius` (m): every cell closer than radius to a wall becomes occupied.

    Dilation with a disc: the grid is shifted by every offset (d_row, d_col) inside the disc, and all
    shifted copies are or-ed together.
    """
    r2 = (radius / resolution) ** 2 + 1e-9              # the radius in cells, squared (0.3 / 0.1 is 2.9999999999999996)
    n = int(math.sqrt(r2))
    inflated = occupied.copy()
    for d_row in range(-n, n + 1):
        for d_col in range(-n, n + 1):
            # only the offsets inside the disc, d_row^2 + d_col^2 <= r2; for those, or the grid shifted by
            # (d_row, d_col) onto `inflated`: shift(occupied, d_row, d_col)
            # TODO STUDENT 2.1
            raise NotImplementedError("STUDENT 2.1")
    return inflated


def dijkstra(free, start, goal, resolution, h=None):
    """Dijkstra's algorithm from start to goal (both (row, col)) on the cells where free is True.

    h   extra task Z.1: the estimate h(cell) of the cost to the goal; None = 0 everywhere, plain Dijkstra
    Returns (cost, parent, closed):
        cost    rows x cols array, the cost of the cheapest way from start found so far (m); inf = never reached
        parent  dict cell -> the cell before it on that way; parent[start] is None
        closed  rows x cols bool array, True for every cell taken out of the queue (finished)
    """
    h = h or (lambda cell: 0.0)
    cost = np.full(free.shape, math.inf)
    closed = np.zeros(free.shape, dtype=bool)
    cost[start] = 0.0
    parent = {start: None}
    queue = [(h(start), start)]
    rows, cols = free.shape
    while queue:
        # take the entry with the smallest cost out of the queue; an entry of a closed cell is an old one:
        # skip it (continue). Otherwise close the cell, and stop the loop (break) when it is the goal
        # TODO STUDENT 2.2
        raise NotImplementedError("STUDENT 2.2")
        r, c = cell
        for d_row, d_col, length in NEIGHBOURS:
            nb = (r + d_row, c + d_col)
            if not (0 <= nb[0] < rows and 0 <= nb[1] < cols) or not free[nb] or closed[nb]:
                continue
            if d_row and d_col and not (free[r + d_row, c] and free[r, c + d_col]):
                continue                                   # no diagonal step past the corner of a wall
            # the cost of the way to nb through cell: cost of cell plus the length of the edge in m.
            # Cheaper than what nb has? Then that is nb's new cost, cell its parent, and nb goes into the
            # queue with the priority new cost + h(nb)
            # TODO STUDENT 2.3
            raise NotImplementedError("STUDENT 2.3")
    return cost, parent, closed


def backtrack(parent, start, goal):
    """The path as a list of cells from start to goal; [] when the goal was never reached."""
    if goal not in parent:
        return []
    path = [goal]
    # follow parent[...] from the goal until the start is in the list, then turn the list round
    # TODO STUDENT 2.4
    raise NotImplementedError("STUDENT 2.4")
    return path


def distance(cell, goal, resolution):
    """Extra task Z.1: the estimate h of A*, the Euclidean distance from cell to goal in m."""
    # TODO STUDENT Z.1
    raise NotImplementedError("STUDENT Z.1")


# ------------------------------------------------------------------ given

def shift(grid, d_row, d_col):
    """grid moved by d_row rows and d_col columns; what moves in from the edge is False."""
    out = np.zeros_like(grid)
    rows, cols = grid.shape
    out[max(d_row, 0):rows + min(d_row, 0), max(d_col, 0):cols + min(d_col, 0)] = \
        grid[max(-d_row, 0):rows + min(-d_row, 0), max(-d_col, 0):cols + min(-d_col, 0)]
    return out


def path_length(path, resolution):
    """Length of a path of cells in m."""
    return sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(path, path[1:])) * resolution
