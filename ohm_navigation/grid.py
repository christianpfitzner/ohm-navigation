"""The occupancy grid of a hall: the walls of the simulator's world file, rasterised into square cells.

    grid = from_world(world, 0.1)        # cells of 0.1 m; True = occupied
    row, col = grid.cell(x, y)           # the cell a point of the hall lies in
    x, y = grid.point(row, col)          # the centre of a cell

Row 0 is the bottom of the hall (y = 0), column 0 the left edge (x = 0): the layout of nav_msgs/OccupancyGrid,
whose data is the grid row by row from the bottom, `index = row * width + col`. The round obstacles of a config
(`obstacles.circles`) are not in it unless `circles=True`: the map the robot is given only knows the walls.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Grid:
    occupied: np.ndarray            # bool, rows x cols
    resolution: float               # m, edge of one cell
    x0: float = 0.0                 # m, the lower left corner of cell (0, 0)
    y0: float = 0.0

    @property
    def shape(self) -> tuple:
        return self.occupied.shape

    def cell(self, x: float, y: float) -> tuple:
        return int(math.floor((y - self.y0) / self.resolution)), int(math.floor((x - self.x0) / self.resolution))

    def point(self, row: int, col: int) -> tuple:
        return self.x0 + (col + 0.5) * self.resolution, self.y0 + (row + 0.5) * self.resolution

    def inside(self, row: int, col: int) -> bool:
        return 0 <= row < self.occupied.shape[0] and 0 <= col < self.occupied.shape[1]

    def cells(self, xy: np.ndarray) -> tuple:
        """(rows, cols) of N points (N x 2), as two integer arrays; points outside the grid are dropped."""
        rows = np.floor((xy[:, 1] - self.y0) / self.resolution).astype(int)
        cols = np.floor((xy[:, 0] - self.x0) / self.resolution).astype(int)
        keep = (rows >= 0) & (rows < self.shape[0]) & (cols >= 0) & (cols < self.shape[1])
        return rows[keep], cols[keep]


def from_world(world, resolution: float = 0.1, circles: bool = False) -> Grid:
    """The walls (and with circles=True the round obstacles) of a mecanum_lab World as a Grid."""
    cols = int(round(world.size[0] / resolution))
    rows = int(round(world.size[1] / resolution))
    occupied = np.zeros((rows, cols), dtype=bool)
    for wall in world.walls:
        c0, c1 = int(round(wall.x0 / resolution)), int(round(wall.x1 / resolution))
        r0, r1 = int(round(wall.y0 / resolution)), int(round(wall.y1 / resolution))
        occupied[max(r0, 0):min(r1, rows), max(c0, 0):min(c1, cols)] = True
    if circles:
        yy, xx = (np.mgrid[0:rows, 0:cols] + 0.5) * resolution
        for c in world.circles:
            occupied |= (xx - c.x) ** 2 + (yy - c.y) ** 2 <= c.r ** 2
    return Grid(occupied, resolution)


def to_message_data(values: np.ndarray) -> list:
    """int8 values 0..100 (-1 = unknown) of a rows x cols array, in the order of nav_msgs/OccupancyGrid."""
    return [int(v) for v in values.astype(np.int8).ravel()]


def from_message(msg) -> Grid:
    """A Grid from a nav_msgs/OccupancyGrid: a cell is occupied from 50 on (unknown counts as occupied).

    The resolution is a float32 in the message: 0.1 arrives as 0.10000000149, and 4 cells of that are a hair more
    than 0.4 m, so the inflation by 0.4 m would lose its outermost cells. Rounded to a micrometre it is 0.1 again.
    """
    info = msg.info
    data = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
    return Grid((data >= 50) | (data < 0), round(float(info.resolution), 6),
                float(info.origin.position.x), float(info.origin.position.y))
