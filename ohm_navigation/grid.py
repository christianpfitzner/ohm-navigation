"""Occupancy grid of the hall, rasterised from the walls of the simulator's world file.

    grid = from_world(world, 0.1)                             # cells of 0.1 m, True = occupied
    row, col = grid.cell(x, y)
    x, y = grid.point(row, col)                               # centre of the cell
    blocked = inflate(grid.occupied, 0.4, grid.resolution)    # walls grown by 0.4 m

Row 0 is the bottom of the hall (y = 0), column 0 its left edge (x = 0), as in nav_msgs/OccupancyGrid
(index = row * width + col). Round obstacles of the config are only included with circles=True.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Grid:
    occupied: np.ndarray            # bool, rows x cols
    resolution: float               # m, edge of one cell
    x0: float = 0.0                 # m, lower left corner of cell (0, 0)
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
        """(rows, cols) of N points (N x 2) as two int arrays; points outside the grid are dropped."""
        rows = np.floor((xy[:, 1] - self.y0) / self.resolution).astype(int)
        cols = np.floor((xy[:, 0] - self.x0) / self.resolution).astype(int)
        keep = (rows >= 0) & (rows < self.shape[0]) & (cols >= 0) & (cols < self.shape[1])
        return rows[keep], cols[keep]

    @property
    def bounds(self) -> tuple:
        """(x_min, y_min, x_max, y_max) of the grid in m."""
        rows, cols = self.occupied.shape
        return self.x0, self.y0, self.x0 + cols * self.resolution, self.y0 + rows * self.resolution


def shift(grid: np.ndarray, d_row: int, d_col: int) -> np.ndarray:
    """grid shifted by d_row rows and d_col columns, filled with False."""
    out = np.zeros_like(grid)
    rows, cols = grid.shape
    out[max(d_row, 0):rows + min(d_row, 0), max(d_col, 0):cols + min(d_col, 0)] = \
        grid[max(-d_row, 0):rows + min(-d_row, 0), max(-d_col, 0):cols + min(-d_col, 0)]
    return out


def inflate(occupied: np.ndarray, radius: float, resolution: float) -> np.ndarray:
    """occupied grown by `radius` m: dilation with a disc (script, figure 5.3)."""
    r2 = (radius / resolution) ** 2 + 1e-9              # radius in cells, squared; 0.3 / 0.1 = 2.9999999999999996
    n = int(math.sqrt(r2))
    inflated = occupied.copy()
    for d_row in range(-n, n + 1):
        for d_col in range(-n, n + 1):
            if d_row ** 2 + d_col ** 2 <= r2:
                inflated |= shift(occupied, d_row, d_col)
    return inflated


def from_world(world, resolution: float = 0.1, circles: bool = False) -> Grid:
    """Grid of the walls of a mecanum_lab World, with circles=True also of its round obstacles."""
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
    """A rows x cols array of values 0..100 (-1 = unknown) as the data of a nav_msgs/OccupancyGrid."""
    return [int(v) for v in values.astype(np.int8).ravel()]


def from_message(msg) -> Grid:
    """Grid from a nav_msgs/OccupancyGrid; values from 50 and unknown are occupied.

    The resolution is a float32 (0.1 arrives as 0.10000000149); it is rounded, otherwise inflate() loses a ring.
    """
    info = msg.info
    data = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
    return Grid((data >= 50) | (data < 0), round(float(info.resolution), 6),
                float(info.origin.position.x), float(info.origin.position.y))
