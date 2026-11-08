"""What the node does with every scan, without ROS: so the node, the tests and tools/simulate.py run the same code.

    nav = Navigator(task, grid, params, reactive=..., planner=..., follow=...)   # the student modules
    nav.set_goal(pose, (gx, gy))                 # tasks 2 and 3: plan from the pose to the goal
    v, omega = nav.control(t, pose, angles, ranges, range_max)

The student modules come in as arguments; nothing here imports student/.

    task 1   reactive: alpha and v of reactive.steer, omega = k_turn * alpha
    task 2   plan once (Dijkstra on the inflated map), the robot stands; a new goal plans again
    task 3   plan, drive the path by carrot chasing, and plan again when the laser finds an obstacle on it
"""
import math
import time
from dataclasses import dataclass, field

import numpy as np

from .grid import Grid

PARAMETERS = {
    "v_max": 0.4,               # m/s
    "k_turn": 1.5,              # 1/s: omega = k_turn * angle
    "d_max": 1.0,               # m, task 1: slower when the free way ahead is shorter than this
    "goal_weight": 0.0,         # task 1: the goal counts like this many free beams ahead; 0 = no goal
    "radius": 0.4,              # m, inflation: robot radius 0.21 m and a margin
    "astar": False,             # extra task Z.1: A* with the Euclidean distance as h
    "lookahead": 0.3,           # m, task 3: distance of the carrot
    "goal_tolerance": 0.15,     # m, task 3: goal reached
    "mark_range": 4.0,          # m, task 3: echoes up to this range go into the map
}
WHEEL = 0.55                    # m/s: |v| + (lx + ly) |omega| at most, 11 rad/s on a wheel of 0.05 m
LEVER = 0.27                    # m, lx + ly of the mecanum robot
OMEGA_MAX = 1.5                 # rad/s


@dataclass
class Plan:
    start: tuple
    goal: tuple
    cells: list                 # [(row, col), ...], [] = no path
    points: list                # [(x, y), ...] the centres of the cells
    cost: np.ndarray            # rows x cols, inf = never reached
    closed: np.ndarray          # rows x cols bool
    length: float               # m
    ms: float                   # time of dijkstra() + backtrack()
    reason: str = ""            # why there is no path

    @property
    def expanded(self) -> int:
        return int(np.count_nonzero(self.closed))


@dataclass
class State:
    goal: tuple = None          # (x, y) in the hall
    plan: Plan = None
    index: int = 0              # closest point of the path
    carrot: int = 0
    reached: bool = False
    replans: int = 0
    events: list = field(default_factory=list)      # lines for the log, taken by the node


def limit(v: float, omega: float) -> tuple:
    """(v, omega) scaled together so that no wheel runs faster than 11 rad/s and omega stays below 1.5 rad/s."""
    omega = max(-OMEGA_MAX, min(OMEGA_MAX, omega))
    need = abs(v) + LEVER * abs(omega)
    scale = min(1.0, WHEEL / need) if need > 0 else 1.0
    return v * scale, omega * scale


def disc(shape: tuple, cell: tuple, n: int) -> np.ndarray:
    rows, cols = np.ogrid[0:shape[0], 0:shape[1]]
    return (rows - cell[0]) ** 2 + (cols - cell[1]) ** 2 <= n * n


class Navigator:

    def __init__(self, task: int, grid: Grid, params: dict, reactive, planner, follow):
        self.task, self.grid = int(task), grid
        self.p = dict(PARAMETERS, **(params or {}))
        self.reactive, self.planner, self.follow = reactive, planner, follow
        self.state = State()
        self.inflated = None
        self.seen = np.zeros(grid.shape, dtype=bool)        # cells the laser found occupied, not in the map
        if self.task >= 2:
            self.inflated = planner.inflate(grid.occupied, float(self.p["radius"]), grid.resolution)
            self.blocked = self.inflated.copy()
            # an echo this close to a wall of the map is that wall
            self.known = planner.inflate(grid.occupied, 1.5 * grid.resolution, grid.resolution)

    # ------------------------------------------------------------------ planning

    def plan(self, pose: tuple, goal: tuple) -> Plan:
        g = self.grid
        start, end = g.cell(pose[0], pose[1]), g.cell(goal[0], goal[1])
        free = ~self.blocked
        empty = np.zeros(g.shape, dtype=bool)
        if not g.inside(*end) or not free[end]:
            return Plan(start, end, [], [], np.full(g.shape, math.inf), empty, 0.0, 0.0,
                        "the goal is in a wall or closer to one than radius")
        if not g.inside(*start):
            return Plan(start, end, [], [], np.full(g.shape, math.inf), empty, 0.0, 0.0, "the robot is off the map")
        if not free[start]:                       # the robot is inside the inflation: let it out the shortest way
            n = int(math.ceil(float(self.p["radius"]) / g.resolution)) + 1
            free = free | (disc(g.shape, start, n) & ~g.occupied & ~self.seen)
        h = None
        if self.p["astar"]:
            h = lambda cell: self.planner.distance(cell, end, g.resolution)     # noqa: E731
        begin = time.perf_counter()
        cost, parent, closed = self.planner.dijkstra(free, start, end, g.resolution, h)
        cells = self.planner.backtrack(parent, start, end)
        ms = (time.perf_counter() - begin) * 1e3
        points = [g.point(*c) for c in cells]
        reason = "" if cells else "no way to the goal: every way is blocked"
        return Plan(start, end, cells, points, cost, closed,
                    self.planner.path_length(cells, g.resolution), ms, reason)

    def set_goal(self, pose: tuple, goal: tuple) -> Plan:
        s = self.state
        s.goal, s.reached, s.index, s.carrot = (float(goal[0]), float(goal[1])), False, 0, 0
        s.plan = self.plan(pose, s.goal)
        self.say_plan("plan")
        return s.plan

    def say_plan(self, what: str) -> None:
        p = self.state.plan
        algo = "A*" if self.p["astar"] else "Dijkstra"
        if p.cells:
            self.state.events.append(
                f"{what}: {algo} {len(p.cells)} cells, {p.length:.2f} m, {p.expanded} cells closed, {p.ms:.0f} ms")
        else:
            self.state.events.append(f"{what}: {algo} found no path ({p.reason}), {p.expanded} cells closed")

    # ------------------------------------------------------------------ every scan

    def control(self, t: float, pose: tuple, angles, ranges, range_max: float) -> tuple:
        if self.task == 1:
            goal = None
            if self.state.goal is not None and float(self.p["goal_weight"]) > 0:
                gx, gy = self.state.goal
                goal = self.follow.wrap(math.atan2(gy - pose[1], gx - pose[0]) - pose[2])
            alpha, v = self.reactive.steer(angles, ranges, float(self.p["v_max"]), float(self.p["d_max"]),
                                           goal=goal, goal_weight=float(self.p["goal_weight"]))
            return limit(v, float(self.p["k_turn"]) * alpha)
        s = self.state
        if self.task == 2 or s.plan is None or not s.plan.cells or s.reached:
            return 0.0, 0.0
        self.mark(pose, angles, ranges, range_max)
        path = s.plan.points
        s.index, s.carrot = self.follow.carrot(path, pose, float(self.p["lookahead"]), s.index)
        if self.on_path_blocked():
            s.replans += 1
            s.plan = self.plan(pose, s.goal)
            s.index = s.carrot = 0
            self.say_plan(f"t {t:.1f} s: obstacle on the path, plan {s.replans + 1}")
            return 0.0, 0.0
        gx, gy = path[-1]
        if math.hypot(gx - pose[0], gy - pose[1]) < float(self.p["goal_tolerance"]):
            s.reached = True
            s.events.append(f"t {t:.1f} s: goal reached")
            return 0.0, 0.0
        v, omega = self.follow.drive_to(pose, path[s.carrot], float(self.p["v_max"]), float(self.p["k_turn"]))
        _, v_safe = self.reactive.steer(angles, ranges, float(self.p["v_max"]), float(self.p["d_max"]))
        return limit(min(v, v_safe), omega)

    def mark(self, pose, angles, ranges, range_max) -> None:
        """Echoes up to mark_range that no wall of the map explains go into `seen`; `blocked` follows."""
        near = ranges < float(self.p["mark_range"])
        points = self.follow.scan_points(pose, angles[near], ranges[near], range_max)
        if not len(points):
            return
        rows, cols = self.grid.cells(points)
        new = ~self.known[rows, cols] & ~self.seen[rows, cols]
        if not np.any(new):
            return
        self.seen[rows[new], cols[new]] = True
        self.blocked = self.inflated | self.planner.inflate(self.seen, float(self.p["radius"]), self.grid.resolution)

    def on_path_blocked(self) -> bool:
        """True when a cell of the rest of the path is blocked; blocked cells at its very beginning do not count:
        the robot stands among them and the plan leads it out (Navigator.plan)."""
        out = False
        for c in self.state.plan.cells[self.state.index:]:
            if not self.blocked[c]:
                out = True
            elif out:
                return True
        return False
