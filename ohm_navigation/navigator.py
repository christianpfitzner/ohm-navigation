"""Planning and driving without ROS, used by the node, the tests and tools/simulate.py.

    nav = Navigator(task, grid, params, rrt, follow)          # rrt, follow: the student modules
    nav.set_goal(pose, (gx, gy))
    v, omega = nav.control(t, pose, angles, ranges, range_max)

    task 1   plan once with the RRT; the robot stands
    task 2   drive, depending on the parameter `path`:
             point                 straight to the goal with drive_to
             sine, square, eight   along a test path (shapes.py) with carrot and drive_to
             rrt                   plan with the RRT, shorten the path, follow it with the carrot; plan again when
                                   the scan finds an obstacle on the path, grow a new tree when the RRT failed
"""
import math
import time
from dataclasses import dataclass, field

import numpy as np

from .grid import Grid, inflate
from .shapes import SHAPES

PARAMETERS = {
    "path": "rrt",              # task 2: point | sine | square | eight | rrt
    "v_max": 0.4,               # m/s
    "k_turn": 1.5,              # 1/s, omega = k_turn * heading error
    "radius": 0.4,              # m, inflation: robot radius 0.21 m plus margin
    "step": 0.5,                # m, RRT: maximum edge length
    "goal_bias": 0.05,          # RRT: probability that a sample is the goal
    "iterations": 10000,        # RRT: maximum number of iterations
    "seed": -1,                 # RRT: seed of the random numbers, -1 = random
    "shortcut": True,           # task 2: shorten the RRT path
    "lookahead": 0.5,           # m, task 2: distance of the carrot
    "goal_tolerance": 0.15,     # m, task 2
    "mark_range": 4.0,          # m, task 2: echoes up to this range go into the map
}
PATHS = ("point",) + tuple(SHAPES) + ("rrt",)
SPACING = 0.05                  # m between the points of the path the carrot runs on
RETRY, RETRIES = 2.0, 5         # task 2: s between new trees after a failed RRT, and how many
WHEEL = 0.55                    # m/s: |v| + (lx + ly) |omega| at most, 11 rad/s on a wheel of 0.05 m
LEVER = 0.27                    # m, lx + ly of the mecanum robot
OMEGA_MAX = 1.5                 # rad/s


@dataclass
class Plan:
    start: tuple                # (x, y)
    goal: tuple                 # (x, y), the end of the path
    kind: str                   # point | sine | square | eight | rrt
    raw: list                   # path of the RRT or the test path, [] = none
    path: list                  # raw after the shortcut
    dense: list                 # path with a point every SPACING m
    cells: list                 # (row, col) of each point of dense
    length: float               # m, raw
    short: float                # m, path
    ms: float = 0.0             # run time of the RRT
    tree: object = None         # rrt.Tree
    reason: str = ""            # why there is no path

    @property
    def found(self) -> bool:
        return bool(self.raw)

    @property
    def nodes(self) -> int:
        return len(self.tree.nodes) if self.tree is not None else 0


@dataclass
class State:
    goal: tuple = None          # (x, y)
    plan: Plan = None
    index: int = 0              # closest point of plan.dense
    carrot: int = 0
    reached: bool = False
    started: float = None       # s, time of the first command for this plan
    replans: int = 0
    deviation: list = field(default_factory=list)   # distance of the robot to the path, one per scan
    tries: list = field(default_factory=list)       # times of the new trees after a failed RRT
    events: list = field(default_factory=list)      # log lines for the node


def limit(v: float, omega: float) -> tuple:
    """(v, omega) scaled down together to the wheel limit and OMEGA_MAX."""
    omega = max(-OMEGA_MAX, min(OMEGA_MAX, omega))
    need = abs(v) + LEVER * abs(omega)
    scale = min(1.0, WHEEL / need) if need > 0 else 1.0
    return v * scale, omega * scale


def disc(shape: tuple, cell: tuple, n: int) -> np.ndarray:
    rows, cols = np.ogrid[0:shape[0], 0:shape[1]]
    return (rows - cell[0]) ** 2 + (cols - cell[1]) ** 2 <= n * n


def scan_points(pose, angles, ranges, range_max) -> np.ndarray:
    """Echoes of a scan as N x 2 points (x, y) in the map; beams without echo are dropped."""
    x, y, phi = pose
    hit = ranges < range_max
    r, a = ranges[hit], angles[hit]
    return np.column_stack((x + r * np.cos(phi + a), y + r * np.sin(phi + a)))


def length(path) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


class Navigator:

    def __init__(self, task: int, grid: Grid, params: dict, rrt, follow):
        self.task, self.grid = int(task), grid
        self.p = dict(PARAMETERS, **(params or {}))
        self.kind = "rrt" if self.task == 1 else str(self.p["path"]).lower()
        if self.kind not in PATHS:
            raise ValueError(f"path {self.kind!r}: one of {', '.join(PATHS)}")
        self.rrt, self.follow = rrt, follow
        self.state = State()
        seed = int(self.p["seed"])
        self.rng = np.random.default_rng(seed if seed >= 0 else None)
        self.seen = np.zeros(grid.shape, dtype=bool)        # cells the scan found occupied that the map does not have
        self.inflated = inflate(grid.occupied, float(self.p["radius"]), grid.resolution)
        self.blocked = self.inflated.copy()
        self.known = inflate(grid.occupied, 1.5 * grid.resolution, grid.resolution)   # echoes here are map walls

    # ------------------------------------------------------------------ plans

    def plan(self, pose: tuple, goal: tuple) -> Plan:
        """RRT from the pose to the goal, then the shortcut."""
        g = self.grid
        start, end = (float(pose[0]), float(pose[1])), (float(goal[0]), float(goal[1]))
        s_cell, g_cell = g.cell(*start), g.cell(*end)
        free = ~self.blocked
        if not g.inside(*g_cell) or not free[g_cell]:
            return Plan(start, end, "rrt", [], [], [], [], 0.0, 0.0,
                        reason="the goal is in a wall or closer to one than radius")
        if not g.inside(*s_cell):
            return Plan(start, end, "rrt", [], [], [], [], 0.0, 0.0, reason="the robot is off the map")
        if not free[s_cell]:                        # robot inside the inflation: free a disc around it
            n = int(math.ceil(float(self.p["radius"]) / g.resolution)) + 1
            free = free | (disc(g.shape, s_cell, n) & ~g.occupied & ~self.seen)
        begin = time.perf_counter()
        tree = self.rrt.rrt(free, g, start, end, float(self.p["step"]), float(self.p["goal_bias"]),
                            int(self.p["iterations"]), self.rng)
        raw = self.rrt.backtrack(tree.nodes, tree.parent, tree.goal)
        ms = (time.perf_counter() - begin) * 1e3
        reason = "" if raw else f"not reached in {tree.iterations} iterations"
        path = raw
        if raw and self.p["shortcut"]:
            visible = lambda a, b: self.rrt.collision_free(a, b, free, g)       # noqa: E731
            try:
                path = self.follow.shortcut(raw, visible)
            except NotImplementedError:
                if self.task >= 2:
                    raise
        dense = self.follow.resample(path, SPACING)
        return Plan(start, end, "rrt", raw, path, dense, [g.cell(x, y) for x, y in dense], length(raw), length(path),
                    ms, tree, reason=reason)

    def test_path(self, pose: tuple, goal: tuple) -> Plan:
        """Straight line to the goal (point), or a test path of shapes.py with the robot's position in front."""
        start = (float(pose[0]), float(pose[1]))
        if self.kind == "point":
            raw = [start, (float(goal[0]), float(goal[1]))]
        else:
            raw = SHAPES[self.kind]()
            if math.dist(start, raw[0]) > 0.1:
                raw = [start] + raw
        dense = self.follow.resample(raw, SPACING)
        return Plan(start, raw[-1], self.kind, raw, raw, dense, [self.grid.cell(x, y) for x, y in dense],
                    length(raw), length(raw))

    def set_goal(self, pose: tuple, goal: tuple) -> Plan:
        s = self.state
        s.goal = (float(goal[0]), float(goal[1])) if goal is not None else None
        s.reached, s.index, s.carrot, s.tries, s.started, s.deviation = False, 0, 0, [], None, []
        s.plan = self.plan(pose, s.goal) if self.kind == "rrt" else self.test_path(pose, s.goal)
        self.say_plan("plan")
        return s.plan

    def say_plan(self, what: str) -> None:
        p = self.state.plan
        if p.kind == "point":
            text = f"{what}: drive to ({p.goal[0]:.2f}, {p.goal[1]:.2f}), {p.length:.2f} m away"
        elif p.kind != "rrt":
            text = f"{what}: {p.kind}, {p.length:.2f} m"
        else:
            text = f"{what}: RRT {p.tree.iterations} iterations, {p.nodes} nodes" if p.tree is not None else what
            if p.found:
                text += f", path {p.length:.2f} m ({len(p.raw)} points)"
                if p.path is not p.raw:
                    text += f", shortcut {p.short:.2f} m ({len(p.path)} points)"
                text += f", {p.ms:.0f} ms"
            else:
                text += f": no path ({p.reason})"
        self.state.events.append(text)

    # ------------------------------------------------------------------ driving

    def control(self, t: float, pose: tuple, angles, ranges, range_max: float) -> tuple:
        s = self.state
        if self.task == 1 or s.plan is None or s.reached:
            return 0.0, 0.0
        if s.started is None:
            s.started = t
        if s.plan.kind == "point":
            return self.to_point(t, pose)
        if not s.plan.found:
            failed = s.plan.tree is not None and s.plan.tree.goal < 0
            if failed and len(s.tries) < RETRIES and (not s.tries or t - s.tries[-1] >= RETRY):
                s.tries.append(t)
                s.plan = self.plan(pose, s.goal)
                s.index = s.carrot = 0
                self.say_plan(f"t {t:.1f} s: new tree {len(s.tries)} of {RETRIES}")
            return 0.0, 0.0
        path = s.plan.dense
        if s.plan.kind == "rrt":
            self.mark(pose, angles, ranges, range_max)
        s.index, s.carrot = self.follow.carrot(path, pose, float(self.p["lookahead"]), s.index)
        s.deviation.append(self.distance_to_path(pose))
        if s.plan.kind == "rrt" and self.on_path_blocked():
            s.replans += 1
            s.plan = self.plan(pose, s.goal)
            s.index = s.carrot = 0
            self.say_plan(f"t {t:.1f} s: obstacle on the path, plan {s.replans + 1}")
            return 0.0, 0.0
        gx, gy = path[-1]
        if s.carrot == len(path) - 1 and math.hypot(gx - pose[0], gy - pose[1]) < float(self.p["goal_tolerance"]):
            s.reached = True
            d = np.array(s.deviation)
            s.events.append(f"t {t:.1f} s: end of the path after {t - s.started:.1f} s, distance to the path "
                            f"mean {d.mean():.2f} m, max {d.max():.2f} m")
            return 0.0, 0.0
        v, omega = self.follow.drive_to(pose, path[s.carrot], float(self.p["v_max"]), float(self.p["k_turn"]))
        return limit(v, omega)

    def to_point(self, t: float, pose: tuple) -> tuple:
        s = self.state
        gx, gy = s.plan.goal
        if math.hypot(gx - pose[0], gy - pose[1]) < float(self.p["goal_tolerance"]):
            s.reached = True
            s.events.append(f"t {t:.1f} s: point reached after {t - s.started:.1f} s")
            return 0.0, 0.0
        v, omega = self.follow.drive_to(pose, (gx, gy), float(self.p["v_max"]), float(self.p["k_turn"]))
        return limit(v, omega)

    def distance_to_path(self, pose: tuple) -> float:
        """Distance of the robot to the nearest point of the path around the closest index."""
        path = self.state.plan.dense
        near = path[max(0, self.state.index - 10):self.state.index + 40]
        return min(math.hypot(x - pose[0], y - pose[1]) for x, y in near)

    def mark(self, pose, angles, ranges, range_max) -> None:
        """Echoes up to mark_range that are not map walls go into `seen`, and `blocked` is updated."""
        near = ranges < float(self.p["mark_range"])
        points = scan_points(pose, angles[near], ranges[near], range_max)
        if not len(points):
            return
        rows, cols = self.grid.cells(points)
        new = ~self.known[rows, cols] & ~self.seen[rows, cols]
        if not np.any(new):
            return
        self.seen[rows[new], cols[new]] = True
        self.blocked = self.inflated | inflate(self.seen, float(self.p["radius"]), self.grid.resolution)

    def on_path_blocked(self) -> bool:
        """True if a cell of the rest of the path is blocked. Blocked cells at its start do not count: the robot
        is in them, and the plan leads out."""
        out = False
        for c in self.state.plan.cells[self.state.index:]:
            if not self.blocked[c]:
                out = True
            elif out:
                return True
        return False
