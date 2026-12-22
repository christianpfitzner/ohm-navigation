"""Planning and driving without ROS, used by the node, the tests and tools/simulate.py.

    nav = Navigator(task, grid, params, rrt, follow, car)     # rrt, follow, car: the student modules
    nav.vehicle = "car"                                       # the robot is the car of config/rooms_car.json
    nav.set_goal(pose, (gx, gy))
    v, omega = nav.control(t, pose)

    task 1   plan once with the RRT (path rrt) or the car RRT (path car); the robot stands
    task 2   drive, depending on the parameter `path`:
             point                 straight to the goal with drive_to
             sine, square, eight   along a test path (shapes.py) with carrot and drive_to
             rrt                   plan with the RRT, shorten the path, follow it with the carrot
             car                   plan with the car RRT, follow it with the carrot
             When the RRT does not reach the goal, a new tree is grown after RETRY s, at most RETRIES times.

The mecanum robot gets (v, omega) of drive_to within its wheel limit. The car cannot turn on the spot: it drives
at v_max and turns with at most v_max tan(STEER_MAX) / WHEELBASE.
"""
import math
import time
from dataclasses import dataclass, field

import numpy as np

from .grid import Grid, inflate
from .shapes import SHAPES

PARAMETERS = {
    "path": "rrt",              # task 2: point | sine | square | eight | rrt | car; task 1: rrt | car
    "v_max": 0.4,               # m/s
    "k_turn": 1.5,              # 1/s, omega = k_turn * heading error
    "radius": 0.4,              # m, inflation: robot radius 0.21 m (car 0.3 m) plus margin
    "step": 0.5,                # m, RRT: maximum edge length; car RRT: length of an arc
    "goal_bias": 0.05,          # RRT: probability that a sample is the goal
    "iterations": 10000,        # RRT: maximum number of iterations
    "seed": -1,                 # RRT: seed of the random numbers, -1 = random
    "shortcut": True,           # path rrt: shorten the RRT path
    "steer_max": 30.0,          # deg, path car: largest steering angle of the arcs
    "heading_weight": 0.5,      # m/rad, path car: nearest node by distance plus this times the heading error
    "lookahead": 0.5,           # m, task 2: distance of the carrot
    "goal_tolerance": 0.15,     # m, task 2
}
PATHS = ("point",) + tuple(SHAPES) + ("rrt", "car")
SPACING = 0.05                  # m between the points of the path the carrot runs on
RETRY, RETRIES = 2.0, 5         # task 2: s between new trees after a failed RRT, and how many
WHEEL = 0.55                    # m/s: |v| + (lx + ly) |omega| at most, 11 rad/s on a wheel of 0.05 m
LEVER = 0.27                    # m, lx + ly of the mecanum robot
OMEGA_MAX = 1.5                 # rad/s
WHEELBASE = 0.4                 # m, the car of config/rooms_car.json
STEER_MAX = 30.0                # deg, its steering limit: turning radius at least 0.4 / tan(30 deg) = 0.69 m


@dataclass
class Plan:
    start: tuple                # (x, y)
    goal: tuple                 # (x, y), the end of the path
    kind: str                   # point | sine | square | eight | rrt | car
    raw: list                   # path of the RRT or the test path, [] = none
    path: list                  # raw after the shortcut
    dense: list                 # path with a point every SPACING m
    length: float               # m, raw
    short: float                # m, path
    ms: float = 0.0             # run time of the RRT
    tree: object = None         # rrt.Tree or car.Tree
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
    deviation: list = field(default_factory=list)   # distance of the robot to the path, one per command
    tries: list = field(default_factory=list)       # times of the new trees after a failed RRT
    events: list = field(default_factory=list)      # log lines for the node


def limit(v: float, omega: float) -> tuple:
    """(v, omega) of the mecanum robot, scaled down together to the wheel limit and OMEGA_MAX."""
    omega = max(-OMEGA_MAX, min(OMEGA_MAX, omega))
    need = abs(v) + LEVER * abs(omega)
    scale = min(1.0, WHEEL / need) if need > 0 else 1.0
    return v * scale, omega * scale


def car_limit(v_max: float, omega: float) -> tuple:
    """(v, omega) of the car: forward at v_max, |omega| at most v_max tan(STEER_MAX) / WHEELBASE."""
    most = v_max * math.tan(math.radians(STEER_MAX)) / WHEELBASE
    return v_max, max(-most, min(most, omega))


def disc(shape: tuple, cell: tuple, n: int) -> np.ndarray:
    rows, cols = np.ogrid[0:shape[0], 0:shape[1]]
    return (rows - cell[0]) ** 2 + (cols - cell[1]) ** 2 <= n * n


def length(path) -> float:
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))


class Navigator:

    def __init__(self, task: int, grid: Grid, params: dict, rrt, follow, car=None):
        self.task, self.grid = int(task), grid
        self.p = dict(PARAMETERS, **(params or {}))
        self.kind = str(self.p["path"]).lower()
        if self.task == 1 and self.kind != "car":
            self.kind = "rrt"
        if self.kind not in PATHS:
            raise ValueError(f"path {self.kind!r}: one of {', '.join(PATHS)}")
        self.rrt, self.follow, self.car = rrt, follow, car
        self.vehicle = "mecanum"                            # or "car"
        self.state = State()
        seed = int(self.p["seed"])
        self.rng = np.random.default_rng(seed if seed >= 0 else None)
        self.inflated = inflate(grid.occupied, float(self.p["radius"]), grid.resolution)   # not for the centre

    # ------------------------------------------------------------------ plans

    def plan(self, pose: tuple, goal: tuple) -> Plan:
        """RRT from the pose to the goal, then the shortcut; with path car the car RRT, without shortcut."""
        g, p, kind = self.grid, self.p, self.kind
        start, end = (float(pose[0]), float(pose[1])), (float(goal[0]), float(goal[1]))
        s_cell, g_cell = g.cell(*start), g.cell(*end)
        free = ~self.inflated
        if not g.inside(*g_cell) or not free[g_cell]:
            return Plan(start, end, kind, [], [], [], 0.0, 0.0,
                        reason="the goal is in a wall or closer to one than radius")
        if not g.inside(*s_cell):
            return Plan(start, end, kind, [], [], [], 0.0, 0.0, reason="the robot is off the map")
        if not free[s_cell]:                        # robot inside the inflation: free a disc around it
            n = int(math.ceil(float(p["radius"]) / g.resolution)) + 1
            free = free | (disc(g.shape, s_cell, n) & ~g.occupied)
        begin = time.perf_counter()
        step, bias, iterations = float(p["step"]), float(p["goal_bias"]), int(p["iterations"])
        if kind == "car":
            tree = self.car.rrt(free, g, (start[0], start[1], float(pose[2])), end, step, bias, iterations, self.rng,
                                math.radians(float(p["steer_max"])), WHEELBASE, float(p["heading_weight"]))
            raw = [(x, y) for x, y, _ in self.car.path(tree)]
        else:
            tree = self.rrt.rrt(free, g, start, end, step, bias, iterations, self.rng)
            raw = self.rrt.backtrack(tree.nodes, tree.parent, tree.goal)
        ms = (time.perf_counter() - begin) * 1e3
        reason = "" if raw else f"not reached in {tree.iterations} iterations"
        path = raw
        if raw and kind == "rrt" and p["shortcut"]:
            visible = lambda a, b: self.rrt.collision_free(a, b, free, g)       # noqa: E731
            try:
                path = self.follow.shortcut(raw, visible)
            except NotImplementedError:
                if self.task >= 2:
                    raise
        dense = self.follow.resample(path, SPACING)
        return Plan(start, end, kind, raw, path, dense, length(raw), length(path), ms, tree, reason=reason)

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
        return Plan(start, raw[-1], self.kind, raw, raw, dense, length(raw), length(raw))

    def set_goal(self, pose: tuple, goal: tuple) -> Plan:
        s = self.state
        s.goal = (float(goal[0]), float(goal[1])) if goal is not None else None
        s.reached, s.index, s.carrot, s.tries, s.started, s.deviation = False, 0, 0, [], None, []
        s.plan = self.plan(pose, s.goal) if self.kind in ("rrt", "car") else self.test_path(pose, s.goal)
        self.say_plan("plan")
        return s.plan

    def say_plan(self, what: str) -> None:
        p = self.state.plan
        if p.kind == "point":
            text = f"{what}: drive to ({p.goal[0]:.2f}, {p.goal[1]:.2f}), {p.length:.2f} m away"
        elif p.kind not in ("rrt", "car"):
            text = f"{what}: {p.kind}, {p.length:.2f} m"
        else:
            name = "car RRT" if p.kind == "car" else "RRT"
            text = f"{what}: {name} {p.tree.iterations} iterations, {p.nodes} nodes" if p.tree is not None else what
            if p.found:
                text += f", path {p.length:.2f} m ({len(p.raw)} points)"
                if p.path is not p.raw:
                    text += f", shortcut {p.short:.2f} m ({len(p.path)} points)"
                text += f", {p.ms:.0f} ms"
            else:
                text += f": no path ({p.reason})"
        self.state.events.append(text)

    # ------------------------------------------------------------------ driving

    def control(self, t: float, pose: tuple) -> tuple:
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
        s.index, s.carrot = self.follow.carrot(path, pose, float(self.p["lookahead"]), s.index)
        s.deviation.append(self.distance_to_path(pose))
        if s.carrot == len(path) - 1 and self.at_end(pose, path[-1]):
            s.reached = True
            d = np.array(s.deviation)
            s.events.append(f"t {t:.1f} s: end of the path after {t - s.started:.1f} s, distance to the path "
                            f"mean {d.mean():.2f} m, max {d.max():.2f} m")
            return 0.0, 0.0
        v, omega = self.follow.drive_to(pose, path[s.carrot], float(self.p["v_max"]), float(self.p["k_turn"]))
        return self.command(v, omega)

    def to_point(self, t: float, pose: tuple) -> tuple:
        s = self.state
        if self.at_end(pose, s.plan.goal):
            s.reached = True
            s.events.append(f"t {t:.1f} s: point reached after {t - s.started:.1f} s")
            return 0.0, 0.0
        v, omega = self.follow.drive_to(pose, s.plan.goal, float(self.p["v_max"]), float(self.p["k_turn"]))
        return self.command(v, omega)

    def at_end(self, pose: tuple, end: tuple) -> bool:
        """Within goal_tolerance of the end. The car, which cannot turn on the spot, also when it has just passed
        the end: closer than lookahead and the end behind it."""
        dx, dy = end[0] - pose[0], end[1] - pose[1]
        d = math.hypot(dx, dy)
        if d < float(self.p["goal_tolerance"]):
            return True
        return (self.vehicle == "car" and d < float(self.p["lookahead"])
                and dx * math.cos(pose[2]) + dy * math.sin(pose[2]) < 0)

    def command(self, v: float, omega: float) -> tuple:
        return car_limit(float(self.p["v_max"]), omega) if self.vehicle == "car" else limit(v, omega)

    def distance_to_path(self, pose: tuple) -> float:
        """Distance of the robot to the nearest point of the path around the closest index."""
        path = self.state.plan.dense
        near = path[max(0, self.state.index - 10):self.state.index + 40]
        return min(math.hypot(x - pose[0], y - pose[1]) for x, y in near)
