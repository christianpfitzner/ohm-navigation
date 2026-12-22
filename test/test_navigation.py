"""Tests of the STUDENT blocks, without ROS and without the simulator.

    python3 check.py 1.4     one block (its tests are named test_task1_4_...)
    python3 check.py 1       one task
"""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "student"))

import car                                                    # noqa: E402
import follow                                                 # noqa: E402
import rrt                                                    # noqa: E402
from ohm_navigation import shapes                             # noqa: E402
from ohm_navigation.grid import Grid                          # noqa: E402

def room(rows=20, cols=30, walls=(), resolution=0.1):
    """(grid, free) of a room with a border and the given wall cells (row, col)."""
    occupied = np.zeros((rows, cols), dtype=bool)
    occupied[0, :] = occupied[-1, :] = occupied[:, 0] = occupied[:, -1] = True
    for cell in walls:
        occupied[cell] = True
    return Grid(occupied, resolution), ~occupied


def wall_with_gap(rows=30, cols=40, col=20, gap=(20, 26)):
    """A room with a wall at column col, open between the rows gap[0] and gap[1]."""
    return room(rows, cols, [(r, col) for r in range(rows) if not gap[0] <= r < gap[1]])


def edges_of(tree):
    return [(tree.nodes[tree.parent[i]], tree.nodes[i]) for i in range(1, len(tree.nodes))]


# ------------------------------------------------------------------ task 1

def test_task1_1_sample_is_uniform_in_the_bounds():
    rng = np.random.default_rng(7)
    points = np.array([rrt.sample(rng, (1.0, 2.0, 5.0, 4.0), (9.0, 9.0), 0.0) for _ in range(4000)])
    assert points.shape == (4000, 2), "a point is (x, y)"
    assert np.all((points[:, 0] >= 1.0) & (points[:, 0] < 5.0)), "x in [x_min, x_max)"
    assert np.all((points[:, 1] >= 2.0) & (points[:, 1] < 4.0)), "y in [y_min, y_max)"
    assert points[:, 0].mean() == pytest.approx(3.0, abs=0.1) and points[:, 1].mean() == pytest.approx(3.0, abs=0.1)
    assert abs(np.corrcoef(points[:, 0], points[:, 1])[0, 1]) < 0.1, "x and y need one random number each"


def test_task1_1_sample_takes_the_goal_with_goal_bias():
    rng = np.random.default_rng(8)
    assert all(tuple(rrt.sample(rng, (0, 0, 10, 10), (3.0, 4.0), 1.0)) == (3.0, 4.0) for _ in range(20))
    hits = sum(tuple(rrt.sample(rng, (0, 0, 10, 10), (3.0, 4.0), 0.3)) == (3.0, 4.0) for _ in range(3000))
    assert hits / 3000 == pytest.approx(0.3, abs=0.04), "the goal with the probability goal_bias"


def test_task1_2_nearest_node():
    nodes = np.array([[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [-1.0, 3.0]])
    assert rrt.nearest(nodes, (1.9, 0.3)) == 1
    assert rrt.nearest(nodes, (-0.6, 2.0)) == 3
    assert rrt.nearest(nodes, (5.0, 5.0)) == 2
    assert rrt.nearest(nodes[:1], (5.0, 5.0)) == 0
    assert isinstance(rrt.nearest(nodes, (0.1, 0.1)), (int, np.integer)), "return the index, not the distance"


def test_task1_2_nearest_is_fast_enough():
    rng = np.random.default_rng(3)
    nodes = rng.uniform(0, 20, (5000, 2))
    start = __import__("time").perf_counter()
    for _ in range(200):
        rrt.nearest(nodes, (10.0, 10.0))
    ms = (__import__("time").perf_counter() - start) * 1e3 / 200
    assert ms < 5.0, f"{ms:.1f} ms for 5000 nodes: use numpy on the whole array, no Python loop"


def test_task1_3_steer_takes_one_step():
    q = rrt.steer((1.0, 1.0), (4.0, 5.0), 0.5)
    assert q == pytest.approx((1.3, 1.4)), "0.5 m towards the point: (1, 1) + 0.5 * (3, 4) / 5"
    assert math.dist((1.0, 1.0), q) == pytest.approx(0.5)


def test_task1_3_steer_stops_at_a_close_point():
    assert rrt.steer((1.0, 1.0), (1.2, 0.9), 0.5) == pytest.approx((1.2, 0.9)), "closer than step: return the point"
    assert rrt.steer((1.0, 1.0), (1.0, 1.0), 0.5) == pytest.approx((1.0, 1.0)), "d = 0: no division by zero"
    assert rrt.steer((0.0, 0.0), (0.0, -3.0), 1.0) == pytest.approx((0.0, -1.0))


def test_task1_4_collision_free_lines():
    grid, free = room(20, 30, [(r, 15) for r in range(0, 12)])      # wall at x = 1.5 m, up to y = 1.2 m
    assert rrt.collision_free((0.5, 0.5), (1.2, 0.8), free, grid), "a line in the free room"
    assert not rrt.collision_free((0.5, 0.5), (2.5, 0.5), free, grid), "through the wall"
    assert rrt.collision_free((0.5, 1.5), (2.5, 1.5), free, grid), "above the end of the wall"
    assert not rrt.collision_free((0.5, 0.5), (0.5, 0.05), free, grid), "the end point in the border"
    assert rrt.collision_free((0.5, 0.5), (0.5, 0.5), free, grid), "a line of length 0 on a free cell"


def test_task1_4_collision_free_checks_every_cell():
    grid, free = room(20, 30, [(10, 10)])                             # one wall cell at x, y = 1.0..1.1
    assert not rrt.collision_free((0.3, 1.05), (1.9, 1.05), free, grid), "a single wall cell on the line"
    assert not rrt.collision_free((0.55, 0.55), (1.55, 1.55), free, grid), "the cell on the diagonal"
    assert not rrt.collision_free((1.5, 1.5), (5.0, 1.5), free, grid), "off the map is not free"
    assert rrt.collision_free((0.3, 1.25), (1.9, 1.25), free, grid)


def test_task1_5_the_tree_reaches_the_goal_in_an_empty_room():
    grid, free = room(30, 40)
    tree = rrt.rrt(free, grid, (0.5, 0.5), (3.5, 2.5), step=0.3, goal_bias=0.1, iterations=3000,
                   rng=np.random.default_rng(1))
    assert tree.goal >= 0, "the goal joins the tree"
    assert tuple(tree.nodes[tree.goal]) == pytest.approx((3.5, 2.5)) and tree.goal == len(tree.nodes) - 1
    assert tuple(tree.nodes[0]) == pytest.approx((0.5, 0.5)) and tree.parent[0] == -1
    assert len(tree.nodes) <= tree.iterations + 2
    assert all(0 <= tree.parent[i] < i for i in range(1, len(tree.nodes))), "a parent is added before its child"
    assert all(math.dist(a, b) <= 0.3 + 1e-9 for a, b in edges_of(tree)), "no edge longer than step"
    assert len(set(tree.parent[1:].tolist())) > 0.4 * len(tree.nodes) or len(tree.nodes) < 15, \
        "the parent of q_new is i_near, not the last node"


def test_task1_5_the_tree_stays_out_of_the_walls():
    grid, free = wall_with_gap()
    tree = rrt.rrt(free, grid, (0.5, 0.5), (3.5, 0.5), step=0.4, goal_bias=0.05, iterations=6000,
                   rng=np.random.default_rng(2))
    assert tree.goal >= 0, "the goal is behind the wall, reachable through the gap"
    assert all(rrt.collision_free(a, b, free, grid) for a, b in edges_of(tree))


def test_task1_5_no_goal_no_path():
    grid, free = room(20, 30, [(r, 15) for r in range(20)])          # wall without gap
    tree = rrt.rrt(free, grid, (0.5, 0.5), (2.5, 0.5), step=0.5, goal_bias=0.1, iterations=300,
                   rng=np.random.default_rng(3))
    assert tree.goal == -1 and tree.iterations == 300
    assert np.all(tree.nodes[:, 0] < 1.5), "no node behind the wall"


def test_task1_6_backtrack():
    nodes = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [2.0, 0.0], [2.0, 1.0]])
    parent = np.array([-1, 0, 1, 1, 2])
    assert rrt.backtrack(nodes, parent, 4) == [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0)]
    assert rrt.backtrack(nodes, parent, 3) == [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    assert rrt.backtrack(nodes, parent, 0) == [(0.0, 0.0)]
    assert rrt.backtrack(nodes, parent, -1) == []


def test_task1_the_whole_rrt():
    grid, free = wall_with_gap()
    for seed in (4, 5, 6):
        tree = rrt.rrt(free, grid, (0.5, 0.5), (3.5, 2.5), step=0.5, goal_bias=0.05, iterations=6000,
                       rng=np.random.default_rng(seed))
        path = rrt.backtrack(tree.nodes, tree.parent, tree.goal)
        assert path[0] == pytest.approx((0.5, 0.5)) and path[-1] == pytest.approx((3.5, 2.5))
        assert all(rrt.collision_free(a, b, free, grid) for a, b in zip(path, path[1:]))
        assert all(math.dist(a, b) <= 0.5 + 1e-9 for a, b in zip(path, path[1:]))
        crossings = [a[1] + (2.05 - a[0]) * (b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(path, path[1:])
                     if (a[0] - 2.05) * (b[0] - 2.05) < 0]
        assert crossings and all(2.0 <= y <= 2.6 for y in crossings), "the path goes through the gap"


# ------------------------------------------------------------------ task 2

def test_task2_1_drive_to_a_point_ahead():
    v, omega = follow.drive_to((1.0, 1.0, 0.0), (2.0, 1.0), v_max=0.4, k_turn=1.5)
    assert v == pytest.approx(0.4) and omega == pytest.approx(0.0, abs=1e-12)


def test_task2_1_turns_towards_the_point():
    v, omega = follow.drive_to((0.0, 0.0, 0.0), (1.0, 1.0), v_max=0.4, k_turn=1.5)
    assert omega == pytest.approx(1.5 * math.pi / 4) and v == pytest.approx(0.4 * math.cos(math.pi / 4))
    v, omega = follow.drive_to((0.0, 0.0, math.radians(170)), (1.0, -0.2), v_max=0.4, k_turn=1.0)
    assert v == 0.0, "target behind the robot: v = 0"
    assert omega == pytest.approx(math.radians(178.69), abs=1e-3), "wrap the angle"


def test_task2_2_carrot_ahead_of_the_robot():
    path = [(0.05 * k, 0.0) for k in range(101)]                       # 5 m along x, every 5 cm
    closest, carrot = follow.carrot(path, (1.0, 0.4, 0.0), 0.5, 15)
    assert closest == 20, "the point closest to the robot"
    assert carrot == 26, "distance from the robot, not from the closest point (that gives 30)"
    closest, carrot = follow.carrot(path, (4.9, 0.0, 0.0), 0.5, 90)
    assert closest == 98 and carrot == 100, "near the end: the last point"


def test_task2_2_carrot_only_looks_ahead_in_the_window():
    out = [(0.05 * k, 0.0) for k in range(60)]                          # 3 m along x
    back = [(3.0, 0.05 * k) for k in range(1, 11)] + [(3.0 - 0.05 * k, 0.5) for k in range(1, 60)]   # and back
    path = out + back
    closest, _ = follow.carrot(path, (0.5, 0.4, 0.0), 0.3, 0)
    assert closest == 10, "only search the window: the way back is nearer but later"
    closest, _ = follow.carrot(path, (0.5, 0.0, 0.0), 0.3, 12)
    assert closest == 12, "never before index"


def test_task2_3_shortcut_drops_what_it_can_see_past():
    path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0)]
    assert follow.shortcut(path, lambda a, b: True) == [(0.0, 0.0), (2.0, 2.0)], "all visible: start and goal"
    near = lambda a, b: math.dist(a, b) <= 1.0 + 1e-9                    # noqa: E731
    assert follow.shortcut(path, near) == path, "only neighbours visible: path unchanged"
    assert follow.shortcut(path[:2], near) == path[:2]


def test_task2_3_shortcut_looks_from_the_end_backwards():
    path = [(0.0, 0.0), (1.0, 0.5), (2.0, 0.0), (3.0, 0.5), (4.0, 0.0)]
    sees = {(0, 1), (0, 3), (1, 2), (2, 3), (3, 4), (1, 3), (2, 4)}      # 0 sees 3 but not 2
    visible = lambda a, b: (path.index(a), path.index(b)) in sees      # noqa: E731
    assert follow.shortcut(path, visible) == [path[0], path[3], path[4]], \
        "search j from the end of the path backwards"


def test_task2_3_shortcut_keeps_the_corner_of_a_wall():
    # wall at x = 1.5 up to y = 1.5
    def visible(a, b):
        if (a[0] - 1.5) * (b[0] - 1.5) >= 0:
            return True
        t = (1.5 - a[0]) / (b[0] - a[0])
        return a[1] + t * (b[1] - a[1]) > 1.5
    path = [(1.0, 0.0), (1.0, 1.0), (1.0, 2.0), (1.5, 2.0), (2.0, 2.0), (2.0, 1.0), (2.0, 0.0)]
    short = follow.shortcut(path, visible)
    assert short[0] == path[0] and short[-1] == path[-1]
    assert all(p in path for p in short) and [path.index(p) for p in short] == sorted(path.index(p) for p in short)
    assert short == [(1.0, 0.0), (1.5, 2.0), (2.0, 0.0)], "from each point the farthest visible point"


def test_task2_follows_the_square_with_a_simple_robot_model():
    path = follow.resample(shapes.square(), 0.05)
    x, y, phi, index, worst = path[0][0], path[0][1], 0.0, 0, 0.0
    for _ in range(1200):                                              # 60 s in steps of 0.05 s
        index, ahead = follow.carrot(path, (x, y, phi), 0.5, index)
        if ahead == len(path) - 1 and math.dist((x, y), path[-1]) < 0.15:
            break
        v, omega = follow.drive_to((x, y, phi), path[ahead], 0.4, 1.5)
        omega = max(-1.5, min(1.5, omega))
        x, y, phi = x + 0.05 * v * math.cos(phi), y + 0.05 * v * math.sin(phi), phi + 0.05 * omega
        worst = max(worst, min(math.dist((x, y), p) for p in path))
    else:
        pytest.fail(f"the end of the square is not reached; the robot is at ({x:.2f}, {y:.2f}), index {index}")
    assert index > len(path) - 20 and worst < 0.25


def test_task2_the_path_after_the_shortcut():
    grid, free = wall_with_gap()
    tree = rrt.rrt(free, grid, (0.5, 0.5), (3.5, 0.5), 0.4, 0.05, 6000, np.random.default_rng(9))
    path = rrt.backtrack(tree.nodes, tree.parent, tree.goal)
    short = follow.shortcut(path, lambda a, b: rrt.collision_free(a, b, free, grid))
    assert 3 <= len(short) < len(path), "around the wall: at least one corner"
    assert rrt.path_length(short) < rrt.path_length(path)
    assert all(rrt.collision_free(a, b, free, grid) for a, b in zip(short, short[1:]))


# ------------------------------------------------------------------ task 4

def same(a, b):
    return np.allclose(np.array(a, dtype=float), np.array(b, dtype=float))


def test_task4_1_arc_straight_ahead():
    poses = car.arc((1.0, 2.0, 0.0), 0.0, 0.5, 0.4)
    assert len(poses) == 10, "n = ceil(0.5 m / DS) steps, one pose after each"
    assert all(len(q) == 3 for q in poses), "a pose is (x, y, phi)"
    assert same(poses[0], (1.05, 2.0, 0.0)), "the start is not in the list"
    assert same(poses[-1], (1.5, 2.0, 0.0))
    assert len(car.arc((0.0, 0.0, 0.0), 0.2, 0.12, 0.4)) == 3, "0.12 m: three steps of 0.04 m"


def test_task4_1_arc_turns_with_the_steering_angle():
    wheelbase, delta = 0.4, math.radians(30)
    radius = wheelbase / math.tan(delta)
    quarter = math.pi / 2 * radius
    x, y, phi = car.arc((0.0, 0.0, 0.0), delta, quarter, wheelbase)[-1]
    assert phi == pytest.approx(math.pi / 2), "after a quarter circle the car faces +y"
    assert (x, y) == pytest.approx((radius, radius), abs=0.04), "a circle of radius wheelbase / tan(delta)"
    x, y, phi = car.arc((0.0, 0.0, 0.0), -delta, quarter, wheelbase)[-1]
    assert y == pytest.approx(-radius, abs=0.04) and phi == pytest.approx(-math.pi / 2), "delta < 0 turns right"


def test_task4_1_arc_moves_before_it_turns():
    ds, delta = 0.05, math.radians(30)
    first, second = car.arc((0.0, 0.0, 0.0), delta, 0.5, 0.4)[:2]
    turn = ds * math.tan(delta) / 0.4
    assert same(first, (ds, 0.0, turn)), "x and y with the old phi, then phi"
    assert same(second, (ds + ds * math.cos(turn), ds * math.sin(turn), 2 * turn))


def test_task4_2_steer_takes_the_arc_that_ends_closest():
    q, step, steer_max, wheelbase = (1.0, 1.0, 1.0), 0.5, 0.5, 0.4
    for delta in np.linspace(-steer_max, steer_max, car.ANGLES):
        arc = car.arc(q, delta, step, wheelbase)
        assert same(car.steer(q, arc[-1][:2], step, steer_max, wheelbase), arc), \
            f"the point is the end of the arc with delta {delta:.2f}"


def test_task4_2_steer_returns_the_whole_arc():
    q = (0.0, 0.0, 0.0)
    out = car.steer(q, (0.5, 3.0), 0.5, math.radians(30), 0.4)
    assert isinstance(out, list) and len(out) == 10, "the arc, not only its end"
    assert same(out, car.arc(q, math.radians(30), 0.5, 0.4)), "a point far to the left: full lock left"
    assert same(car.steer(q, (4.0, 0.0), 0.5, math.radians(30), 0.4), car.arc(q, 0.0, 0.5, 0.4)), "straight ahead"


def test_task4_the_car_tree_turns_no_tighter_than_the_car():
    grid, free = room(40, 60)
    start, goal = (1.5, 1.0, 0.0), (1.5, 3.0)                            # behind the car: it has to turn
    tree = car.rrt(free, grid, start, goal, 0.5, 0.1, 5000, np.random.default_rng(3))
    poses = car.path(tree)
    assert tree.goal >= 0 and math.dist(poses[-1][:2], goal) <= car.GOAL_RADIUS
    assert same(poses[0], start)
    curvature = max(abs(b[2] - a[2]) / math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:]))
    assert curvature <= math.tan(math.radians(30)) / 0.4 + 1e-9
    assert all(rrt.collision_free(a, b, free, grid) for a, b in zip(poses, poses[1:]))
