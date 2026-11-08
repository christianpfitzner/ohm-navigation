"""Self check of the student files, one task at a time, without ROS and without the simulator.

    python3 -m pytest test/test_navigation.py -q -k task1
    python3 -m pytest test/test_navigation.py -q -k task2
    python3 -m pytest test/test_navigation.py -q -k task3
    python3 -m pytest test/test_navigation.py -q -k extra
"""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "student"))

import follow                                                 # noqa: E402
import planner                                                # noqa: E402
import reactive                                               # noqa: E402

BEAMS = np.arctan2(np.sin(np.radians(np.arange(360))), np.cos(np.radians(np.arange(360))))   # 0 = ahead, left > 0


def room(rows=12, cols=16, walls=()):
    """An occupancy grid with a border and the given wall cells (row, col)."""
    grid = np.zeros((rows, cols), dtype=bool)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = True
    for cell in walls:
        grid[cell] = True
    return grid


# ------------------------------------------------------------------ task 1

def test_task1_1_weights_as_in_the_script():
    angles = np.radians([0.0, 45.0, -45.0, 90.0, 135.0, 180.0])
    ranges = np.array([0.0, 1.0, 2.0, 0.5, 1.0, 8.0])
    f1, f2 = reactive.weights(angles, ranges)
    assert np.shape(f1) == np.shape(f2) == (6,)
    assert f1 == pytest.approx([1.0, 0.5, 0.5, 0.0, 0.0, 0.0], abs=1e-9), "f1 = (cos 2 phi + 1) / 2, 0 behind"
    assert f2[1] == pytest.approx(0.5) and f2[0] == pytest.approx(1 - 1 / (1 + math.e ** 5))
    assert f2[2] == pytest.approx(1 - 1 / (1 + math.e ** -5)) and f2[5] < 1e-15


def test_task1_2_free_space_ahead_drives_straight_at_full_speed():
    alpha, v = reactive.steer(BEAMS, np.full(360, 8.0), v_max=0.4, d_max=1.0)
    assert alpha == pytest.approx(0.0, abs=1e-6) and v == pytest.approx(0.4)


def test_task1_2_turns_away_from_an_obstacle_on_the_left():
    ranges = np.full(360, 8.0)
    ranges[35:80] = 0.6                                      # beams 35 to 79 deg: something close on the left
    alpha, v = reactive.steer(BEAMS, ranges, v_max=0.4, d_max=1.0)
    assert alpha < -math.radians(5), "alpha points to the free side: negative = right"
    assert v == pytest.approx(0.4), "nothing within 30 deg ahead: full speed"


def test_task1_2_slows_down_in_front_of_a_wall():
    ranges = np.full(360, 8.0)
    ranges[np.abs(BEAMS) <= math.radians(30)] = 0.71            # a wall ahead: d = 0.71 - 0.21 = 0.5 m
    _, v = reactive.steer(BEAMS, ranges, v_max=0.4, d_max=1.0)
    assert v == pytest.approx(0.2), "v = v_max * d / d_max with d = range - ROBOT_RADIUS"
    ranges[0] = 0.1                                          # closer than the robot radius: stand, never back
    _, v = reactive.steer(BEAMS, ranges, v_max=0.4, d_max=1.0)
    assert v == 0.0


def test_task1_2_the_goal_is_one_more_beam():
    ranges = np.full(360, 8.0)
    alpha, _ = reactive.steer(BEAMS, ranges, goal=math.radians(90), goal_weight=0.0)
    assert alpha == pytest.approx(0.0, abs=1e-6), "goal_weight 0: no pull"
    alpha, _ = reactive.steer(BEAMS, ranges, goal=math.radians(90), goal_weight=1e6)
    assert alpha == pytest.approx(math.radians(90), abs=1e-3), "a huge weight: straight to the goal"
    alpha, _ = reactive.steer(BEAMS, ranges, goal=math.radians(-90), goal_weight=30.0)
    assert -math.radians(90) < alpha < -math.radians(5)


# ------------------------------------------------------------------ task 2

def test_task2_1_inflate_grows_a_cell_by_a_disc():
    grid = np.zeros((9, 9), dtype=bool)
    grid[4, 4] = True
    out = planner.inflate(grid, 0.2, 0.1)                    # two cells
    assert out.dtype == bool and grid.sum() == 1, "do not change the input"
    assert out.sum() == 13, "a disc of radius 2 cells: 13 cells"
    assert out[4, 2] and out[4, 6] and out[2, 4] and out[6, 4] and out[3, 3] and not out[2, 2]
    assert planner.inflate(grid, 0.0, 0.1).sum() == 1
    assert planner.inflate(grid, 0.3, 0.1).sum() == 29, "radius 3 cells: 29 cells"


def test_task2_1_inflate_matches_the_practice_of_the_script():
    grid = np.zeros((10, 10), dtype=bool)
    grid[3:6, 3:6] = True
    grid[7, 8] = grid[8, 7] = grid[8, 8] = True
    # a 3 x 3 kernel is the disc of radius sqrt(2) cells
    assert planner.inflate(grid, math.sqrt(2) * 0.5, 0.5).sum() == 40


def test_task2_2_and_2_3_costs_on_an_empty_grid():
    free = ~room(7, 7)
    cost, parent, closed = planner.dijkstra(free, (1, 1), (5, 5), 0.5)
    assert cost[1, 1] == 0.0 and parent[(1, 1)] is None
    assert cost[5, 5] == pytest.approx(4 * math.sqrt(2) * 0.5), "four diagonal steps of 0.5 m"
    assert cost[1, 4] == pytest.approx(1.5) and cost[2, 3] == pytest.approx(0.5 * (1 + math.sqrt(2)))
    assert closed[5, 5] and closed[1, 1] and not closed[0, 0]
    assert parent[(5, 5)] == (4, 4)


def test_task2_2_stops_at_the_goal():
    free = ~room(12, 12)
    cost, _, closed = planner.dijkstra(free, (1, 1), (2, 2), 1.0)
    assert closed[2, 2] and closed.sum() < 10, "the loop ends when the goal is taken out of the queue"
    assert math.isinf(cost[10, 10])


def test_task2_3_goes_round_a_wall():
    walls = [(r, 5) for r in range(1, 9)]                    # a wall from the bottom, open at the top
    free = ~room(11, 11, walls)
    cost, parent, _ = planner.dijkstra(free, (1, 2), (1, 8), 1.0)
    assert cost[1, 8] > 14, "the way leads round the end of the wall"
    assert parent[(1, 8)] in {(2, 8), (2, 7), (1, 7), (2, 9), (1, 9)}


def test_task2_4_backtrack():
    parent = {(0, 0): None, (0, 1): (0, 0), (1, 2): (0, 1), (2, 2): (1, 2), (5, 5): (2, 2)}
    assert planner.backtrack(parent, (0, 0), (2, 2)) == [(0, 0), (0, 1), (1, 2), (2, 2)]
    assert planner.backtrack(parent, (0, 0), (0, 0)) == [(0, 0)]
    assert planner.backtrack(parent, (0, 0), (9, 9)) == []


def test_task2_the_whole_planner():
    walls = [(r, 8) for r in range(1, 10)] + [(r, 4) for r in range(3, 12)]
    free = ~room(13, 13, walls)
    cost, parent, _ = planner.dijkstra(free, (2, 2), (2, 11), 1.0)
    path = planner.backtrack(parent, (2, 2), (2, 11))
    assert path[0] == (2, 2) and path[-1] == (2, 11)
    assert all(free[c] for c in path)
    assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(path, path[1:]))
    assert planner.path_length(path, 1.0) == pytest.approx(cost[2, 11])
    unreachable = ~room(9, 9, [(r, 4) for r in range(9)])
    _, parent, closed = planner.dijkstra(unreachable, (2, 2), (2, 6), 1.0)
    assert planner.backtrack(parent, (2, 2), (2, 6)) == [] and closed.sum() == 21


# ------------------------------------------------------------------ task 3

def test_task3_1_drive_to_a_point_ahead():
    v, omega = follow.drive_to((1.0, 1.0, 0.0), (2.0, 1.0), v_max=0.4, k_turn=1.5)
    assert v == pytest.approx(0.4) and omega == pytest.approx(0.0, abs=1e-12)


def test_task3_1_turns_towards_the_point():
    v, omega = follow.drive_to((0.0, 0.0, 0.0), (1.0, 1.0), v_max=0.4, k_turn=1.5)
    assert omega == pytest.approx(1.5 * math.pi / 4) and v == pytest.approx(0.4 * math.cos(math.pi / 4))
    v, omega = follow.drive_to((0.0, 0.0, math.radians(170)), (1.0, -0.2), v_max=0.4, k_turn=1.0)
    assert v == 0.0, "behind the robot: turn on the spot, do not drive backwards"
    assert omega == pytest.approx(math.radians(178.69), abs=1e-3), "the short way round: wrap the angle"


def test_task3_2_scan_points_in_the_hall():
    angles = np.radians([0.0, 90.0, 180.0, -90.0])
    ranges = np.array([1.0, 2.0, 8.0, 0.5])                  # the third beam has no echo
    points = follow.scan_points((3.0, 4.0, math.radians(90)), angles, ranges, 8.0)
    assert np.shape(points) == (3, 2)
    assert points == pytest.approx(np.array([[3.0, 5.0], [1.0, 4.0], [3.5, 4.0]]), abs=1e-9)


# ------------------------------------------------------------------ extra task

def test_extra_Z1_distance_is_euclidean():
    assert planner.distance((0, 0), (3, 4), 0.1) == pytest.approx(0.5)
    assert planner.distance((7, 2), (7, 2), 0.1) == 0.0


def test_extra_Z1_astar_closes_fewer_cells_and_finds_as_short_a_path():
    free = ~room(40, 60, [(r, 30) for r in range(5, 40)])
    start, goal = (20, 3), (20, 56)
    cost_d, parent_d, closed_d = planner.dijkstra(free, start, goal, 0.1)
    cost_a, parent_a, closed_a = planner.dijkstra(free, start, goal, 0.1,
                                                  h=lambda c: planner.distance(c, goal, 0.1))
    assert cost_a[goal] == pytest.approx(cost_d[goal])
    assert closed_a.sum() < 0.7 * closed_d.sum()
