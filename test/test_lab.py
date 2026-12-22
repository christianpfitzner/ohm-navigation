"""Tests of the given parts of the lab: configs, map, node, test paths, the car, decorations.

    python3 -m pytest test -q          (the launch test needs ROS 2 sourced; some tests need the solution)
"""
import json
import math
import os
import shutil
import subprocess
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from ohm_navigation import grid as gridmod, navigator, paths, shapes   # noqa: E402

GOAL = (19.75, 13.75)                                          # G of the hall, default goal of the node
START = (5.25, 13.75)                                          # spawn in config/rooms.json


def config(name):
    with open(paths.lab_file("config", name), encoding="utf-8") as handle:
        return json.load(handle)


def world(name):
    paths.use_simulator()
    from mecanum_lab import worlds
    from mecanum_lab.types import load_config
    cfg = load_config(paths.lab_file("config", name))
    return worlds.apply_config(worlds.load_world(cfg["world"], cfg=cfg), cfg)


def test_the_car_config_is_the_hall_with_the_car_of_the_navigator():
    plain, car = config("rooms.json"), config("rooms_car.json")
    assert plain["world"] == "rooms" and plain["debug_truth"] is True and plain["tf"] == {"map_to_odom": "truth"}
    steering = car.pop("steering")
    assert {k: v for k, v in car.items() if k != "_comment"} == {k: v for k, v in plain.items() if k != "_comment"}
    assert steering["wheel_base"] == navigator.WHEELBASE and steering["steer_max_deg"] == navigator.STEER_MAX
    assert steering["footprint_r"] + 0.1 <= navigator.PARAMETERS["radius"], "the inflation covers the car"
    assert steering["v_max"] >= navigator.PARAMETERS["v_max"]


def test_the_car_of_the_simulator_is_small():
    paths.use_simulator()
    from mecanum_lab import steering
    from mecanum_lab.types import load_config
    g = steering.make_geometry(load_config(paths.lab_file("config", "rooms_car.json"))["steering"], "steering")
    assert g.r_min == pytest.approx(navigator.WHEELBASE / math.tan(math.radians(navigator.STEER_MAX)))
    assert g.r_min == pytest.approx(0.69, abs=0.005) and g.footprint_r == 0.3


def test_the_goal_of_the_node_is_g_of_the_hall():
    w = world("rooms.json")
    assert (w.goal.x, w.goal.y) == pytest.approx(GOAL)
    with open(os.path.join(ROOT, "student", "nav_node.py"), encoding="utf-8") as handle:
        assert f'"goal": [{GOAL[0]}, {GOAL[1]}]' in handle.read()


def test_the_map_has_the_walls():
    grid = gridmod.from_world(world("rooms.json"), 0.1)
    assert grid.shape == (160, 220)
    assert grid.occupied[grid.cell(0.2, 5.0)] and not grid.occupied[grid.cell(5.25, 13.75)]


def test_the_grid_comes_back_from_the_message():
    grid = gridmod.from_world(world("rooms.json"), 0.1)
    msg = NS(info=NS(resolution=np.float32(0.1), width=grid.shape[1], height=grid.shape[0],
                     origin=NS(position=NS(x=0.0, y=0.0))),
             data=gridmod.to_message_data(grid.occupied * 100))
    back = gridmod.from_message(msg)
    assert back.resolution == 0.1, "float32 0.1 must be rounded, or the inflation loses a ring"
    assert np.array_equal(back.occupied, grid.occupied)


def test_the_twist_stays_below_the_wheel_limit():
    for v, omega in ((0.4, 1.5), (0.4, -3.0), (0.0, 1.5), (0.1, 0.0)):
        a, b = navigator.limit(v, omega)
        assert abs(a) + navigator.LEVER * abs(b) <= navigator.WHEEL + 1e-12
        assert abs(b) <= navigator.OMEGA_MAX and (a == 0 or b == 0 or a / b == pytest.approx(v / max(-1.5, min(1.5, omega))))


def test_the_car_drives_on_and_turns_no_tighter_than_it_can():
    most = 0.4 * math.tan(math.radians(navigator.STEER_MAX)) / navigator.WHEELBASE
    assert navigator.car_limit(0.4, 3.0) == pytest.approx((0.4, most))
    assert navigator.car_limit(0.4, -0.1) == pytest.approx((0.4, -0.1))
    assert 0.4 / most == pytest.approx(0.69, abs=0.005), "radius v / omega at full lock"


def solution_or_skip():
    sys.path.insert(0, os.path.join(ROOT, "student"))
    import car
    import follow
    import rrt
    try:
        rrt.backtrack(np.zeros((1, 2)), np.array([-1]), 0)
        rrt.steer((0.0, 0.0), (1.0, 0.0), 0.5)
        follow.shortcut([(0, 0), (1, 0), (2, 0)], lambda a, b: True)
        follow.drive_to((0.0, 0.0, 0.0), (1.0, 0.0))
        follow.carrot([(0.0, 0.0), (1.0, 0.0)], (0.0, 0.0, 0.0), 0.5, 0)
        car.steer((0.0, 0.0, 0.0), (1.0, 0.0), 0.5, 0.5, 0.4)
    except NotImplementedError:
        pytest.skip("the student blocks are not written yet")


def hall_grid():
    return gridmod.from_world(world("rooms.json"), 0.1)


def test_task2_drives_to_the_goal_in_the_engine():
    solution_or_skip()
    import simulate
    out = simulate.run(2, 200.0, False, {"seed": 1}, quiet=True)
    assert out["t_goal"] is not None, out["log"][-3:]
    assert out["contacts"] == 0 and out["nearest"] > 0.3


def test_task4_the_car_drives_its_own_path_and_not_the_rrt_path():
    solution_or_skip()
    import simulate
    own = simulate.run(2, 200.0, True, {"path": "car", "seed": 1}, quiet=True)
    assert own["t_goal"] is not None and own["contacts"] == 0, own["log"][-3:]
    assert own["deviation"][1] < 0.15
    straight = simulate.run(2, 200.0, True, {"path": "rrt", "seed": 1}, quiet=True)
    assert straight["contacts"] > 0 and straight["deviation"][1] > 0.3, "the car cannot drive the corners"


def test_car_rrt_parameters_of_task4_change_what_the_handout_says():
    solution_or_skip()
    import car
    grid = hall_grid()
    free = ~gridmod.inflate(grid.occupied, 0.4, 0.1)

    def found(**change):
        p = dict(heading_weight=0.5, steer_max=math.radians(30))
        p.update(change)
        trees = [car.rrt(free, grid, START + (0.0,), GOAL, 0.5, 0.05, 10000, np.random.default_rng(seed),
                         p["steer_max"], navigator.WHEELBASE, p["heading_weight"]) for seed in (1, 2, 3)]
        return [t.goal >= 0 for t in trees], trees
    default, trees = found()
    assert default == [True, True, False], "seed 3 needs a few more than 10000 iterations"
    assert (trees[0].iterations, len(trees[0].nodes)) == (4410, 709), "the numbers of the checkpoint"
    assert sum(found(heading_weight=0.0)[0]) < sum(default), "the nearest node in x and y often faces away"


@pytest.mark.parametrize("name", list(shapes.SHAPES))
def test_task2_follows_the_test_paths_in_the_engine(name):
    solution_or_skip()
    import simulate
    out = simulate.run(2, 60.0, False, {"path": name}, quiet=True)
    assert out["t_goal"] is not None and out["contacts"] == 0, out["log"][-3:]
    assert out["deviation"][1] < 0.2


def test_task2_drives_to_a_point_and_into_the_wall_behind_another():
    solution_or_skip()
    import simulate
    out = simulate.run(2, 20.0, False, {"path": "point"}, goal=(6.5, 11.5), quiet=True)
    assert out["t_goal"] is not None and out["t_goal"] < 10.0 and out["contacts"] == 0
    out = simulate.run(2, 20.0, False, {"path": "point"}, goal=(11.0, 14.5), quiet=True)
    assert out["t_goal"] is None and out["contacts"] > 0, "without a plan the robot drives into the wall"


def test_the_test_paths_start_at_the_spawn_and_stay_free():
    sys.path.insert(0, os.path.join(ROOT, "student"))
    import follow
    grid = hall_grid()
    free = ~gridmod.inflate(grid.occupied, navigator.PARAMETERS["radius"], 0.1)
    for name, make in shapes.SHAPES.items():
        points = make()
        assert points[0] == pytest.approx(START), name
        assert all(free[grid.cell(x, y)] for x, y in follow.resample(points, 0.05)), name
    with pytest.raises(ValueError):
        navigator.Navigator(2, grid, {"path": "circle"}, None, None)


def test_the_rrt_finds_the_goal_of_the_hall_with_the_defaults():
    solution_or_skip()
    import rrt
    grid = hall_grid()
    free = ~gridmod.inflate(grid.occupied, navigator.PARAMETERS["radius"], 0.1)
    p = navigator.PARAMETERS
    for seed in range(1, 9):
        tree = rrt.rrt(free, grid, START, GOAL, p["step"], p["goal_bias"], p["iterations"], np.random.default_rng(seed))
        assert tree.goal >= 0 and tree.iterations < 0.6 * p["iterations"], (seed, tree.iterations)


def test_rrt_parameters_of_task3_change_what_the_handout_says():
    solution_or_skip()
    import rrt
    grid = hall_grid()
    free = ~gridmod.inflate(grid.occupied, 0.4, 0.1)

    def runs(step=0.5, goal_bias=0.05, iterations=10000):
        return [rrt.rrt(free, grid, START, GOAL, step, goal_bias, iterations, np.random.default_rng(seed))
                for seed in (1, 2, 3)]
    small, large = runs(step=0.2), runs(step=1.0)
    assert min(t.iterations for t in small) > max(t.iterations for t in large)
    assert all(t.goal < 0 for t in runs(goal_bias=1.0)), "goal_bias 1: the tree gets stuck at the first wall"
    assert all(t.goal < 0 for t in runs(iterations=2000))
    wide = ~gridmod.inflate(grid.occupied, 0.5, 0.1)
    assert not wide[grid.cell(7.75, 13.0)], "radius 0.5 m closes the 1 m opening"


def test_december_decorates_the_tree():
    import datetime
    from ohm_navigation import season
    assert season.festive("auto", datetime.date(2026, 12, 21)) and not season.festive("auto", datetime.date(2026, 11, 30))
    assert season.festive("true", datetime.date(2026, 7, 1)) and not season.festive("false", datetime.date(2026, 12, 24))
    nodes = np.random.default_rng(1).uniform(0, 10, (100, 2))
    points, colours = season.baubles(nodes)
    assert len(points) == len(colours) == 11 and not np.any(np.all(points == nodes[0], axis=1))
    triangles = season.star((1.0, 2.0), 0.5)
    assert len(triangles) == 30 and max(y for _, y in triangles) == pytest.approx(2.5)
    a, b = season.lights(nodes, 1)[1], season.lights(nodes, 2)[1]
    assert a.shape == (20, 4) and not np.array_equal(a, b)
    assert season.nose((1.0, 1.0, math.pi / 2)) == pytest.approx((1.0, 1.27))


def test_launch_file_has_its_arguments():
    if not shutil.which("ros2"):
        pytest.skip("ROS 2 is not sourced")
    out = subprocess.run(["ros2", "launch", os.path.join(ROOT, "launch", "navigation.launch.py"), "--show-args"],
                         capture_output=True, text=True, timeout=60).stdout
    for name in ("robot", "car", "rviz", "headless", "seconds"):
        assert f"'{name}'" in out


def test_the_nodes_are_executable():
    for rel in ("student/nav_node.py", "nodes/map_node.py", "nodes/monitor_node.py"):
        path = os.path.join(ROOT, rel)
        assert os.access(path, os.X_OK), rel
        with open(path, encoding="utf-8") as handle:
            assert handle.readline().startswith("#!/usr/bin/env python3"), rel


def test_the_inflated_map_leaves_the_doors_open():
    grid = hall_grid()
    free = ~gridmod.inflate(grid.occupied, navigator.PARAMETERS["radius"], 0.1)
    for x, y in ((7.75, 13.0), (11.0, 8.75), (3.25, 8.75), (18.25, 8.75)):   # opening, two doors, goal room door
        assert free[grid.cell(x, y)], (x, y)
    assert math.isclose(navigator.PARAMETERS["radius"], 0.4)
    assert not free[grid.cell(7.75, 12.8)], "0.2 m of the 1 m opening stay free"


def test_check_finds_the_lab_and_lists_every_block(capsys):
    import importlib.util
    spec = importlib.util.spec_from_file_location("check", os.path.join(ROOT, "check.py"))
    check = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(check)
    assert check.find_root() == ROOT
    assert check.main([]) == 0
    out = capsys.readouterr().out
    for block in ("1.1", "1.2", "1.3", "1.4", "1.5", "1.6", "2.1", "2.2", "2.3", "4.1", "4.2", "task 1", "task 2",
                  "task 4"):
        assert f"\n{block} " in out, block


def test_task2_grows_a_new_tree_when_the_rrt_failed():
    solution_or_skip()
    import follow
    import rrt
    nav = navigator.Navigator(2, hall_grid(), {"seed": 1, "iterations": 300}, rrt, follow)
    plan = nav.set_goal((START[0], START[1], 0.0), GOAL)
    assert not plan.found
    for t in np.arange(0.0, 20.0, 0.05):
        assert nav.control(t, (START[0], START[1], 0.0)) == (0.0, 0.0)
    assert len(nav.state.tries) == navigator.RETRIES and nav.state.tries[1] - nav.state.tries[0] >= navigator.RETRY
    assert sum("new tree" in e for e in nav.state.events) == navigator.RETRIES
