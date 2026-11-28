"""Tests of the lab repository: the configs fit the hall of the simulator next door, the given tools work.

    python3 -m pytest test -q          (the launch test needs ROS 2 sourced; the drives need the solution)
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
from ohm_navigation import grid as gridmod, navigator, paths   # noqa: E402

GOAL = (19.75, 13.75)                                          # G of the hall rooms, the node's default goal


def config(name):
    with open(paths.lab_file("config", name), encoding="utf-8") as handle:
        return json.load(handle)


def world(name):
    paths.use_simulator()
    from mecanum_lab import worlds
    from mecanum_lab.types import load_config
    cfg = load_config(paths.lab_file("config", name))
    return worlds.apply_config(worlds.load_world(cfg["world"], cfg=cfg), cfg)


def test_both_configs_are_the_same_hall_but_for_the_pallet():
    plain, blocked = config("rooms.json"), config("rooms_blocked.json")
    assert plain["world"] == "rooms" and plain["debug_truth"] is True and plain["tf"] == {"map_to_odom": "truth"}
    assert len(blocked["obstacles"]["circles"]) == 1
    blocked.pop("obstacles")
    assert {k: v for k, v in blocked.items() if k != "_comment"} == {k: v for k, v in plain.items() if k != "_comment"}


def test_the_goal_of_the_node_is_g_of_the_hall():
    w = world("rooms.json")
    assert (w.goal.x, w.goal.y) == pytest.approx(GOAL)
    with open(os.path.join(ROOT, "student", "nav_node.py"), encoding="utf-8") as handle:
        assert f'"goal": [{GOAL[0]}, {GOAL[1]}]' in handle.read()


def test_the_map_has_the_walls_and_not_the_pallet():
    w = world("rooms_blocked.json")
    grid = gridmod.from_world(w, 0.1)
    assert grid.shape == (160, 220)
    assert grid.occupied[grid.cell(0.2, 5.0)] and not grid.occupied[grid.cell(5.25, 13.75)]
    pallet = w.circles[0]
    assert not grid.occupied[grid.cell(pallet.x, pallet.y)]
    assert gridmod.from_world(w, 0.1, circles=True).occupied[grid.cell(pallet.x, pallet.y)]


def test_the_grid_comes_back_from_the_message():
    grid = gridmod.from_world(world("rooms.json"), 0.1)
    msg = NS(info=NS(resolution=np.float32(0.1), width=grid.shape[1], height=grid.shape[0],
                     origin=NS(position=NS(x=0.0, y=0.0))),
             data=gridmod.to_message_data(grid.occupied * 100))
    back = gridmod.from_message(msg)
    assert back.resolution == 0.1, "a float32 0.1 is 0.10000000149: rounded, or the inflation loses a ring"
    assert np.array_equal(back.occupied, grid.occupied)


def test_the_twist_stays_below_the_wheel_limit():
    for v, omega in ((0.4, 1.5), (0.4, -3.0), (0.0, 1.5), (0.1, 0.0)):
        a, b = navigator.limit(v, omega)
        assert abs(a) + navigator.LEVER * abs(b) <= navigator.WHEEL + 1e-12
        assert abs(b) <= navigator.OMEGA_MAX and (a == 0 or b == 0 or a / b == pytest.approx(v / max(-1.5, min(1.5, omega))))


def solution_or_skip():
    sys.path.insert(0, os.path.join(ROOT, "student"))
    import planner
    try:
        planner.backtrack({(0, 0): None}, (0, 0), (0, 0))
        planner.inflate(np.zeros((3, 3), dtype=bool), 0.1, 0.1)
    except NotImplementedError:
        pytest.skip("the student blocks are not written yet")


@pytest.mark.parametrize("blocked", [False, True])
def test_task3_drives_to_the_goal_in_the_engine(blocked):
    solution_or_skip()
    import simulate
    out = simulate.run(3, 160.0, blocked, quiet=True)
    assert out["t_goal"] is not None, out["log"][-3:]
    assert out["contacts"] == 0 and out["nearest"] > 0.3
    assert (out["replans"] > 3) == blocked


def test_launch_file_has_its_arguments():
    if not shutil.which("ros2"):
        pytest.skip("ROS 2 is not sourced")
    out = subprocess.run(["ros2", "launch", os.path.join(ROOT, "launch", "navigation.launch.py"), "--show-args"],
                         capture_output=True, text=True, timeout=60).stdout
    for name in ("robot", "blocked", "rviz", "headless", "seconds"):
        assert f"'{name}'" in out


def test_the_nodes_are_executable():
    for rel in ("student/nav_node.py", "nodes/map_node.py", "nodes/monitor_node.py"):
        path = os.path.join(ROOT, rel)
        assert os.access(path, os.X_OK), rel
        with open(path, encoding="utf-8") as handle:
            assert handle.readline().startswith("#!/usr/bin/env python3"), rel


def test_the_inflated_map_leaves_the_doors_open():
    solution_or_skip()
    import planner
    grid = gridmod.from_world(world("rooms.json"), 0.1)
    free = ~planner.inflate(grid.occupied, navigator.PARAMETERS["radius"], 0.1)
    for x, y in ((7.75, 13.0), (11.0, 8.75), (3.25, 8.75), (18.25, 8.75)):   # opening, two doors, the goal's door
        assert free[grid.cell(x, y)], (x, y)
    assert math.isclose(navigator.PARAMETERS["radius"], 0.4)


def test_check_finds_the_lab_and_lists_every_block(capsys):
    import importlib.util
    spec = importlib.util.spec_from_file_location("check", os.path.join(ROOT, "check.py"))
    check = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(check)
    assert check.find_root() == ROOT
    assert check.main([]) == 0
    out = capsys.readouterr().out
    for block in ("1.1", "1.2", "2.1", "2.2", "2.3", "2.4", "3.1", "3.2", "Z.1", "task 2"):
        assert f"\n{block} " in out, block
