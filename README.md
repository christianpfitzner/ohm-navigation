# ohm_navigation

Lab *Navigation* for the simulator [ir-mecanum-lab](https://github.com/christianpfitzner/ir-mecanum-lab): reactive
obstacle avoidance, Dijkstra on an occupancy grid, carrot chasing and replanning around an obstacle the map does not
know. Handout: [docs/navigation.pdf](docs/navigation.pdf), the same text in the [wiki](https://github.com/christianpfitzner/ohm-navigation/wiki).
Questions: [Discussions](https://github.com/christianpfitzner/ohm-navigation/discussions), category *Q&A*.

## Install

Students: fork this repository first and clone your fork instead.

```bash
cd ~/ros2_ws/src
git clone git@github.com:christianpfitzner/ir-mecanum-lab.git
git clone git@github.com:christianpfitzner/ohm-navigation.git
cd ~/ros2_ws
colcon build --symlink-install --packages-select mecanum_lab_interfaces mecanum_lab ohm_navigation
source install/setup.bash
```

## Run

| command | what |
|---|---|
| `ros2 launch ohm_navigation navigation.launch.py` | simulator in the hall `rooms`, map, monitor, RViz |
| `ros2 launch ohm_navigation navigation.launch.py blocked:=true` | the same with a pallet in front of a door (task 3) |
| `ros2 run ohm_navigation nav_node.py --ros-args -p task:=1` | your node: 1 reactive, 2 plan, 3 plan and drive |
| `python3 hint.py 2.2` | the next of three hints for `STUDENT 2.2`; without a block: the hints opened so far |

Your code: `student/reactive.py`, `student/planner.py`, `student/follow.py`. Launch arguments: `blocked:=`, `robot:=`,
`rviz:=`, `headless:=`, `seconds:=`. RViz: *2D Goal Pose* sets a new goal.

## Parameters of the node

| parameter | default | |
|---|---|---|
| `task` | 1 | 1 reactive · 2 plan (the robot stands) · 3 plan and drive |
| `goal` | [19.75, 13.75] | m, the goal in the hall |
| `v_max`, `k_turn` | 0.4, 1.5 | m/s; omega = k_turn · angle |
| `d_max` | 1.0 | m, slower when the free way ahead is shorter |
| `goal_weight` | 0 | task 1: the goal counts like this many free beams ahead |
| `radius` | 0.4 | m, inflation of the walls |
| `lookahead` | 0.3 | m, distance of the carrot |
| `astar` | false | extra task: A* |
| `animate` | 4.0 | s, the closed cells appear in RViz in the order they were closed; 0 = at once |

## Tests

```bash
python3 check.py 2.3                  # one block; 2 a task, nothing all; in the folder ohm_navigation
ros2 run ohm_navigation check.py 2.3  # the same from any folder
```

On GitHub every push runs these checks too: tab *Actions*, the run, its summary (in a fork switch Actions on there once).
