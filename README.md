# ohm_navigation

Lab *Navigation* for the simulator [ir-mecanum-lab](https://github.com/christianpfitzner/ir-mecanum-lab): a
Rapidly-exploring Random Tree (RRT) on an occupancy grid, a controller that drives to a point and follows test
paths and the RRT path with carrot chasing, tuning of the RRT parameters, and an RRT for a car with Ackermann
steering that grows the tree with arcs the car can drive. Handout: [docs/navigation.pdf](docs/navigation.pdf),
also in the [wiki](https://github.com/christianpfitzner/ohm-navigation/wiki).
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
| `ros2 launch ohm_navigation navigation.launch.py car:=true` | the same with the robot as a car with Ackermann steering (task 4) |
| `ros2 run ohm_navigation nav_node.py --ros-args -p task:=1` | your node: plan with the RRT, the robot stands |
| `ros2 run ohm_navigation nav_node.py --ros-args -p task:=2 -p path:=point` | drive to a point (also `sine`, `square`, `eight`, `rrt`, `car`) |
| `ros2 param set /nav step 1.0` | change a parameter while the node runs; it plans or starts the path again |
| `python3 hint.py 1.4` | next of three hints for `STUDENT 1.4`; without an argument: the hints opened so far |

Your code: `student/rrt.py`, `student/follow.py` and `student/car.py`. Launch arguments: `car:=`, `robot:=`,
`rviz:=`, `headless:=`, `seconds:=`. In RViz, *2D Goal Pose* sets a new goal or point.

## Parameters of the node

| parameter | default | |
|---|---|---|
| `task` | 1 | 1 plan, the robot stands; 2 drive |
| `path` | rrt | task 2: `point`, `sine`, `square`, `eight`, `rrt` or `car`; task 1: `rrt` or `car` |
| `point` | [6.5, 11.5] | m, target of `path:=point` |
| `goal` | [19.75, 13.75] | m, goal of the RRT |
| `step` | 0.5 | m, RRT: maximum edge length; car RRT: length of an arc |
| `goal_bias` | 0.05 | RRT: probability that a sample is the goal |
| `iterations` | 10000 | RRT: maximum number of iterations |
| `seed` | -1 | RRT: -1 a new tree every time; 0, 1, 2, ... a repeatable tree |
| `radius` | 0.4 | m, inflation of the walls |
| `shortcut` | true | `path:=rrt`: shorten the path before driving it |
| `steer_max` | 30.0 | deg, `path:=car`: largest steering angle of the arcs |
| `heading_weight` | 0.5 | m/rad, `path:=car`: the nearest node is the one with the smallest distance plus this times its heading error |
| `lookahead` | 0.5 | m, task 2: distance of the carrot |
| `v_max`, `k_turn` | 0.4, 1.5 | m/s; omega = k_turn · heading error |
| `animate` | 4.0 | s, duration of the tree animation in RViz; 0 = no animation |
| `xmas` | auto | `true`, `false`, or `auto` (December only) |

## Tests

```bash
python3 check.py 1.4                  # one block; "1" for a task, no argument for all; in the repository folder
ros2 run ohm_navigation check.py 1.4  # the same from any folder
```

GitHub runs the same checks on every push (tab *Actions*; in a fork, enable Actions once).
