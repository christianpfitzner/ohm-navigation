#!/usr/bin/env python3
"""Lab "Navigation": the node around your code — from the laser scan and the map to a velocity command.

    ros2 launch ohm_navigation navigation.launch.py                              # terminal 1
    ros2 run ohm_navigation nav_node.py --ros-args -p task:=1                    # terminal 2

The node is given; the navigation it runs is yours, in `reactive.py`, `planner.py` and `follow.py` next to this
file (ohm_navigation/navigator.py calls them).

    task 1   reactive: every scan straight to a command (reactive.py); goal_weight > 0 pulls towards the goal
    task 2   plan: Dijkstra on the inflated map from the robot to the goal (planner.py); the robot stands
    task 3   drive: the path by carrot chasing (follow.py), plan again when the laser finds an obstacle on it

The goal is the parameter goal (x, y in the hall); in RViz, "2D Goal Pose" sets a new one. The pose of the
robot is the simulator's true pose (/<robot>/truth): where the robot is is not this lab's question.
Results: /<robot>/cmd_vel, /<robot>/nav/path, /<robot>/nav/cost (the cells Dijkstra closed, coloured by their
cost), /<robot>/nav/inflated (the map the planner uses), /<robot>/nav/markers, /<robot>/nav/info (JSON).
"""
import collections
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))              # student/, also via the installed symlink
for path in (HERE, os.path.dirname(HERE)):                     # your files, then the package next door
    if path not in sys.path:
        sys.path.insert(0, path)

import numpy as np                                            # noqa: E402
import rclpy                                                  # noqa: E402
from geometry_msgs.msg import Point, PoseStamped, Twist       # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path                  # noqa: E402
from rclpy.executors import ExternalShutdownException         # noqa: E402
from rclpy.node import Node                                   # noqa: E402
from rclpy.parameter import Parameter                         # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile            # noqa: E402
from sensor_msgs.msg import LaserScan                         # noqa: E402
from std_msgs.msg import String                               # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray        # noqa: E402

import follow                                                 # noqa: E402
import planner                                                # noqa: E402
import reactive                                               # noqa: E402
from ohm_navigation import grid as gridmod                    # noqa: E402
from ohm_navigation.navigator import PARAMETERS as NAV, Navigator   # noqa: E402

PARAMETERS = dict({
    "robot": "muster",          # topics /<robot>/scan, /<robot>/truth, /<robot>/cmd_vel and /<robot>/nav/...
    "task": 1,                  # 1 reactive, 2 plan, 3 plan and drive
    "goal": [19.75, 13.75],     # m, the goal in the hall: G of the hall rooms
    "animate": 4.0,             # s: Dijkstra's closed cells appear in the order they were closed; 0 = at once
}, **NAV)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class NavNode(Node):

    def __init__(self):
        super().__init__("nav", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.p = {name: self.declare_parameter(name, value).value for name, value in PARAMETERS.items()}
        robot, self.task = self.p["robot"], int(self.p["task"])
        self.pose, self.nav, self.goal = None, None, tuple(float(v) for v in self.p["goal"])
        self.run = time.time()                                   # tells the monitor that this is a new run
        self.poses = collections.deque(maxlen=40)                # (t, pose): the scan takes the pose of its stamp
        self.pending = None                                      # a scan newer than the newest pose
        self.wave, self.wave_start = None, None                   # (order, plan) of the animation
        self.cmd = self.create_publisher(Twist, f"/{robot}/cmd_vel", 10)
        self.pub_path = self.create_publisher(Path, f"/{robot}/nav/path", LATCHED)
        self.pub_cost = self.create_publisher(OccupancyGrid, f"/{robot}/nav/cost", LATCHED)
        self.pub_inflated = self.create_publisher(OccupancyGrid, f"/{robot}/nav/inflated", LATCHED)
        self.pub_markers = self.create_publisher(MarkerArray, f"/{robot}/nav/markers", 1)
        self.pub_info = self.create_publisher(String, f"/{robot}/nav/info", 10)
        self.create_subscription(PoseStamped, f"/{robot}/truth", self.on_pose, 10)
        self.create_subscription(LaserScan, f"/{robot}/scan", self.on_scan, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_timer(0.1, self.animate)
        if self.task == 1:
            self.nav = Navigator(1, gridmod.Grid(np.zeros((1, 1), dtype=bool), 1.0), self.params(), reactive, planner,
                                 follow)
            self.nav.state.goal = self.goal
            pull = f", goal_weight {self.p['goal_weight']} towards {self.goal}" if self.p["goal_weight"] else ""
            self.get_logger().info(f"task 1 reactive: v_max {self.p['v_max']} m/s, d_max {self.p['d_max']} m, "
                                   f"k_turn {self.p['k_turn']}{pull}")
        else:
            self.get_logger().info(f"task {self.task}: waiting for /map, /{robot}/truth and /{robot}/scan; "
                                   f"goal {self.goal}, radius {self.p['radius']} m"
                                   + (", A*" if self.p["astar"] else ""))

    def params(self) -> dict:
        return {name: self.p[name] for name in NAV}

    # ------------------------------------------------------------------ inputs

    def on_map(self, msg: OccupancyGrid) -> None:
        if self.task == 1 or self.nav is not None:
            return
        grid = gridmod.from_message(msg)
        self.nav = Navigator(self.task, grid, self.params(), reactive, planner, follow)
        self.publish_inflated()
        self.get_logger().info(f"map {grid.shape[1]} x {grid.shape[0]} cells of {grid.resolution} m, inflated by "
                               f"{self.p['radius']} m")
        self.try_plan()

    def on_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.pose = (msg.pose.position.x, msg.pose.position.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
        t = stamp(msg)
        if self.poses and t < self.poses[-1][0] - 1.0:
            self.poses.clear()                                   # the simulator was restarted
        self.poses.append((t, self.pose))
        if self.nav is not None and self.task >= 2 and self.nav.state.plan is None:
            self.try_plan()
        if self.pending is not None and t >= stamp(self.pending) - 1e-6:
            scan, self.pending = self.pending, None
            self.on_scan(scan)

    def pose_at(self, t: float):
        """The true pose with the stamp of the scan: the simulator stamps both from one clock, 20 times a second.
        A scan and a pose of another moment put a wall 0.3 m beside itself while the robot turns."""
        if not self.poses:
            return None
        found = min(self.poses, key=lambda entry: abs(entry[0] - t))
        return found[1] if abs(found[0] - t) < 0.026 else None

    def on_goal(self, msg: PoseStamped) -> None:
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(f"new goal ({self.goal[0]:.2f}, {self.goal[1]:.2f}) from RViz")
        if self.nav is None:
            return
        self.nav.state.goal = self.goal
        if self.task >= 2:
            self.nav.state.plan = None
            self.try_plan()

    def try_plan(self) -> None:
        if self.nav is None or self.pose is None:
            return
        plan = self.nav.set_goal(self.pose, self.goal)
        self.log_events()
        self.start_wave(plan)

    def on_scan(self, msg: LaserScan) -> None:
        if self.nav is None or not self.poses:
            return
        t = stamp(msg)
        if self.poses[-1][0] < t - 1e-6:                         # its pose is not here yet
            self.pending = msg
            return
        pose = self.pose_at(t)
        if pose is None:
            return
        n = len(msg.ranges)
        angles = msg.angle_min + msg.angle_increment * np.arange(n)
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        ranges = np.nan_to_num(np.array(msg.ranges, dtype=float), nan=msg.range_max, posinf=msg.range_max)
        ranges = np.minimum(ranges, msg.range_max)
        plan_before, seen_before = self.nav.state.plan, int(np.count_nonzero(self.nav.seen))
        v, omega = self.nav.control(t, pose, angles, ranges, msg.range_max)
        self.cmd.publish(Twist(linear=_vec(v), angular=_vec(0.0, 0.0, omega)))
        if self.nav.state.plan is not plan_before:
            self.start_wave(self.nav.state.plan)
        if int(np.count_nonzero(self.nav.seen)) != seen_before:
            self.publish_inflated()
        self.log_events()
        self.publish_markers(t, angles, ranges)
        s = self.nav.state
        info = {"run": self.run, "t": t, "task": self.task, "goal": s.goal, "reached": s.reached, "replans": s.replans,
                "v": v, "omega": omega}
        if s.plan is not None:
            info.update({"length": s.plan.length, "expanded": s.plan.expanded, "ms": s.plan.ms,
                         "found": bool(s.plan.cells)})
        self.pub_info.publish(String(data=json.dumps(info)))

    def log_events(self) -> None:
        for line in self.nav.state.events:
            self.get_logger().info(line)
        self.nav.state.events.clear()

    # ------------------------------------------------------------------ RViz

    def start_wave(self, plan) -> None:
        """The closed cells in the order Dijkstra closed them: by cost (A*: by cost + h)."""
        rows, cols = np.nonzero(plan.closed)
        key = plan.cost[rows, cols]
        if self.p["astar"]:
            key = key + np.array([planner.distance((r, c), plan.goal, self.nav.grid.resolution)
                                  for r, c in zip(rows, cols)])
        order = np.argsort(key, kind="stable")
        self.wave = (rows[order], cols[order], plan)
        self.wave_start = None
        self.publish_path(None)
        self.animate()

    def animate(self) -> None:
        if self.wave is None:
            return
        rows, cols, plan = self.wave
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.wave_start is None:
            self.wave_start = now
        span = float(self.p["animate"])
        share = 1.0 if span <= 0 else min(1.0, (now - self.wave_start) / span)
        k = int(round(share * len(rows)))
        values = np.zeros(self.nav.grid.shape, dtype=np.int16)
        if len(rows):
            top = max(float(np.max(plan.cost[rows, cols])), 1e-9)
            values[rows[:k], cols[:k]] = 1 + np.round(97 * plan.cost[rows[:k], cols[:k]] / top).astype(np.int16)
        self.pub_cost.publish(self.grid_message(values))
        if share >= 1.0:
            self.publish_path(plan)
            self.wave = None

    def grid_message(self, values) -> OccupancyGrid:
        g = self.nav.grid
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = g.resolution
        msg.info.height, msg.info.width = g.shape
        msg.info.origin.position.x, msg.info.origin.position.y = g.x0, g.y0
        msg.info.origin.orientation.w = 1.0
        msg.data = gridmod.to_message_data(values)
        return msg

    def publish_inflated(self) -> None:
        """99 (cyan) where the planner may not go, 100 (purple) for the walls and what the laser found."""
        values = np.where(self.nav.blocked, 99, 0)
        values[self.nav.grid.occupied | self.nav.seen] = 100
        self.pub_inflated.publish(self.grid_message(values))

    def publish_path(self, plan) -> None:
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in (plan.points if plan is not None else []):
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.pub_path.publish(msg)

    def publish_markers(self, t, angles, ranges) -> None:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()
        goal = marker(0, "goal", Marker.CYLINDER, now, (0.1, 0.8, 0.3, 0.8), (0.3, 0.3, 0.1))
        goal.pose.position.x, goal.pose.position.y = self.goal
        markers.markers.append(goal)
        x, y, phi = self.pose
        s = self.nav.state
        if self.task == 1:                                        # the direction alpha the scan gives
            alpha, _ = reactive.steer(angles, ranges, float(self.p["v_max"]), float(self.p["d_max"]))
            arrow = marker(1, "alpha", Marker.ARROW, now, (0.95, 0.6, 0.1, 1.0), (0.05, 0.1, 0.1))
            arrow.points = [Point(x=x, y=y, z=0.1),
                            Point(x=x + math.cos(phi + alpha), y=y + math.sin(phi + alpha), z=0.1)]
            markers.markers.append(arrow)
        elif self.task == 3 and s.plan is not None and s.plan.cells and not s.reached:
            cx, cy = s.plan.points[s.carrot]
            carrot = marker(1, "carrot", Marker.SPHERE, now, (1.0, 0.45, 0.0, 1.0), (0.15, 0.15, 0.15))
            carrot.pose.position.x, carrot.pose.position.y = cx, cy
            markers.markers.append(carrot)
        self.pub_markers.publish(markers)


def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def marker(ident, ns, kind, stamp, rgba, scale) -> Marker:
    m = Marker()
    m.header.frame_id, m.header.stamp = "map", stamp
    m.ns, m.id, m.type, m.action = ns, ident, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


def _vec(x=0.0, y=0.0, z=0.0):
    from geometry_msgs.msg import Vector3
    return Vector3(x=float(x), y=float(y), z=float(z))


def main() -> None:
    rclpy.init()
    node = NavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
