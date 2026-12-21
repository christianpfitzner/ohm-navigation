#!/usr/bin/env python3
"""Prints how the robot drives. Started by the launch file.

A run starts with each start of nav_node.py and, in task 2, with each new goal or parameter change (the field
`run` of /<robot>/nav/info). Every `period` s one line:

    driven     length of the true path since the start of the run, m
    nearest    shortest range of any scan since the start of the run, m
    contacts   contacts with walls or obstacles (/sim/robots)
    goal       distance to the goal or point, m (not for the test paths)

At the end of the path: time, length driven and length of the path (after the shortcut).
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class MonitorNode(Node):

    def __init__(self):
        super().__init__("monitor", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.robot = self.declare_parameter("robot", "muster").value
        self.period = float(self.declare_parameter("period", 5.0).value)
        self.pose, self.contacts, self.info, self.heard = None, 0, None, -1e9
        self.run = None
        self.create_subscription(PoseStamped, f"/{self.robot}/truth", self.on_truth, 50)
        self.create_subscription(LaserScan, f"/{self.robot}/scan", self.on_scan, 10)
        self.create_subscription(String, "/sim/robots", self.on_robots, 10)
        self.create_subscription(String, f"/{self.robot}/nav/info", self.on_info, 10)
        self.create_timer(self.period, self.report)
        self.get_logger().info(f"watching /{self.robot}/truth, /{self.robot}/scan and /sim/robots; "
                               f"start your node: ros2 run ohm_navigation nav_node.py --ros-args -p task:=1")

    def on_truth(self, msg: PoseStamped) -> None:
        x, y = msg.pose.position.x, msg.pose.position.y
        if self.run is not None and self.pose is not None:
            self.run["driven"] += math.hypot(x - self.pose[0], y - self.pose[1])
        self.pose = (x, y)

    def on_scan(self, msg: LaserScan) -> None:
        if self.run is not None and msg.ranges:
            self.run["nearest"] = min(self.run["nearest"], min(msg.ranges))

    def on_robots(self, msg: String) -> None:
        for robot in json.loads(msg.data):
            if robot.get("name") == self.robot:
                self.contacts = int(robot.get("contacts", 0))

    def on_info(self, msg: String) -> None:
        info = json.loads(msg.data)
        now = time.monotonic()
        if self.run is None or info.get("run") != self.run["id"] or info["t"] < self.run["t0"]:
            self.run = {"id": info.get("run"), "t0": info["t"], "driven": 0.0, "nearest": math.inf,
                        "contacts": self.contacts,
                        "reached": False, "task": info["task"]}
            path = f", path {info['path']}" if info["task"] == 2 and info.get("path") else ""
            self.get_logger().info(f"new run: task {info['task']}{path}")
        self.heard, self.info = now, info
        if info.get("reached") and not self.run["reached"]:
            self.run["reached"] = True
            ho = "Ho ho ho, the present is delivered! " if info.get("xmas") else ""
            self.get_logger().info(
                f"{ho}GOAL after {info['t'] - self.run['t0']:.1f} s: driven {self.run['driven']:.2f} m, path "
                f"{info.get('length', 0.0):.2f} m, {info.get('replans', 0)} new plans, nearest echo "
                f"{self.run['nearest']:.2f} m, contacts {self.contacts - self.run['contacts']}")

    def report(self) -> None:
        if self.run is None or self.info is None or self.run["reached"] or time.monotonic() - self.heard > 2.0:
            return
        line = (f"t {self.info['t'] - self.run['t0']:6.1f} s | driven {self.run['driven']:6.2f} m | nearest echo "
                f"{self.run['nearest']:4.2f} m | contacts {self.contacts - self.run['contacts']}")
        if self.pose is not None and self.info.get("goal"):
            gx, gy = self.info["goal"]
            line += f" | goal {math.hypot(gx - self.pose[0], gy - self.pose[1]):5.2f} m"
        self.get_logger().info(line)


def main() -> None:
    rclpy.init()
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
