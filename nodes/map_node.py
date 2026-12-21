#!/usr/bin/env python3
"""Publishes the walls of the hall as nav_msgs/OccupancyGrid on /map (100 wall, 0 free), once, transient local.

The round obstacles of the config are not in the map. Started by the launch file.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))

import rclpy                                                  # noqa: E402
from nav_msgs.msg import OccupancyGrid                        # noqa: E402
from rclpy.executors import ExternalShutdownException         # noqa: E402
from rclpy.node import Node                                   # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile            # noqa: E402

from ohm_navigation import grid as gridmod, paths             # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MapNode(Node):

    def __init__(self):
        super().__init__("map")
        config = self.declare_parameter("config", paths.lab_file("config", "rooms.json")).value
        resolution = float(self.declare_parameter("resolution", 0.1).value)
        with open(config, encoding="utf-8") as handle:
            name = json.load(handle)["world"]
        paths.use_simulator()
        from mecanum_lab import worlds
        world = worlds.load_world(name)
        grid = gridmod.from_world(world, resolution)
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.info.resolution = resolution
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.orientation.w = 1.0
        msg.data = gridmod.to_message_data(grid.occupied * 100)
        self.create_publisher(OccupancyGrid, "/map", LATCHED).publish(msg)
        self.get_logger().info(f"/map: hall '{name}', {grid.shape[1]} x {grid.shape[0]} cells of {resolution} m")


def main() -> None:
    rclpy.init()
    node = MapNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
