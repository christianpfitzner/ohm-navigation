"""Lab "Navigation": the simulator in the hall `rooms`, the map, the monitor and RViz.

    ros2 launch ohm_navigation navigation.launch.py
    ros2 launch ohm_navigation navigation.launch.py blocked:=true            # task 3: a pallet in a door
    ros2 run ohm_navigation nav_node.py --ros-args -p task:=1                # second terminal
    ros2 launch launch/navigation.launch.py                                  # from the checkout

`--show-args` lists the arguments; ohm_navigation/launching.py does the work.
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))   # checkout, even via a symlink
if HERE not in sys.path:
    sys.path.append(HERE)
from ohm_navigation.launching import describe                  # noqa: E402


def generate_launch_description():
    return describe()
