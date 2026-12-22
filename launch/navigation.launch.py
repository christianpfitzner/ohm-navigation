"""Simulator in the hall rooms, map, monitor and RViz (ohm_navigation/launching.py).

    ros2 launch ohm_navigation navigation.launch.py
    ros2 launch ohm_navigation navigation.launch.py car:=true                # task 4: the robot is a car
    ros2 launch launch/navigation.launch.py                                  # from the checkout

--show-args lists the arguments.
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
if HERE not in sys.path:
    sys.path.append(HERE)
from ohm_navigation.launching import describe                  # noqa: E402


def generate_launch_description():
    return describe()
