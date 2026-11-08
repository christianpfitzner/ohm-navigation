"""What `launch/navigation.launch.py` starts: the simulator in the hall `rooms`, the map, the monitor, RViz.

The simulator's own `lab.launch.py` (repository `ir-mecanum-lab`) is included with config/rooms.json (blocked:=true:
config/rooms_blocked.json, the same hall with a pallet in a door) and with its own RViz switched off: this lab brings
an RViz config of its own (`rviz/navigation.rviz`). The map (nodes/map_node.py) publishes the walls on /map, the
monitor (nodes/monitor_node.py) says how the robot drove. The students' node is not started here; they run it
themselves in a second terminal.
"""
import os
import shutil
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, \
    OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from . import paths

ARGS = [
    ("robot", "muster", "robot name"),
    ("blocked", "false", "true: a pallet the map does not know stands in the door of the upper middle room"),
    ("rviz", "auto", "RViz 2 with the lab's view: auto | true | false"),
    ("headless", "false", "without the window (SDL dummy driver)"),
    ("seconds", "", "end after N s of simulation time (empty = until Ctrl-C)"),
]
NODE = "ros2 run ohm_navigation nav_node.py --ros-args -p task:=1"


def rviz_config(robot: str) -> str:
    """Fill the `{robot}` placeholder of the lab's RViz template; returns the generated file."""
    with open(paths.lab_file("rviz", "navigation.rviz"), encoding="utf-8") as handle:
        text = handle.read()
    target = f"/tmp/ohm_navigation_{robot}.rviz"
    with open(target, "w", encoding="utf-8") as handle:
        handle.write(text.replace("{robot}", robot))
    return target


def node_path(name: str) -> str:
    """One of nodes/*.py: from the checkout, or from lib/ of the install (colcon build without --symlink-install)."""
    path = paths.lab_file("nodes", name)
    if not os.path.isfile(path):
        from ament_index_python.packages import get_package_prefix
        path = os.path.join(get_package_prefix(paths.PACKAGE), "lib", paths.PACKAGE, name)
    return path


def given_node(name: str, robot: str, *parameters: str) -> ExecuteProcess:
    """One of nodes/*.py, started with the Python of this launch."""
    command = [sys.executable, node_path(name), "--ros-args", "-p", f"robot:={robot}"]
    for parameter in parameters:
        command += ["-p", parameter]
    return ExecuteProcess(cmd=command, name=name[:-3], output="screen", emulate_tty=True)


def _after_exit(event, _context):
    """The simulator ended (window closed, `seconds:=` reached): map, monitor and RViz end with it."""
    if event.action.name.startswith("mecanum_sim"):
        return [Shutdown(reason="the simulator ended")]
    return None


def _start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)   # noqa: E731
    simulator = paths.simulator_root()
    robot = arg("robot")
    blocked = arg("blocked").lower() in ("true", "1", "yes")
    config = paths.lab_file("config", "rooms_blocked.json" if blocked else "rooms.json")
    forwarded = {"config": config, "robot": robot, "rviz": "false", "truth": "true", "headless": arg("headless")}
    if arg("seconds"):
        forwarded["seconds"] = arg("seconds")
    actions = [LogInfo(msg=f"[navigation] robot '{robot}' in the hall 'rooms'"
                           + (" with a pallet in the door of the upper middle room" if blocked else "")
                           + f" (simulator {simulator}); start your node in a second terminal: {NODE}"),
               IncludeLaunchDescription(
                   PythonLaunchDescriptionSource(os.path.join(simulator, "launch", "lab.launch.py")),
                   launch_arguments=forwarded.items()),
               ExecuteProcess(cmd=[sys.executable, node_path("map_node.py"), "--ros-args",
                                   "-p", f"config:={config}"], name="map_node", output="screen", emulate_tty=True),
               given_node("monitor_node.py", robot),
               RegisterEventHandler(OnProcessExit(on_exit=_after_exit))]
    wanted = arg("rviz").lower()
    if wanted == "true" or (wanted == "auto" and shutil.which("rviz2")):
        actions.append(ExecuteProcess(cmd=["rviz2", "--display-config", rviz_config(robot),
                                           "--ros-args", "-p", "use_sim_time:=true"],
                                      name="rviz2", output="screen"))
    elif wanted == "auto":
        actions.append(LogInfo(msg="[navigation] rviz2 is not installed: sudo apt install ros-$ROS_DISTRO-rviz2"))
    return actions


def describe() -> LaunchDescription:
    return LaunchDescription([DeclareLaunchArgument(name, default_value=default, description=text)
                              for name, default, text in ARGS]
                             + [OpaqueFunction(function=_start)])
