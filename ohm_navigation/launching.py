"""What launch/navigation.launch.py starts: the simulator in the hall rooms, the map, the monitor and RViz.

The simulator's lab.launch.py is included with config/rooms.json (car:=true: config/rooms_car.json and the robot as
a car with Ackermann steering) and without its own RViz; RViz uses rviz/navigation.rviz. The students' node is
started in a second terminal.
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
    ("car", "false", "true: the robot is a car with Ackermann steering, turning radius 0.69 m (task 4)"),
    ("rviz", "auto", "RViz 2 with the lab's view: auto | true | false"),
    ("headless", "false", "without the window (SDL dummy driver)"),
    ("seconds", "", "end after N s of simulation time (empty = until Ctrl-C)"),
]
NODE = "ros2 run ohm_navigation nav_node.py --ros-args -p task:=1"


def rviz_config(robot: str) -> str:
    """Writes the RViz config with {robot} replaced; returns its path."""
    with open(paths.lab_file("rviz", "navigation.rviz"), encoding="utf-8") as handle:
        text = handle.read()
    target = f"/tmp/ohm_navigation_{robot}.rviz"
    with open(target, "w", encoding="utf-8") as handle:
        handle.write(text.replace("{robot}", robot))
    return target


def node_path(name: str) -> str:
    """Path of nodes/<name>: in the checkout, else in lib/ of the install."""
    path = paths.lab_file("nodes", name)
    if not os.path.isfile(path):
        from ament_index_python.packages import get_package_prefix
        path = os.path.join(get_package_prefix(paths.PACKAGE), "lib", paths.PACKAGE, name)
    return path


def given_node(name: str, robot: str, *parameters: str) -> ExecuteProcess:
    """Process of nodes/<name>."""
    command = [sys.executable, node_path(name), "--ros-args", "-p", f"robot:={robot}"]
    for parameter in parameters:
        command += ["-p", parameter]
    return ExecuteProcess(cmd=command, name=name[:-3], output="screen", emulate_tty=True)


def _after_exit(event, _context):
    """When the simulator ends, everything else ends too."""
    if event.action.name.startswith("mecanum_sim"):
        return [Shutdown(reason="the simulator ended")]
    return None


def _start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)   # noqa: E731
    simulator = paths.simulator_root()
    robot = arg("robot")
    car = arg("car").lower() in ("true", "1", "yes")
    config = paths.lab_file("config", "rooms_car.json" if car else "rooms.json")
    forwarded = {"config": config, "robot": robot, "rviz": "false", "truth": "true", "headless": arg("headless")}
    if car:
        forwarded["variant"] = "steering"
    if arg("seconds"):
        forwarded["seconds"] = arg("seconds")
    actions = [LogInfo(msg=f"[navigation] robot '{robot}' in the hall 'rooms'"
                           + (" as a car with Ackermann steering" if car else "")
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
