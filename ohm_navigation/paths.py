"""Paths of this lab and of the simulator (repository ir-mecanum-lab, package mecanum_lab).

The simulator is looked for in this order:

1. the environment variable MECANUM_LAB,
2. a checkout next to this one (../ir-mecanum-lab or ../mecanum-lab); it wins over an install, which may be stale,
3. the installed package.

The files of this lab (config/, rviz/, student/, nodes/) are found from this file: in the checkout, through the
symlinks of `colcon build --symlink-install`, or in share/ohm_navigation of a plain install.
"""
import os
import sys

PACKAGE = "ohm_navigation"
SIBLINGS = ("ir-mecanum-lab", "mecanum-lab")


def lab_root() -> str:
    """The directory with config/, rviz/, student/ and nodes/ of this lab."""
    here = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    if os.path.isdir(os.path.join(here, "config")):
        return here
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(PACKAGE)
    except Exception:
        return here


def _is_simulator(directory: str) -> bool:
    return os.path.isfile(os.path.join(directory, "mecanum_lab", "engine.py")) or \
        os.path.isfile(os.path.join(directory, "launch", "lab.launch.py"))


def simulator_root() -> str:
    """The simulator's checkout or share directory; FileNotFoundError if there is none."""
    given = os.environ.get("MECANUM_LAB", "")
    if given and _is_simulator(given):
        return os.path.abspath(given)
    parent = os.path.dirname(lab_root())
    for name in SIBLINGS:
        if _is_simulator(os.path.join(parent, name)):
            return os.path.join(parent, name)
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("mecanum_lab")
    except Exception:
        pass
    raise FileNotFoundError(
        "simulator not found: set MECANUM_LAB=<checkout of ir-mecanum-lab>, clone it next to this "
        f"repository ({' or '.join(os.path.join(parent, n) for n in SIBLINGS)}), or build it and "
        "source install/setup.bash")


def use_simulator() -> str:
    """Make `import mecanum_lab` import the simulator of simulator_root().

    A checkout goes to the front of sys.path, before an older build in a sourced workspace.
    """
    root = simulator_root()
    if os.path.isfile(os.path.join(root, "mecanum_lab", "engine.py")) and root not in sys.path:
        sys.path.insert(0, root)
    return root


def lab_file(*parts: str) -> str:
    """Absolute path of a file of this lab, e.g. lab_file("config", "rooms.json")."""
    return os.path.join(lab_root(), *parts)
