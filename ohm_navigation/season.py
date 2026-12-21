"""Christmas decorations for RViz, in December or with -p xmas:=true.

The tree gets green branches, baubles, lights and a star on the root; the robot a red nose; the goal is a present.
Geometry and colours only; student/nav_node.py builds the markers.
"""
import datetime
import math

import numpy as np

BAUBLES = ((0.85, 0.1, 0.1), (0.95, 0.75, 0.15), (0.8, 0.8, 0.85), (0.2, 0.35, 0.9), (0.75, 0.2, 0.6))
GOLD = (1.0, 0.82, 0.2)
EVERY = 9                       # a bauble on every 9th node
LIGHTS = 5                      # a light on every 5th node


def festive(setting="auto", today: datetime.date = None) -> bool:
    """auto: in December; true / false: always / never."""
    setting = str(setting).strip().lower()
    if setting in ("true", "1", "yes", "on"):
        return True
    if setting in ("false", "0", "no", "off"):
        return False
    return (today or datetime.date.today()).month == 12


def branch_colours(n: int) -> np.ndarray:
    """n x 3, dark green for the first edges to light green for the last."""
    share = np.linspace(0.0, 1.0, max(n, 1))[:n, None]
    return (1 - share) * np.array([0.05, 0.35, 0.12]) + share * np.array([0.35, 0.8, 0.3])


def baubles(nodes: np.ndarray) -> tuple:
    """(points, colours): every EVERY-th node except the root."""
    index = np.arange(EVERY, len(nodes), EVERY)
    colours = np.array([BAUBLES[i % len(BAUBLES)] for i in range(len(index))]).reshape(-1, 3)
    return nodes[index], colours


def lights(nodes: np.ndarray, tick: int) -> tuple:
    """(points, rgba): every LIGHTS-th node, on or off depending on tick."""
    index = np.arange(LIGHTS // 2 + 1, len(nodes), LIGHTS)
    on = np.random.default_rng(tick).random(len(index)) < 0.55
    rgba = np.where(on[:, None], [1.0, 0.95, 0.6, 1.0], [0.4, 0.35, 0.1, 0.4])
    return nodes[index], rgba


def star(centre, radius=0.55, points=5) -> list:
    """Corners of the triangles (TRIANGLE_LIST) of a star with one tip pointing up."""
    cx, cy = centre
    corners = []
    for k in range(2 * points):
        r = radius if k % 2 == 0 else 0.4 * radius
        a = math.pi / 2 + k * math.pi / points
        corners.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    out = []
    for k in range(2 * points):
        out += [(cx, cy), corners[k], corners[(k + 1) % (2 * points)]]
    return out


def nose(pose, ahead=0.27) -> tuple:
    """Point at the front of the robot."""
    x, y, phi = pose
    return x + ahead * math.cos(phi), y + ahead * math.sin(phi)
