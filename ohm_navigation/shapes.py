"""Test paths for task 2.2, in the free part of the upper left room right of the short wall.

Each path starts at the spawn of the robot. The node puts the robot's position in front if it is elsewhere.
"""
import math

START = (5.25, 13.75)


def sine(x0=START[0], y0=START[1], length=4.0, amplitude=0.9, n=80):
    """One period of a sine, downwards (-y) from (x0, y0)."""
    return [(x0 + amplitude * math.sin(2 * math.pi * k / n), y0 - length * k / n) for k in range(n + 1)]


def square(x0=START[0], y0=START[1], side=2.5):
    """A square, clockwise. (x0, y0) is on the upper edge, 0.75 m from the upper left corner."""
    left, top = x0 - 0.75, y0
    right, bottom = left + side, top - side
    return [(x0, y0), (right, top), (right, bottom), (left, bottom), (left, top), (x0, y0)]


def eight(x0=START[0], y0=START[1], width=0.9, height=1.8, n=160):
    """A figure eight from (x0, y0) back to (x0, y0). It crosses itself `height` below the start."""
    out = []
    for k in range(n + 1):
        t = 2 * math.pi * k / n
        out.append((x0 + width * math.sin(2 * t), y0 - height + height * math.cos(t)))
    return out


SHAPES = {"sine": sine, "square": square, "eight": eight}
