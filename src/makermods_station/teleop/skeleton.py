"""Where an arm's joints and tool are, from the layout its site sends when a session opens and the joint angles of a
state packet. For drawing the arm on the operator's side, which has no model of its own."""

from __future__ import annotations

import math
from typing import Sequence

Matrix = list[list[float]]


def _times(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _turn(axis: Sequence[float], angle: float) -> Matrix:
    x, y, z = axis
    s, c = math.sin(angle), math.cos(angle)
    v = 1.0 - c
    return [[c + x * x * v, x * y * v - z * s, x * z * v + y * s, 0.0],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s, 0.0],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v, 0.0],
            [0.0, 0.0, 0.0, 1.0]]


def links(layout: dict, q: Sequence[float]) -> tuple[list[Matrix], Matrix]:
    """In the arm's base frame: the pose of the base and of each link (its frame is at its joint), and the tool's."""
    poses = [layout["mount"]]
    for joint, angle in zip(layout["joints"], q):
        turned = _turn(joint["axis"], angle * joint["sign"] + joint["offset"])
        poses.append(_times(_times(poses[-1], joint["origin"]), turned))
    return poses, _times(poses[-1], layout["tool"])
