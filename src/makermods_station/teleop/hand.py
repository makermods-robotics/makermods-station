"""A tracked hand that drives an arm's tool: its pose since the clutch was pressed, in the arm's base frame.

Rotations are unit quaternions (w, x, y, z) and compose as quaternions; angles are never added.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

Quaternion = tuple[float, float, float, float]
Vector = tuple[float, float, float]

IDENTITY: Quaternion = (1.0, 0.0, 0.0, 0.0)


def multiply(a: Sequence[float], b: Sequence[float]) -> Quaternion:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def conjugate(q: Sequence[float]) -> Quaternion:
    return (q[0], -q[1], -q[2], -q[3])


def normalized(q: Sequence[float]) -> Quaternion:
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)


def rotate(q: Sequence[float], v: Sequence[float]) -> Vector:
    return multiply(multiply(q, (0.0, *v)), conjugate(q))[1:]


def angle(q: Sequence[float]) -> float:
    return 2.0 * math.atan2(math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2), abs(q[0]))


def about_z(yaw: float) -> Quaternion:
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def slerp(a: Sequence[float], b: Sequence[float], t: float) -> Quaternion:
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0:
        b, dot = tuple(-v for v in b), -dot
    if dot > 0.9995:
        return normalized(tuple(x + t * (y - x) for x, y in zip(a, b)))
    theta = math.acos(dot)
    s = math.sin(theta)
    wa, wb = math.sin((1 - t) * theta) / s, math.sin(t * theta) / s
    return tuple(wa * x + wb * y for x, y in zip(a, b))


# WebXR is y up with -z ahead of where the session started; an arm's base frame is z up with +x ahead.
_XR_TO_ARM: Quaternion = normalized(multiply(about_z(-math.pi / 2), (math.cos(math.pi / 4), math.sin(math.pi / 4), 0.0, 0.0)))


def from_xr(position: Sequence[float], orientation_xyzw: Sequence[float]) -> tuple[Vector, Quaternion]:
    """A WebXR pose in the arm's axes: arm (x, y, z) = XR (-z, -x, y)."""
    x, y, z, w = orientation_xyzw
    return (-position[2], -position[0], position[1]), normalized(multiply(multiply(_XR_TO_ARM, (w, x, y, z)),
                                                                          conjugate(_XR_TO_ARM)))


def heading(head: Sequence[float]) -> float:
    """The yaw the operator faces, from the headset's orientation in the arm's axes (it looks along its own -z)."""
    ahead = rotate(head, rotate(_XR_TO_ARM, (0.0, 0.0, -1.0)))
    return math.atan2(ahead[1], ahead[0])


@dataclass(frozen=True)
class HandReading:
    """One reading of a source that drives the tool. ``mode``: "pose" moves the tool with the hand, "ready" the joints
    to the host's ready pose, None holds. ``clutch`` counts the source's own presses: a new one re-anchors.
    ``position`` and ``orientation`` in the arm's axes; ``facing`` the operator's yaw (rad); ``grip`` 0 closed to
    1 open. ``at``: when it arrived (time.monotonic). ``held``: a button that moves the arm or ends control is
    down."""
    mode: Optional[str]
    clutch: int
    position: Vector = (0.0, 0.0, 0.0)
    orientation: Quaternion = IDENTITY
    facing: float = 0.0
    grip: float = 1.0
    at: float = 0.0
    held: bool = False


class Clutch:
    """The hand's motion since ``begin``, turned so the direction the operator faced then is the arm's +x."""

    def __init__(self, scale: float = 1.0):
        self.scale = scale
        self._origin: Optional[tuple[Vector, Quaternion]] = None
        self._facing: Quaternion = IDENTITY

    def begin(self, r: HandReading) -> None:
        self._origin, self._facing = (r.position, r.orientation), about_z(r.facing)

    def motion(self, r: HandReading) -> tuple[Vector, Quaternion]:
        if self._origin is None:
            return (0.0, 0.0, 0.0), IDENTITY
        p0, q0 = self._origin
        back = conjugate(self._facing)
        move = rotate(back, tuple(self.scale * (a - b) for a, b in zip(r.position, p0)))
        turn = multiply(multiply(back, multiply(r.orientation, conjugate(q0))), self._facing)
        return move, normalized(turn)
