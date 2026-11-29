"""Robot adapters: the small interface the arm worker drives, so another arm type can be added
behind it. ``create(config)`` builds the adapter a station config names."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol

from ..config import RobotConfig


@dataclass
class Sample:
    """One reading of every joint (SI units; nan where a joint has no reading)."""
    q: list[float]
    dq: list[float]
    tau: list[float]
    temp: list[float]
    cmd: list[float]                 # commanded positions (the measured pose while torque is off)
    faults: list[Optional[str]]      # per joint: None, or why the joint is faulted
    feedback_age: list[float]


class Robot(Protocol):
    type: str
    joint_names: list[str]
    limits: list[tuple[float, float]]    # rad, per joint

    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def read_idle(self) -> bool:
        """Torque off: fetch fresh feedback (blocking, a few ms). True if every joint answered."""
    def sample(self) -> Sample: ...
    @property
    def torque_on(self) -> bool: ...
    @property
    def fault(self) -> Optional[str]:
        """Why the robot's own safety layer stopped it (it then holds), or None."""
    @property
    def ticks(self) -> int:
        """Control-loop iterations so far (increases only while torque is on)."""
    def tick_gap_max(self) -> float:
        """Longest gap between control-loop iterations since the last call, s."""
    def enable(self) -> None: ...
    def command(self, q: list[float], speed: Optional[float]) -> bool:
        """Joint targets (rad), each joint capped at ``speed`` rad/s (None: the robot's limit)."""
    def stop(self) -> bool:
        """Return to the pose torque came on at, then torque off. False: it could not, and holds."""
    def release(self) -> None:
        """Torque off now, where the arm is (it drops unless supported)."""
    def clear_faults(self) -> None: ...


def create(cfg: RobotConfig) -> Robot:
    if cfg.type == "maker_arm":
        from .sdk_arm import maker_arm
        return maker_arm(cfg)
    raise ValueError(f"unknown robot type {cfg.type!r} (supported: maker_arm)")


def urdf_path(cfg: RobotConfig):
    """The robot's URDF file (its mesh paths are relative to it)."""
    if cfg.type == "maker_arm":
        from .sdk_arm import maker_arm_urdf
        return maker_arm_urdf()
    raise ValueError(f"unknown robot type {cfg.type!r}")
