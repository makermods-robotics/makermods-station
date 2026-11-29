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
    temp_limits: list[Optional[float]]   # °C, per joint: the robot's own stop temperature, if it has one
    tick_stall_s: float                  # a control loop silent this long counts as stalled
    rest_pose: dict[str, float]          # rad: the supported pose a run must start from (and returns to)

    def connect(self, clear_faults: bool = False) -> None:
        """Find the motors and read them. Never changes torque; ``clear_faults`` clears motor faults."""
    def disconnect(self) -> None:
        """Close the connection; refused while torque_owned."""
    def read_idle(self) -> bool:
        """Torque off: fetch fresh feedback (blocking, a few ms). True if every joint answered."""
    def sample(self) -> Sample: ...
    @property
    def torque_owned(self) -> bool:
        """This process's control session has torque on."""
    def torque_report(self, fresh_s: float) -> list[str]:
        """Per joint, from the motor's own latest reply: "on" (run mode), "off" (reset mode only),
        "stale", "unreported" (no mode bits), or "mode N" (any other mode: not off)."""
    @property
    def unconfirmed_disable(self) -> list[str]:
        """Joints whose last torque-off was not acknowledged."""
    @property
    def disable_acked(self) -> list[str]:
        """Joints whose torque-off this session saw acknowledged, with no connect or enable since."""
    @property
    def fault(self) -> Optional[str]:
        """Why the robot's own safety layer stopped it (it then holds), or None."""
    @property
    def ticks(self) -> int:
        """Control-loop iterations so far (increases only while torque is on)."""
    def tick_age(self) -> float:
        """Seconds since the control loop last ran (inf: not this session)."""
    def tick_gap_max(self) -> float:
        """Longest gap between control-loop iterations since the last call, s."""
    def take_overrun(self) -> float:
        """The longest gap between control-loop iterations above tick_stall_s since the last call
        (0.0: none). Latched by the loop itself, so a pause that has ended still shows."""
    def read_watchdogs(self) -> dict[str, Optional[float]]:
        """Each joint's motor-side command watchdog, ms (0 off, None unknown). Read-only."""
    def enable(self, speed: Optional[float] = None, cancel=None) -> None:
        """Torque on holding the measured pose; ``speed`` caps motion until the first target,
        ``cancel`` (a threading.Event) aborts an enable in progress, releasing what it turned on."""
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
