"""The site's decision, every control tick: follow the operator's target, or hold.

No I/O and no clock of its own, so every rule is tested with made-up times.

- Motion needs a fresh command with the deadman held. A release, or ``hold_after_s`` without an accepted
  command, holds the measured pose.
- After a gap shorter than ``auto_resume_s`` following resumes by itself, but only when the leader is still
  within ``resume_window`` of the arm. Otherwise the operator must release the deadman and press it again.
- A new press always starts with a slow sync to the leader.
- A fault stays until a new session.
- The tool (``tool_pressed``) works only while following, and only after the trigger was seen released since then.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from .wire import Command


@dataclass(frozen=True)
class Limits:
    max_velocity: float = 1.0         # rad/s
    max_acceleration: float = 3.0     # rad/s^2
    sync_velocity: float = 0.3        # rad/s
    sync_done: float = 0.03           # rad
    hold_after_s: float = 0.25
    auto_resume_s: float = 1.0
    resume_window: float = 0.15       # rad
    max_echo_age_s: float = 0.4       # a command made on older state than this is refused
    max_tracking_error: float = 0.35  # rad, commanded minus measured
    tracking_error_s: float = 0.3
    max_dt: float = 0.02              # a late tick never banks motion

    def __post_init__(self):
        for name, value in vars(self).items():
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class Action:
    """``target``: send it to the arm. ``hold``: latch the measured pose, once. Neither: send nothing new."""
    target: Optional[list[float]] = None
    hold: bool = False


class Follower:
    def __init__(self, joint_limits: Sequence[tuple[float, float]], limits: Limits, shaper_factory,
                 lead_s: Optional[Sequence[float]] = None, free: Optional[Sequence[bool]] = None):
        """``lead_s``: per joint, how far ahead of the shaped target to command, in seconds of its present speed.
        ``free``: joints that follow at the arm's own limits, and that may stop short of their target (a gripper
        holding something)."""
        self.joint_limits = list(joint_limits)
        self.lead_s = list(lead_s) if lead_s is not None else [0.0] * len(self.joint_limits)
        self.free = list(free) if free is not None else [False] * len(self.joint_limits)
        self.limits = limits
        self._shaper_factory = shaper_factory
        self._shaper = None
        self.phase = "held"
        self.reason = "waiting for the deadman"
        self.last_seq = 0
        self.accepted = 0
        self.refused: dict[str, int] = {}
        self._goal: Optional[list[float]] = None
        self._deadman = False
        self._needs_release = True
        self._press_pending = False
        self._resumable = False
        self._hold_pending = False
        self._trigger = False
        self._trigger_ready = False
        self._accepted_at = -math.inf
        self._last_tick: Optional[float] = None
        self._error_since: Optional[float] = None

    def _refuse(self, why: str) -> bool:
        self.refused[why] = self.refused.get(why, 0) + 1
        return False

    def receive(self, c: Command, received: float, echo_age_s: Optional[float]) -> bool:
        """Take an authenticated command. ``echo_age_s``: how long ago the state it echoes was sent (None: unknown)."""
        if c.seq <= self.last_seq:
            return self._refuse("old_or_duplicate")
        if len(c.q) != len(self.joint_limits) or not all(math.isfinite(v) for v in c.q):
            return self._refuse("bad_targets")
        self.last_seq = c.seq
        # A release only ever stops motion, so it needs no freshness.
        if c.deadman and (echo_age_s is None or echo_age_s > self.limits.max_echo_age_s):
            return self._refuse("stale_echo")
        self._expire(received)
        self._goal = [min(hi, max(lo, v)) for v, (lo, hi) in zip(c.q, self.joint_limits)]
        if not c.deadman:
            self._needs_release = False
            self._press_pending = False
        elif not self._deadman and not self._needs_release:
            self._press_pending = True
        self._deadman = c.deadman
        self._trigger = c.trigger
        if self.phase == "following" and not c.trigger:
            self._trigger_ready = True
        self._accepted_at = received
        self.accepted += 1
        return True

    @property
    def tool_pressed(self) -> bool:
        return self.phase == "following" and self._trigger and self._trigger_ready

    def _expire(self, now: float) -> None:
        """Judge the silence before the packet that ends it, or a late tick would never notice the gap."""
        silent = now - self._accepted_at
        if silent > self.limits.hold_after_s and self.phase in ("following", "syncing"):
            self._hold("no fresh command", resumable=self.phase == "following")
        if silent > self.limits.auto_resume_s:
            self._resumable = False
            self._needs_release = self._needs_release or self._deadman

    def _hold(self, reason: str, resumable: bool = False) -> None:
        self.phase, self.reason = "held", reason
        self._resumable = resumable
        self._needs_release = self._deadman and not resumable
        self._press_pending = False
        self._hold_pending = True
        self._shaper = None
        self._error_since = None
        self._trigger = self._trigger_ready = False

    def fault(self, reason: str) -> None:
        if self.phase != "fault":
            self._hold(reason)
            self.phase = "fault"

    def tick(self, now: float, measured: Sequence[float]) -> Action:
        dt = 0.0 if self._last_tick is None else min(max(now - self._last_tick, 0.0), self.limits.max_dt)
        self._last_tick = now
        if self.phase != "fault":
            if not all(math.isfinite(v) for v in measured):
                self.fault("no encoder reading")
            else:
                self._expire(now)
                self._advance(now, measured)
        if self._hold_pending:
            self._hold_pending = False
            return Action(hold=True)
        if self.phase not in ("following", "syncing"):
            return Action()
        return self._move(now, dt, measured)

    def _advance(self, now: float, measured: Sequence[float]) -> None:
        if self.phase in ("following", "syncing"):
            if not self._deadman:
                self._hold("deadman released")
            return
        if not self._deadman or now - self._accepted_at > self.limits.hold_after_s:
            return
        if self._resumable:
            self._resumable = False
            if self._apart(self._goal, measured) <= self.limits.resume_window:
                self._start("following", measured)
            else:
                self._needs_release = True
                self.reason = "leader moved during the gap: release the deadman and press it again"
        elif self._press_pending:
            self._start("syncing", measured)

    def _apart(self, a: Sequence[float], b: Sequence[float]) -> float:
        return max((abs(x - y) for x, y, free in zip(a, b, self.free) if not free), default=0.0)

    def _start(self, phase: str, measured: Sequence[float]) -> None:
        self.phase, self.reason = phase, ""
        self._press_pending = False
        self._hold_pending = False
        self._shaper = self._shaper_factory(list(measured))

    def _move(self, now: float, dt: float, measured: Sequence[float]) -> Action:
        speed = self.limits.sync_velocity if self.phase == "syncing" else self.limits.max_velocity
        target = self._shaper.step(self._goal, dt, [math.inf if f else speed for f in self.free],
                                   [math.inf if f else self.limits.max_acceleration for f in self.free])
        if self.phase == "syncing" and self._apart(target, self._goal) <= self.limits.sync_done:
            self.phase = "following"
        if self._apart(target, measured) > self.limits.max_tracking_error:
            self._error_since = now if self._error_since is None else self._error_since
            if now - self._error_since >= self.limits.tracking_error_s:
                self.fault("the arm is not following: blocked or overloaded")
                self._hold_pending = False
                return Action(hold=True)
        else:
            self._error_since = None
        return Action(target=[min(hi, max(lo, t + v * lead)) for t, v, lead, (lo, hi)
                              in zip(target, self._shaper.velocity, self.lead_s, self.joint_limits)])
