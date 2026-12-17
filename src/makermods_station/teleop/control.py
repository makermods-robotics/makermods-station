"""The site's decision, every control tick: follow the operator's target, or hold.

No I/O and no clock of its own, so every rule is tested with made-up times.

- Motion needs a fresh command with the deadman held. A release, or ``hold_after_s`` without an accepted
  command, holds the measured pose.
- After a gap shorter than ``auto_resume_s`` the arm moves again by itself. It goes straight back to following when
  it was following and the leader is no further away than the arm could have followed it during the gap
  (``resume_window`` plus the gap times ``max_velocity``); otherwise it goes through the slow sync. After a longer
  gap the operator must release the deadman and press it again.
- A new press always starts with a slow sync to the leader. Presses are numbered, so a press whose release was
  lost on the way is still a new one. The first press must follow a release made on a state of this follower.
- Time spent too far from the commanded pose adds up across the gaps the arm resumes from by itself, so stalls
  cannot keep a blocked joint from faulting.
- A fault stays until a new session.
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
    tracking_forget_s: float = 5.0    # following well for this long clears what was counted before
    max_dt: float = 0.02              # a late tick never banks motion

    def __post_init__(self):
        for name, value in vars(self).items():
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{name} must be positive")
        # A moving arm is only stopped by the hold, so the rule for a long gap needs the hold to come first.
        if self.hold_after_s > self.auto_resume_s:
            raise ValueError("hold_after_s must not be longer than auto_resume_s")


@dataclass(frozen=True)
class Action:
    """``target``: send it to the arm. ``hold``: latch the measured pose, once. Neither: send nothing new."""
    target: Optional[list[float]] = None
    hold: bool = False


class JointsTogether:
    """A speed and acceleration limit for joints that move a tool together: when one joint must slow down, all slow
    down by the same factor. Limited each by itself (the SDK's SpeedCap), joints that should cancel each other fall
    out of step, and the tool swings up to 2.5 times as far as the hand. A joint with infinite limits follows its
    goal exactly and slows no other.

    ``leash``: how far (rad) from the measured pose the goal it is given may be, so that the command does not run
    away from an arm that cannot follow.
    ``smooth_s``: time constant of each of the two filters the goal passes. Goals come at the headset's rate, not at the
    site's, and a joint fast enough to reach each one would stop and start between them."""

    leash = 0.5
    smooth_s = 0.02

    def __init__(self, start: Sequence[float]):
        self.position = list(start)
        self.velocity = [0.0] * len(self.position)
        self._smoothed = [list(start), list(start)]

    def step(self, goal: Sequence[float], dt: float, max_velocity: Sequence[float],
             max_acceleration: Sequence[float]) -> list[float]:
        if dt <= 0:
            return list(self.position)
        limited = [i for i, v in enumerate(max_velocity) if math.isfinite(v)]
        goal, step = list(goal), 1.0 - math.exp(-dt / self.smooth_s)
        for smoothed in self._smoothed:
            for i in limited:
                smoothed[i] += (goal[i] - smoothed[i]) * step
                goal[i] = smoothed[i]
        errors = [g - p for g, p in zip(goal, self.position)]
        rate = 1.0 / dt       # 1/s: every joint goes at this times its error, so all arrive together
        for i in limited:
            error, change = abs(errors[i]), max_acceleration[i] * dt
            if error > 1e-9:
                # Fastest speed that can still brake to a stop on the goal, counted in whole ticks.
                braking = 0.5 * (-change + math.sqrt(change * change + 8.0 * error * change / dt))
                rate = min(rate, min(max_velocity[i], braking) / error)
        changes = [errors[i] * rate - self.velocity[i] for i in limited]
        share = min([1.0] + [max_acceleration[i] * dt / abs(c) for i, c in zip(limited, changes) if c])
        for i, change in zip(limited, changes):
            error, most, before = errors[i], max_acceleration[i] * dt, self.velocity[i]
            v = before + change * share
            # A joint that must brake now to stop on its goal, or that is already past it, does so whatever the
            # others allow.
            braking = 0.5 * (-most + math.sqrt(most * most + 8.0 * abs(error) * most / dt))
            toward = math.copysign(1.0, error)
            if v * toward > braking:
                v = toward * max(braking, before * toward - most)
            elif v * toward < 0:
                v = toward * max(v * toward, min(0.0, before * toward + most))
            self.velocity[i] = v
            self.position[i] += v * dt
        for i in set(range(len(self.position))) - set(limited):
            self.position[i], self.velocity[i] = goal[i], 0.0
        return list(self.position)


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
        self._press: Optional[int] = None
        self._needs_release = True
        self._press_pending = False
        self._resumable = False
        self._resume_to = "syncing"
        self._silent_since = -math.inf
        self._gap_s: Optional[float] = None
        self._hold_pending = False
        self._accepted_at = -math.inf
        self._last_tick: Optional[float] = None
        self._forgive()

    @property
    def press(self) -> Optional[int]:
        return self._press

    def _forgive(self) -> None:
        joints = len(self.joint_limits)
        self._error_s = [0.0] * joints
        self._well_s = [0.0] * joints
        self._lagging = [False] * joints
        self._stuck_at: list[Optional[float]] = [None] * joints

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
        fresh = echo_age_s is not None and echo_age_s <= self.limits.max_echo_age_s
        # A release only ever stops motion, so it needs no freshness.
        if c.deadman and not fresh:
            return self._refuse("stale_echo")
        self.expire(received)
        if self._resumable and self._gap_s is None:
            self._gap_s = received - self._silent_since
        self._goal = [min(hi, max(lo, v)) for v, (lo, hi) in zip(c.q, self.joint_limits)]
        if not c.deadman or (self._press is not None and c.press != self._press):
            # Held here, not at the next tick: a press that arrives in the same burst must start a new slow sync.
            if self.phase in ("following", "syncing"):
                self._hold("deadman released")
            self._resumable = self._press_pending = self._deadman = False
            self._forgive()
            # A release made before this follower existed says nothing about the deadman now.
            if fresh:
                self._needs_release = False
        if fresh:
            self._press = c.press
        if c.deadman and not self._deadman and not self._needs_release:
            self._press_pending = True
        self._deadman = c.deadman
        self._accepted_at = received
        self.accepted += 1
        return True

    def expire(self, now: float) -> None:
        """Judge the silence before the packet that ends it, or a late tick would never notice the gap."""
        silent = now - self._accepted_at
        if silent > self.limits.hold_after_s and self.phase in ("following", "syncing"):
            self._resume_to, self._silent_since = self.phase, self._accepted_at
            self._hold("no fresh command", resumable=True)
        # A resume happens within hold_after_s of the command that ended the gap, or the arm has stood for too long.
        stood = self._resumable and now - self._silent_since > self.limits.auto_resume_s + self.limits.hold_after_s
        if silent > self.limits.auto_resume_s or stood:
            self._resumable = self._press_pending = False
            self._needs_release = self._needs_release or self._deadman

    def _hold(self, reason: str, resumable: bool = False) -> None:
        self.phase, self.reason = "held", reason
        self._resumable = resumable
        self._needs_release = self._deadman and not resumable
        self._press_pending = False
        self._hold_pending = True
        self._shaper = None
        self._gap_s = None
        if resumable:
            self._lagging = [False] * len(self._lagging)
            self._well_s = [0.0] * len(self._well_s)
        else:
            self._forgive()

    def fault(self, reason: str) -> None:
        if self.phase != "fault":
            self._hold(reason)
            self.phase = "fault"

    def tick(self, now: float, measured: Sequence[float]) -> Action:
        elapsed = 0.0 if self._last_tick is None else max(now - self._last_tick, 0.0)
        self._last_tick = now
        if self.phase != "fault":
            if not all(math.isfinite(v) for v in measured):
                self.fault("no encoder reading")
            else:
                self.expire(now)
                self._advance(now, measured)
        if self._hold_pending:
            self._hold_pending = False
            return Action(hold=True)
        if self.phase not in ("following", "syncing"):
            return Action()
        return self._move(elapsed, measured)

    def _advance(self, now: float, measured: Sequence[float]) -> None:
        if self.phase in ("following", "syncing"):
            if not self._deadman:
                self._hold("deadman released")
            return
        if not self._deadman or now - self._accepted_at > self.limits.hold_after_s:
            return
        if self._resumable:
            self._resumable = False
            # As far as the arm could have followed the leader during the gap, had the commands arrived.
            reach = self.limits.resume_window + self.limits.max_velocity * self._gap_s
            close = self._apart(self._goal, measured) <= reach
            self._start("following" if close and self._resume_to == "following" else "syncing", measured)
        elif self._press_pending:
            self._start("syncing", measured)

    def _apart(self, a: Sequence[float], b: Sequence[float]) -> float:
        return max((abs(x - y) for x, y, free in zip(a, b, self.free) if not free), default=0.0)

    def _start(self, phase: str, measured: Sequence[float]) -> None:
        self.phase, self.reason = phase, ""
        self._press_pending = False
        self._hold_pending = False
        self._shaper = self._shaper_factory(list(measured))

    def _stuck(self, elapsed: float, target: Sequence[float], measured: Sequence[float]) -> bool:
        """Has a joint been too far from its command for too long? Counted for each joint by itself."""
        for i, free in enumerate(self.free):
            if free:
                continue
            if abs(target[i] - measured[i]) > self.limits.max_tracking_error:
                self._error_s[i] += elapsed if self._lagging[i] else 0.0
                self._lagging[i], self._well_s[i] = True, 0.0
                self._stuck_at[i] = measured[i] if self._stuck_at[i] is None else self._stuck_at[i]
                if self._error_s[i] >= self.limits.tracking_error_s:
                    return True
            else:
                self._lagging[i] = False
                self._well_s[i] += elapsed
                # Movement clears the count, or a long time of following. A small error for a moment does not:
                # after a link hold the command starts again at the arm's own pose.
                if self._stuck_at[i] is not None and (abs(measured[i] - self._stuck_at[i]) > self.limits.resume_window
                                                      or self._well_s[i] > self.limits.tracking_forget_s):
                    self._error_s[i], self._stuck_at[i] = 0.0, None
        return False

    def _move(self, elapsed: float, measured: Sequence[float]) -> Action:
        dt = min(elapsed, self.limits.max_dt)
        speed = min(self.limits.sync_velocity, self.limits.max_velocity) if self.phase == "syncing" else self.limits.max_velocity
        target = self._shaper.step(self._leashed(measured), dt, [math.inf if f else speed for f in self.free],
                                   [math.inf if f else self.limits.max_acceleration for f in self.free])
        if self.phase == "syncing" and self._apart(target, self._goal) <= self.limits.sync_done:
            self.phase = "following"
        if self._stuck(elapsed, target, measured):
            self.fault("the arm is not following: blocked or overloaded")
            self._hold_pending = False
            return Action(hold=True)
        command = [min(hi, max(lo, t + v * lead)) for t, v, lead, (lo, hi)
                   in zip(target, self._shaper.velocity, self.lead_s, self.joint_limits)]
        return Action(target=command)

    def _leashed(self, measured: Sequence[float]) -> list[float]:
        """The goal, brought closer along the straight line from the measured pose when it is beyond the leash."""
        apart, leash = self._apart(self._goal, measured), getattr(self._shaper, "leash", math.inf)
        if apart <= leash:
            return self._goal
        return [g if free else m + (g - m) * leash / apart for g, m, free in zip(self._goal, measured, self.free)]
