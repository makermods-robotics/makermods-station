"""Joint trajectories: the JSON file format, the built-in ``default``, validation and playback timing.

A trajectory is a list of timestamped joint positions (rad) for some or all of the robot's joints.
Joints it does not name hold the pose they had when the run started.

    {"name": "wave", "joints": ["shoulder_pan", ...], "t": [0.0, 0.01, ...],
     "q": [[...], [...], ...], "source": "recorded", "created": "2026-11-29T12:00:00+09:00"}
"""

from __future__ import annotations

import bisect
import json
import math
import re
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
DEFAULT_NAME = "default"
SEAMLESS_DEG = 1.0   # a trajectory whose end is this close to its start loops without a transition
LIMIT_GRACE_DEG = 10.0  # samples this far past a joint limit are clipped to it (the rest pose sits just outside)


class TrajectoryError(ValueError):
    pass


def check_name(name: str) -> str:
    if not isinstance(name, str) or not NAME_RE.match(name) or name.endswith(".json"):
        raise TrajectoryError("trajectory names are 1-64 characters: letters, digits, '_', '-', '.'")
    return name


@dataclass
class Trajectory:
    name: str
    joints: list[str]
    t: list[float]
    q: list[list[float]]
    source: str = "recorded"
    created: str = ""
    meta: dict = field(default_factory=dict)

    def __post_init__(self):
        if not self.joints:
            raise TrajectoryError("a trajectory needs at least one joint")
        if len(self.t) < 2 or len(self.t) != len(self.q):
            raise TrajectoryError("a trajectory needs at least two samples, one time per sample")
        if any(len(row) != len(self.joints) for row in self.q):
            raise TrajectoryError("every sample needs one position per joint")
        if any(not math.isfinite(v) for row in self.q for v in row) or any(not math.isfinite(v) for v in self.t):
            raise TrajectoryError("trajectory values must be finite")
        if any(b <= a for a, b in zip(self.t, self.t[1:])):
            raise TrajectoryError("sample times must increase")
        if self.t[0] != 0.0:
            t0 = self.t[0]
            self.t = [v - t0 for v in self.t]

    @property
    def duration(self) -> float:
        return self.t[-1]

    @property
    def seamless(self) -> bool:
        """Does the end meet the start, so loops follow each other without a transition?"""
        tol = math.radians(SEAMLESS_DEG)
        return all(abs(a - b) <= tol for a, b in zip(self.q[0], self.q[-1]))

    def sample(self, t: float) -> list[float]:
        """Linear interpolation at ``t`` seconds (clamped to the trajectory)."""
        if t <= 0:
            return list(self.q[0])
        if t >= self.t[-1]:
            return list(self.q[-1])
        k = bisect.bisect_right(self.t, t)
        t0, t1 = self.t[k - 1], self.t[k]
        a = (t - t0) / (t1 - t0)
        return [x + (y - x) * a for x, y in zip(self.q[k - 1], self.q[k])]

    def peak_speed(self, window: float = 0.05) -> list[float]:
        """Per-joint peak speed (rad/s) at speed 1, over ``window``-second spans (ignores sample jitter)."""
        peaks = [0.0] * len(self.joints)
        j = 0
        for i in range(len(self.t)):
            while j < len(self.t) - 1 and self.t[j] - self.t[i] < window:
                j += 1
            dt = self.t[j] - self.t[i]
            if dt <= 0:
                break
            for k in range(len(self.joints)):
                peaks[k] = max(peaks[k], abs(self.q[j][k] - self.q[i][k]) / dt)
        return peaks

    def to_dict(self) -> dict:
        return {"name": self.name, "joints": self.joints, "t": self.t, "q": self.q, "source": self.source,
                "created": self.created, "duration": self.duration, "samples": len(self.t), **self.meta}

    def summary(self) -> dict:
        return {"name": self.name, "joints": self.joints, "duration": round(self.duration, 3),
                "samples": len(self.t), "source": self.source, "created": self.created}

    @classmethod
    def from_dict(cls, data: dict) -> "Trajectory":
        try:
            return cls(name=str(data["name"]), joints=[str(j) for j in data["joints"]],
                       t=[float(v) for v in data["t"]], q=[[float(v) for v in row] for row in data["q"]],
                       source=str(data.get("source", "recorded")), created=str(data.get("created", "")))
        except (KeyError, TypeError, ValueError) as e:
            if isinstance(e, TrajectoryError):
                raise
            raise TrajectoryError(f"not a trajectory: {e}") from e


def default_trajectory() -> Trajectory:
    """Gentle multi-joint sine around a raised pose (shoulder_lift -20 deg, elbow_flex +25 deg lifts
    the tool about 10 cm): an 8 s loop, 10-15 deg amplitudes, peaks of 24 deg/s. Shoulder lift and
    elbow move in phase and wrist_flex against them, which keeps the tool point above its height at
    rest throughout. The gripper is not part of it and holds."""
    period, rate = 8.0, 100
    w4, w8 = 2 * math.pi / 4.0, 2 * math.pi / 8.0
    d = math.radians
    ts, qs = [], []
    for k in range(int(period * rate) + 1):
        t = k / rate
        s4 = math.sin(w4 * t)
        ts.append(t)
        qs.append([d(10) * math.sin(w8 * t),        # shoulder_pan
                   d(-20 + 10 * s4),                 # shoulder_lift
                   d(25 + 10 * s4),                  # elbow_flex
                   d(-10) * s4,                      # wrist_flex
                   d(10) * math.cos(w8 * t),         # wrist_yaw
                   d(15) * s4])                      # wrist_roll
    return Trajectory(name=DEFAULT_NAME, joints=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex",
                                                 "wrist_yaw", "wrist_roll"],
                      t=ts, q=qs, source="built-in", created="")


class TrajectoryStore:
    """Trajectory files in one directory, plus the built-in ``default``."""

    def __init__(self, directory: Path):
        self.dir = Path(directory)

    def path(self, name: str) -> Path:
        return self.dir / f"{check_name(name)}.json"

    def names(self) -> list[str]:
        files = sorted(p.stem for p in self.dir.glob("*.json") if NAME_RE.match(p.stem))
        return [DEFAULT_NAME] + [n for n in files if n != DEFAULT_NAME]

    def load(self, name: str) -> Trajectory:
        if name == DEFAULT_NAME:
            return default_trajectory()
        p = self.path(name)
        try:
            data = json.loads(p.read_text())
        except FileNotFoundError:
            raise KeyError(name) from None
        except (OSError, json.JSONDecodeError) as e:
            raise TrajectoryError(f"cannot read trajectory {name!r}: {e}") from e
        traj = Trajectory.from_dict(data)
        traj.name = name
        return traj

    def exists(self, name: str) -> bool:
        return name == DEFAULT_NAME or self.path(name).is_file()

    def save(self, traj: Trajectory) -> Path:
        if traj.name == DEFAULT_NAME:
            raise TrajectoryError(f"{DEFAULT_NAME!r} is built in")
        self.dir.mkdir(parents=True, exist_ok=True)
        p = self.path(traj.name)
        tmp = p.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(traj.to_dict(), separators=(",", ":")))
        tmp.replace(p)
        return p

    def delete(self, name: str) -> None:
        if name == DEFAULT_NAME:
            raise TrajectoryError(f"{DEFAULT_NAME!r} is built in and cannot be deleted")
        try:
            self.path(name).unlink()
        except FileNotFoundError:
            raise KeyError(name) from None

    def summaries(self) -> list[dict]:
        out = []
        for n in self.names():
            try:
                out.append(self.load(n).summary())
            except (KeyError, TrajectoryError) as e:
                out.append({"name": n, "error": str(e)})
        return out


def now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


class Recorder:
    """Collects hand-guided samples for one recording."""

    def __init__(self, name: str, joints: list[str], min_dt: float = 0.005):
        self.name = check_name(name)
        self.joints = list(joints)
        self.started = time.monotonic()
        self.created = now_iso()
        self.min_dt = min_dt
        self.t: list[float] = []
        self.q: list[list[float]] = []
        self.gaps = 0   # samples skipped because a joint had no reading

    def add(self, now: float, q: list[float]) -> None:
        if not all(math.isfinite(v) for v in q):
            self.gaps += 1
            return
        t = now - self.started
        if self.t and t - self.t[-1] < self.min_dt:
            return
        self.t.append(t)
        self.q.append([float(v) for v in q])

    @property
    def elapsed(self) -> float:
        return time.monotonic() - self.started

    def finish(self) -> Trajectory:
        if len(self.t) < 2:
            raise TrajectoryError("the recording has fewer than two samples")
        return Trajectory(name=self.name, joints=self.joints, t=self.t, q=self.q, source="recorded",
                          created=self.created)


@dataclass
class Plan:
    """A trajectory mapped onto the robot's joints for one run."""
    traj: Trajectory
    index: list[int]            # robot joint index of each trajectory joint
    hold: list[float]           # full-length pose; joints outside the trajectory keep these values
    speed: float
    loops: Optional[int]        # None: until stopped
    limits: list[tuple[float, float]] = field(default_factory=list)   # per robot joint; targets are clipped

    @property
    def loop_seconds(self) -> float:
        return self.traj.duration / self.speed

    def pose(self, t_in_loop: float) -> list[float]:
        """Full robot pose ``t_in_loop`` wall seconds into a loop."""
        q = list(self.hold)
        for k, v in zip(self.index, self.traj.sample(t_in_loop * self.speed)):
            q[k] = v
        if self.limits:
            q = [min(hi, max(lo, v)) for v, (lo, hi) in zip(q, self.limits)]
        return q

    def first(self) -> list[float]:
        return self.pose(0.0)


def make_plan(traj: Trajectory, joint_names: list[str], limits: list[tuple[float, float]], start: list[float],
              speed: float, loops: Optional[int], max_speed: float, max_joint_speed: float) -> Plan:
    """Check a trajectory against the robot and the station limits; TrajectoryError says why not."""
    if not (math.isfinite(speed) and 0 < speed <= max_speed):
        raise TrajectoryError(f"speed must be in (0, {max_speed:g}]")
    if loops is not None and (not isinstance(loops, int) or isinstance(loops, bool) or loops < 1):
        raise TrajectoryError("loops must be a positive integer or null (until stopped)")
    unknown = [j for j in traj.joints if j not in joint_names]
    if unknown:
        raise TrajectoryError(f"trajectory joints {unknown} are not on this robot ({joint_names})")
    index = [joint_names.index(j) for j in traj.joints]
    if not all(math.isfinite(v) for v in start):
        raise TrajectoryError("no reading for every joint; cannot plan from the present pose")
    grace = math.radians(LIMIT_GRACE_DEG)
    for k, name in zip(index, traj.joints):
        lo, hi = limits[k]
        col = [row[traj.joints.index(name)] for row in traj.q]
        if min(col) < lo - grace or max(col) > hi + grace:
            raise TrajectoryError(f"{name} leaves its limits [{math.degrees(lo):.1f}, {math.degrees(hi):.1f}] deg "
                                  f"(trajectory spans {math.degrees(min(col)):.1f}..{math.degrees(max(col)):.1f})")
    peaks = traj.peak_speed()
    worst = max(range(len(peaks)), key=lambda k: peaks[k])
    if peaks[worst] * speed > max_joint_speed:
        allowed = max_joint_speed / peaks[worst]
        raise TrajectoryError(f"{traj.joints[worst]} would reach {math.degrees(peaks[worst] * speed):.0f} deg/s at "
                              f"speed {speed:g}, above the {math.degrees(max_joint_speed):.0f} deg/s limit; "
                              f"use speed <= {allowed:.2f}")
    return Plan(traj=traj, index=index, hold=list(start), speed=speed, loops=loops, limits=list(limits))
