"""Arm worker: the one process that talks to the robot.

It runs a fixed-rate loop (``station.loop_hz``). While its SDK session does not hold the arm it reads
every joint at ``station.idle_hz`` (idle, recording, fault, recovery); while a run is active the
SDK's own control loop drives the motors and this loop feeds it interpolated trajectory targets,
applies the station's stop rules and writes the run log. Slow SDK calls (enable, return to rest,
release, clear faults, connect) run on a helper thread so state keeps streaming while they work.
Commands and state go over ipc.Server.

States: offline (no connection to the robot; retried read-only), idle (every motor reports torque
off), recording (torque off, sampling a hand-guided motion), running (phases enabling, approach,
playing), stopping (returning to rest), fault (torque off, a fault to acknowledge), recovery (torque
on or unconfirmed outside a run: the arm could not be verified at rest, a torque-off the motors did
not confirm, or motors found holding: stop retries, release drops the arm).

Torque goes off only at the folded rest pose: every stop drives the arm to ``robot.rest_pose_deg``
and releases only when a fresh reading has every rest joint within ``robot.rest_tolerance_deg``.
Torque counts as off only when every motor's own latest reply reports reset (disabled) mode;
nothing else (the SDK's lifecycle, an acknowledged disable, any other mode) is taken as proof.

SIGTERM / SIGINT stop gracefully: a run comes to rest first, and a held arm waits for an operator.
Nothing here ever exits while the arm may be holding unless the process is killed.
"""

from __future__ import annotations

import argparse
import collections
import faulthandler
import fcntl
import logging
import math
import os
import re
import secrets
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from . import config as config_mod
from . import ipc, robots
from .robots import Robot, Sample
from .runlog import RunLog, free_bytes, new_run_id
from .trajectory import (DEFAULT_NAME, Plan, Recorder, TrajectoryError, TrajectoryStore, check_name,
                         make_plan)

log = logging.getLogger("makermods_station.worker")

FRESH_S = 0.5            # readings older than this do not count (start checks, torque state)
FEEDBACK_LOST_S = 0.5    # torque off: a motor silent this long takes the station offline (then reconnects)
RECORD_GAP_S = 0.25      # a recording is aborted when a joint's reading gets this old
TEMP_STALE_S = 0.5       # running: no fresh temperature from a joint for this long stops the run
APPROACH_EXTRA_S = 3.0   # time allowed beyond 1.5 × distance / approach speed
SHUTDOWN_NOTE_S = 15.0   # how often a shutdown waiting on a holding arm says so
REQUESTS_KEPT = 200      # outcomes of commands sent with a request_id
REQUEST_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
READ_STATES = ("idle", "recording", "fault", "recovery")


class CommandFailed(Exception):
    def __init__(self, code: int, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def conflict(msg: str) -> CommandFailed:
    return CommandFailed(409, msg)


class _Op:
    """One slow robot call on a helper thread; its completion is handled on the worker loop."""

    def __init__(self, name: str, fn: Callable[[], Any], done: Callable[[Any, Optional[BaseException]], None]):
        self.name, self.fn, self.on_done = name, fn, done
        self.result: Any = None
        self.error: Optional[BaseException] = None
        self.finished = threading.Event()
        self.thread = threading.Thread(target=self._run, name=f"station-{name}", daemon=True)
        self.thread.start()

    def _run(self) -> None:
        try:
            self.result = self.fn()
        except BaseException as e:   # reported on the worker loop
            self.error = e
        finally:
            self.finished.set()


class EnableGate(threading.Event):
    """The ``cancel`` event handed to the robot's enable(), which checks it before every enable
    frame. It also counts as set once ``check()`` gives a reason (the request deadline, the API
    heartbeat, the arm off its rest pose), so those hold at the moment torque comes on."""

    def __init__(self):
        super().__init__()
        self.check: Callable[[], Optional[str]] = lambda: None
        self.reason: Optional[str] = None

    def cancel(self, reason: str) -> None:
        if self.reason is None:
            self.reason = reason
        self.set()

    def is_set(self) -> bool:
        if super().is_set():
            return True
        reason = self.check()
        if reason:
            self.cancel(reason)
            return True
        return False


class StallWatch:
    """A joint that is commanded away from where it is, barely moves and pushes, for a while."""

    def __init__(self, cfg: config_mod.StallConfig, joint_names: list[str]):
        self.cfg = cfg
        self.watch = [n not in cfg.exclude for n in joint_names]
        self.names = joint_names
        self.since: list[Optional[float]] = [None] * len(joint_names)

    def reset(self) -> None:
        self.since = [None] * len(self.names)

    def update(self, now: float, s: Sample) -> Optional[str]:
        if not self.cfg.enabled:
            return None
        err_lim = math.radians(self.cfg.error_deg)
        vel_lim = math.radians(self.cfg.velocity_deg_s)
        for i, watched in enumerate(self.watch):
            if not watched:
                continue
            err, vel, tau = s.cmd[i] - s.q[i], s.dq[i], s.tau[i]
            candidate = (all(math.isfinite(v) for v in (err, vel, tau)) and abs(err) >= err_lim
                         and abs(vel) <= vel_lim and abs(tau) >= self.cfg.torque_nm and s.feedback_age[i] < 0.15)
            if not candidate:
                self.since[i] = None
                continue
            if self.since[i] is None:
                self.since[i] = now
            elif now - self.since[i] >= self.cfg.persistence_s:
                return (f"stall: {self.names[i]} {math.degrees(err):+.1f} deg from its command, "
                        f"{math.degrees(vel):+.1f} deg/s, {tau:+.2f} N·m for {self.cfg.persistence_s:g} s")
        return None


@dataclass
class Run:
    id: str
    plan: Plan
    log: RunLog
    phase: str = "enabling"
    loops_done: int = 0
    t0: float = 0.0
    approach_target: list[float] = field(default_factory=list)
    approach_deadline: float = 0.0
    stop_requested: Optional[str] = None
    stop_reason: Optional[str] = None
    fault: bool = False
    cancel: EnableGate = field(default_factory=EnableGate)   # aborts an enable in progress
    started: float = field(default_factory=time.monotonic)


def _r(values: list[float], digits: int = 5) -> list[Optional[float]]:
    return [round(v, digits) if math.isfinite(v) else None for v in values]


class Worker:
    def __init__(self, cfg: config_mod.StationConfig, robot: Robot,
                 publish: Optional[Callable[[dict, bool], None]] = None):
        self.cfg = cfg
        self.robot = robot
        self.publish = publish or (lambda obj, droppable: None)
        self.store = TrajectoryStore(cfg.trajectories_dir)
        self.names = list(robot.joint_names)
        self.state = "offline"
        self.message = "connecting"
        self.fault_text: Optional[str] = None
        self.connected = False
        self.torque = "unknown"          # on | off | unknown, refreshed every step
        self.op: Optional[_Op] = None
        self.run: Optional[Run] = None
        self.last_run: Optional[dict] = None
        self.recorder: Optional[Recorder] = None
        self.last_recording: Optional[dict] = None
        self.sample: Optional[Sample] = None
        self.stall = StallWatch(cfg.stall, self.names)
        self.rest = self._rest_pose()
        self.rest_tol = math.radians(cfg.robot.rest_tolerance_deg)
        self.watchdog_ms: dict[str, Optional[float]] = {}
        self.control_stall: Optional[str] = None
        self.api_watchdog = False         # serve() turns it on: a run needs the API process alive
        self.api_seen = time.monotonic()
        self.requests: collections.OrderedDict[str, dict] = collections.OrderedDict()
        self.seq = 0
        self.loop_hz = 0.0
        self.worker_hz = 0.0
        self.gap_ms = 0.0
        self._reads = 0
        self._steps = 0
        self._ticks0 = 0
        self._rate_t = time.monotonic()
        self._torque_at_window_start = False
        self._log_period = 1.0 / cfg.log_hz
        self._read_period = 1.0 / cfg.idle_hz
        self._next_read = 0.0
        self._next_log = 0.0
        self._next_connect = 0.0
        self._last_status: Optional[tuple] = None
        self._last_status_push = 0.0
        self._next_shutdown_note = 0.0
        self._errors = 0
        self._deadline: Optional[float] = None    # of the start command being handled
        self._recovery_pending: Optional[str] = None   # recovery that went offline: kept until torque is off
        self.shutdown_requested = False
        self.waiting = False             # shutting down, but the arm may hold: waiting for an operator
        self.done = False

    def _rest_pose(self) -> dict[str, float]:
        """The folded pose (rad) a run starts from and every stop returns to before torque off."""
        own = self.cfg.robot.rest_pose_deg
        pose = {n: math.radians(v) for n, v in own.items()} if own is not None else dict(self.robot.rest_pose)
        unknown = [n for n in pose if n not in self.names]
        if unknown:
            raise ValueError(f"robot.rest_pose_deg: {unknown} are not joints of this robot ({self.names})")
        tol = math.radians(self.cfg.robot.rest_tolerance_deg)
        for n, q in pose.items():
            lo, hi = self.robot.limits[self.names.index(n)]
            if abs(min(hi, max(lo, q)) - q) > tol:
                raise ValueError(f"robot.rest_pose_deg: {n} {math.degrees(q):g}° is more than "
                                 f"{math.degrees(tol):g}° outside its limits; the arm could never be released there")
        return pose

    # ── helpers ──
    def _start_op(self, name: str, fn: Callable[[], Any], done: Callable[[Any, Optional[BaseException]], None]) -> None:
        assert self.op is None, f"{self.op.name} still running"
        self.op = _Op(name, fn, done)

    @property
    def busy(self) -> bool:
        return self.op is not None

    @property
    def owned(self) -> bool:
        """This worker's SDK session holds the arm (its control loop sends the commands)."""
        return self.connected and self.robot.torque_owned

    def _confirm_read(self) -> None:
        """On an op thread after a torque-off: fresh replies, so the motors' own torque state is current."""
        if self.connected and not self.robot.torque_owned:
            try:
                self.robot.read_idle()
            except Exception as e:
                log.warning("confirmation read failed: %s", e)

    def _torque_state(self) -> str:
        if not self.connected:
            return "unknown"
        if self.robot.torque_owned:
            return "on"
        report = self.robot.torque_report(FRESH_S)
        if "on" in report:
            return "on"
        acked = set(self.robot.disable_acked)
        for name, r in zip(self.names, report):
            if r == "off":
                continue
            # Old firmware reports no mode: with the override, an acknowledged torque-off this session
            # sent (and no enable since) stands in for it; never just "nothing reported".
            if r == "unreported" and self.cfg.robot.allow_unreported_torque and name in acked:
                continue
            return "unknown"
        return "off"

    def _not_off(self) -> list[str]:
        """Joints whose motor does not freshly report torque off, with what it reports."""
        if not self.connected:
            return list(self.names)
        return [f"{n} ({r})" for n, r in zip(self.names, self.robot.torque_report(FRESH_S)) if r != "off"]

    def start(self) -> None:
        self._connect()

    def _connect(self, clear_faults: bool = False) -> None:
        self.state = "offline"

        def connect():
            self.robot.connect(clear_faults=clear_faults)
            try:
                self.watchdog_ms = self.robot.read_watchdogs()
            except Exception as e:
                log.warning("motor watchdog read failed: %s", e)

        self._start_op("connect", connect, self._connect_done)

    def _connect_done(self, _result, err: Optional[BaseException]) -> None:
        if err is not None:
            self.connected = False
            text = f"connect failed: {err}"
            if text != self.message:
                log.error("%s", text)
            self.state, self.message = "offline", text
            self._next_connect = time.monotonic() + self.cfg.reconnect_s
            return
        self.connected = True
        self.message = ""
        log.info("robot connected (%s, %d joints); motor watchdogs (ms): %s", self.robot.type, len(self.names),
                 self.watchdog_ms)
        try:
            self._after_connect()
        except Exception as e:   # the motors may be powered: never offline, where stop and release are refused
            log.exception("checking the motors after connecting failed")
            self._recovery_pending = None
            self._enter_recovery(f"checking the motors after connecting failed ({e}); they may be holding. "
                                 "Support the arm, then release; or cut motor power")

    def _after_connect(self) -> None:
        self.sample = self.robot.sample()
        torque = self._torque_state()
        pending, self._recovery_pending = self._recovery_pending, None
        if torque == "off" and pending:
            self.state = "fault"
            self.fault_text = (f"torque is off after reconnecting (was in recovery: {pending}); check the arm, "
                               "then clear faults to continue")
            log.warning("%s", self.fault_text)
        elif torque == "off":
            faulted = self._faulted()
            self.state, self.fault_text = ("fault", faulted) if faulted else ("idle", None)
        elif pending:
            self._enter_recovery(f"{pending}; after reconnecting, torque is {torque} on {', '.join(self._not_off())}")
        else:
            self._enter_recovery(f"after connecting, torque is {torque} on {', '.join(self._not_off())} "
                                 "(a session this station does not own). Support the arm, then release; "
                                 "or cut motor power")

    def _faulted(self) -> Optional[str]:
        s = self.robot.sample()
        faulted = [f"{n}: {f}" for n, f in zip(self.names, s.faults) if f]
        return "; ".join(faulted) or None

    def _enter_recovery(self, text: str) -> None:
        if self.state != "recovery" or self.fault_text != text:
            log.error("recovery: %s", text)
        self.state, self.fault_text = "recovery", text

    # ── status ──
    def status(self) -> dict:
        r = self.run
        run = None
        if r is not None:
            run = {"id": r.id, "trajectory": r.plan.traj.name, "loops": r.plan.loops, "speed": r.plan.speed,
                   "loop": r.loops_done, "loop_seconds": round(r.plan.loop_seconds, 3),
                   "elapsed_s": round(time.monotonic() - r.started, 2), "stop_reason": r.stop_reason}
        rec = None
        if self.recorder is not None:
            rec = {"name": self.recorder.name, "samples": len(self.recorder.t),
                   "elapsed_s": round(self.recorder.elapsed, 2), "max_s": self.cfg.max_recording_s}
        last = None
        if self.last_run is not None:
            last = {k: self.last_run.get(k) for k in ("id", "trajectory", "loops_completed", "stop_reason", "result")}
        feedback = None
        control = None
        if self.connected:
            ages = self.sample.feedback_age if self.sample is not None else [math.inf] * len(self.names)
            finite = [a for a in ages if math.isfinite(a)]
            feedback = {"max_age_ms": round(max(finite) * 1e3, 1) if len(finite) == len(ages) else None,
                        "stale": [n for n, a in zip(self.names, ages) if not a < FRESH_S],
                        "torque": dict(zip(self.names, self.robot.torque_report(FRESH_S)))}
            if self.owned:
                age = self.robot.tick_age()
                control = {"tick_age_ms": round(age * 1e3, 1) if math.isfinite(age) else None,
                           "stalled": self.control_stall}
        return {"state": self.state, "phase": r.phase if r is not None else None,
                "torque": self.torque, "busy": self.op.name if self.op else None,
                "loop_hz": round(self.loop_hz, 1), "loop_gap_max_ms": round(self.gap_ms, 1),
                "worker_hz": round(self.worker_hz, 1), "fault": self.fault_text, "message": self.message,
                "run": run, "last_run": last, "recording": rec, "last_recording": self.last_recording,
                "feedback": feedback, "control": control, "shutting_down": self.shutdown_requested,
                "robot": {"type": self.robot.type, "joints": self.names, "connected": self.connected,
                          "limits": [[round(lo, 5), round(hi, 5)] for lo, hi in self.robot.limits],
                          "watchdog_ms": self.watchdog_ms}}

    def _status_key(self) -> tuple:
        r = self.run
        stale = tuple(n for n, a in zip(self.names, self.sample.feedback_age) if not a < FRESH_S) \
            if self.connected and self.sample is not None else None
        return (self.state, r.phase if r else None, r.loops_done if r else None, self.fault_text, self.message,
                self.op.name if self.op else None, self.torque, self.recorder is not None,
                self.last_run.get("id") if self.last_run else None, stale, self.control_stall,
                self.shutdown_requested, self.connected)

    def _push_status(self, now: float) -> None:
        key = self._status_key()
        if key != self._last_status or now - self._last_status_push >= 1.0:
            self._last_status = key
            self._last_status_push = now
            self.publish({"type": "status", **self.status()}, False)

    # ── the loop ──
    def step(self, now: Optional[float] = None) -> None:
        now = time.monotonic() if now is None else now
        self._steps += 1
        op = self.op
        if op is not None and op.finished.is_set():
            self.op = None
            op.on_done(op.result, op.error)
        if (self.connected and self.op is None and not self.robot.torque_owned and now >= self._next_read
                and self.state in READ_STATES):
            self._next_read = max(self._next_read + self._read_period, now - self._read_period)
            try:
                self.robot.read_idle()
            except Exception as e:   # a transport error: the feedback-age check decides
                log.debug("idle read failed: %s", e)
            self._reads += 1
        if self.connected:
            s = self.sample = self.robot.sample()
            if not self.robot.torque_owned and self.op is None and self.state in READ_STATES:
                lost = [n for n, a in zip(self.names, s.feedback_age) if not a < FEEDBACK_LOST_S]
                if lost:
                    self._feedback_lost(now, lost)
                else:
                    self._check_torque_off(now, s)
        if self.connected:
            if self.owned and self.op is None:
                self._check_control(now)
            if self.run is not None and self.state == "running" and self.op is None:
                self._run_step(now, s)
            if self.run is not None and now >= self._next_log:
                self._next_log = max(self._next_log + self._log_period, now - self._log_period)
                self.run.log.row(s, self.robot.ticks, self.run.phase, self.run.loops_done)
            self.seq += 1
            self.publish({"type": "sample", "seq": self.seq, "t": round(time.time(), 4), "q": _r(s.q),
                          "dq": _r(s.dq), "tau": _r(s.tau, 3), "temp": _r(s.temp, 1), "cmd": _r(s.cmd),
                          "faults": s.faults, "age": _r(s.feedback_age, 3),
                          "stale": any(not a < FRESH_S for a in s.feedback_age)}, True)
        elif (self.state == "offline" and self.op is None and not self.shutdown_requested
              and now >= self._next_connect):
            self._connect()
        self.torque = self._torque_state()
        if now - self._rate_t >= 1.0:
            self._rates(now)
        if self.shutdown_requested:
            self._shutdown_step()
        self._push_status(now)

    def on_error(self, e: Exception) -> None:
        """An exception escaped step(): log it, and bring a run to rest. Never releases torque."""
        self._errors += 1
        if self._errors <= 3 or self._errors % 100 == 0:
            log.exception("worker step failed (%d so far)", self._errors)
        reason = f"internal error: {e}"
        try:
            if self.run is not None and self.state == "running" and self.op is None:
                self._begin_stop(reason, fault=True)
            elif self.run is not None and self.state == "running":
                self.run.stop_requested = self.run.stop_requested or reason
                self.run.cancel.cancel(self.run.stop_requested)
            elif self.op is None and self._half_settled():
                self._abandon_run(reason)
            elif self.connected and self.state == "offline":
                self._enter_recovery(f"{reason}; the motors may be holding. Support the arm, then release; "
                                     "or cut motor power")
        except Exception:
            log.exception("could not settle after an internal error")
            self._abandon_run(reason)

    def _half_settled(self) -> bool:
        """A state that needs an op behind it but has none (a completion failed part-way), or a
        held arm outside a run or recovery."""
        return self.state == "stopping" or (self.owned and self.state not in ("running", "recovery"))

    def _abandon_run(self, reason: str) -> None:
        """Recovery, first; then close what is left of a run. stop and release work from here."""
        r, self.run = self.run, None
        self._enter_recovery(f"{reason}; the arm may be holding: stop retries the return to rest, release "
                             "drops it (support it first)")
        if r is not None:
            try:
                self.last_run = r.log.close(reason, "unknown", self.robot.sample(), self.robot.ticks, r.loops_done)
            except Exception:
                log.exception("run %s: closing the run log failed", r.id)

    def _feedback_lost(self, now: float, lost: list[str]) -> None:
        text = (f"no feedback from {', '.join(lost)} for {FEEDBACK_LOST_S:g} s: check motor power and the "
                "CAN cable; reconnecting (read-only)")
        log.error("%s", text)
        if self.recorder is not None:
            self._abort_recording(f"feedback lost from {', '.join(lost)}")
        try:
            self.robot.disconnect()
        except Exception as e:
            log.error("disconnect failed: %s", e)
        self.connected = False
        # Silence is not torque off: a recovery stays pending until a reconnect shows every motor off.
        self._recovery_pending = self.fault_text if self.state == "recovery" else None
        self.state, self.message, self.fault_text = "offline", text, None
        self._next_connect = now + self.cfg.reconnect_s

    def _check_torque_off(self, now: float, s: Sample) -> None:
        """Torque-off states, every step: torque must stay confirmed off; faults show; recordings sample."""
        torque = self._torque_state()
        if self.state == "recovery":
            if torque == "off":
                self.state = "fault"
                self.fault_text = (f"torque went off ({self.fault_text}); check the arm, then clear faults "
                                   "to continue")
                log.warning("%s", self.fault_text)
            return
        if torque != "off":
            if self.recorder is not None:
                self._abort_recording(f"torque is {torque}")
            self._enter_recovery(f"torque is {torque} on {', '.join(self._not_off())} while the station had it "
                                 "off. Support the arm, then release; or cut motor power")
            return
        if self.state == "idle":
            faulted = self._faulted()
            if faulted:
                self.state, self.fault_text = "fault", faulted
        elif self.state == "recording":
            gap = self._recording_gap(now, s)
            if gap:
                self._abort_recording(gap)
                return
            self.recorder.add(now, s.q)
            if self.recorder.elapsed >= self.cfg.max_recording_s:
                try:
                    self._finish_recording(f"reached the {self.cfg.max_recording_s:g} s limit")
                except CommandFailed as e:
                    log.warning("%s", e.message)

    def _recording_gap(self, now: float, s: Sample) -> Optional[str]:
        """Why the recording has a hole (a joint without readings, or no usable sample for a while), or None."""
        stale = [n for n, a in zip(self.names, s.feedback_age) if not a < RECORD_GAP_S]
        if stale:
            return f"no reading from {', '.join(stale)} for {RECORD_GAP_S:g} s"
        paused = now - self.recorder.last
        if paused > RECORD_GAP_S:   # fresh readings now, but nothing usable sampled in between
            return f"no usable sample for {paused:.2f} s"
        return None

    def _check_control(self, now: float) -> None:
        """While the SDK holds the arm its control loop must keep running: without commands the
        Maker Arm Pro's J2/J3 drop torque after ~200 ms. A pause that has already ended counts too (latched by
        the loop: the worker may have been paused with it)."""
        overrun = self.robot.take_overrun()
        age = self.robot.tick_age()
        if overrun:
            self._control_stalled(f"control loop paused: {overrun * 1e3:.0f} ms between iterations")
        if age > self.robot.tick_stall_s:
            self._control_stalled(f"control loop stalled: no iteration for {age * 1e3:.0f} ms")

    def _control_stalled(self, what: str) -> None:
        if self.control_stall is None:
            self.control_stall = f"{what} (J2/J3 drop torque ~200 ms after commands stop)"
            log.error("%s", self.control_stall)
            if self.state == "recovery":
                self.fault_text = f"{self.fault_text}; {self.control_stall}"

    def _send(self, q: list[float], speed: float) -> bool:
        """A waypoint, unless the control loop paused since the last check (decided by the robot
        atomically with the submission): then nothing is sent and the run stops."""
        refused = self.robot.command(q, speed)
        if refused is None:
            return True
        if refused.startswith("control loop"):
            self._control_stalled(refused)
        self._begin_stop(self.control_stall or refused, fault=True)
        return False

    def _rates(self, now: float) -> None:
        dt = now - self._rate_t
        ticks = self.robot.ticks
        gap = self.robot.tick_gap_max()
        torque = self.owned
        whole_window = torque and self._torque_at_window_start
        self._torque_at_window_start = torque
        if torque:
            self.loop_hz = (ticks - self._ticks0) / dt
            self.gap_ms = gap * 1e3
        else:
            self.loop_hz = self._reads / dt
            self.gap_ms = 0.0
        self.worker_hz = self._steps / dt
        self._ticks0, self._reads, self._steps, self._rate_t = ticks, 0, 0, now
        if self.run is not None and whole_window and self.run.phase in ("approach", "playing"):
            self.run.log.rate(self.loop_hz, gap)

    # ── runs ──
    def _temp_limit(self, i: int) -> float:
        own = self.robot.temp_limits[i]
        return min(self.cfg.limits.max_temp_c, own if own is not None else math.inf)

    def _temperature_problem(self, s: Sample, max_age: float) -> Optional[str]:
        for i, name in enumerate(self.names):
            temp = s.temp[i]
            if not (s.feedback_age[i] < max_age and math.isfinite(temp)):
                return f"temperature: no fresh reading from {name}"
            limit = self._temp_limit(i)
            if temp >= limit:
                return f"temperature: {name} {temp:.1f} °C >= {limit:g} °C"
        return None

    def _run_blocker(self, now: float, s: Sample) -> Optional[tuple[str, bool]]:
        """Why the active run must stop now (reason, is a fault), or None."""
        r = self.run
        fault = self.robot.fault
        if fault:
            return f"fault: {fault}", True
        if r.stop_requested:
            return r.stop_requested, False
        if self.control_stall:
            return self.control_stall, True
        if r.log.failed:
            return f"run log failed ({r.log.failed})", False
        lost = self._api_lost(now)
        if lost:
            return lost, False
        hot = self._temperature_problem(s, TEMP_STALE_S)
        if hot:
            return hot, False
        return None

    def _run_step(self, now: float, s: Sample) -> None:
        r = self.run
        blocker = self._run_blocker(now, s)
        if blocker:
            self._begin_stop(*blocker)
            return
        lim = self.cfg.limits
        if r.phase == "approach":
            tol = math.radians(lim.approach_tolerance_deg)
            arrived = True
            for k in r.plan.index:
                lo, hi = self.robot.limits[k]
                goal = min(hi, max(lo, r.approach_target[k]))
                if not (math.isfinite(s.q[k]) and abs(s.q[k] - goal) <= tol):
                    arrived = False
                    break
            if arrived:
                r.phase, r.t0 = "playing", now
                self.stall.reset()
            elif now > r.approach_deadline:
                self._begin_stop("approach timeout: the arm did not reach the first waypoint")
                return
            else:
                stalled = self.stall.update(now, s)
                if stalled:
                    self._begin_stop(stalled)
                    return
        if r.phase == "playing":
            t = now - r.t0
            plan = r.plan
            if t >= plan.loop_seconds:
                r.loops_done += 1
                r.log.update(loops_completed=r.loops_done)
                if plan.loops is not None and r.loops_done >= plan.loops:
                    if self._send(plan.pose(plan.loop_seconds), math.radians(lim.max_joint_speed_deg_s)):
                        self._begin_stop(f"completed {r.loops_done} loop{'s' if r.loops_done != 1 else ''}")
                    return
                if plan.seamless:
                    r.t0 += plan.loop_seconds
                    t -= plan.loop_seconds
                else:
                    self._approach(now)
                    return
            if not self._send(plan.pose(t), math.radians(lim.max_joint_speed_deg_s)):
                return
            stalled = self.stall.update(now, s)
            if stalled:
                self._begin_stop(stalled)

    def _approach(self, now: float) -> None:
        r = self.run
        s = self.robot.sample()
        target = r.plan.first()
        speed = math.radians(self.cfg.limits.approach_speed_deg_s)
        dist = max((abs(target[k] - s.q[k]) for k in r.plan.index if math.isfinite(s.q[k])), default=0.0)
        r.phase = "approach"
        r.approach_target = target
        r.approach_deadline = now + 1.5 * dist / speed + APPROACH_EXTRA_S
        self.stall.reset()
        self._send(target, speed)

    def _begin_stop(self, reason: str, fault: bool = False) -> None:
        r = self.run
        log.info("run %s stopping: %s", r.id, reason)
        r.stop_reason, r.fault = reason, fault
        r.phase = "returning"
        self.state = "stopping"
        self._start_op("stop", self._park, self._stop_done)

    def _park(self) -> Optional[str]:
        """On an op thread: to the folded rest pose, torque off only if verified there (else holds)."""
        try:
            return self.robot.return_and_release(self.rest, self.rest_tol)
        finally:
            self._confirm_read()

    def _stop_done(self, holding: Optional[str], err: Optional[BaseException]) -> None:
        r = self.run
        reason = r.stop_reason or "stopped"
        if err is not None:
            log.error("return to rest failed: %s", err)
            holding = f"the return to rest failed ({err})"
        if holding:
            log.error("run %s: the arm holds: %s", r.id, holding)
        self._finish_run(reason, r.fault, "holding" if holding else "rest", holding)

    def _finish_run(self, reason: str, fault: bool, verified: str, holding: Optional[str] = None) -> None:
        """Settle the state, then close the run's log; ``verified`` is the result if torque is
        confirmed off. The state comes first so a failing log never strands a holding arm."""
        r, self.run = self.run, None
        self._settle(reason, fault, holding)
        if self.owned:
            result = "holding"
        elif self.state == "recovery":
            result = "torque unconfirmed"
        else:
            result = "released" if verified == "holding" else verified   # off, but not a verified return
        try:
            self.last_run = r.log.close(reason, result, self.robot.sample(), self.robot.ticks, r.loops_done)
        except Exception as e:
            log.exception("run %s: closing the run log failed", r.id)
            self.last_run = {"id": r.id, "trajectory": r.plan.traj.name, "loops_completed": r.loops_done,
                             "stop_reason": reason, "result": result, "log_error": str(e)}

    def _settle(self, reason: str, fault: bool, holding: Optional[str] = None) -> None:
        """After motion or a torque-off: recovery unless every motor confirms torque off."""
        try:
            self._settle_checked(reason, fault, holding)
        except Exception as e:
            log.exception("settling after %s failed", reason)
            self._enter_recovery(f"{reason}; the torque state could not be read ({e})")

    def _settle_checked(self, reason: str, fault: bool, holding: Optional[str]) -> None:
        if self.owned:
            self._enter_recovery(f"{reason}; the arm is holding: {holding or 'not verified at rest'}. "
                                 "Retry with stop, or support the arm and release")
            return
        torque = self._torque_state()
        if torque != "off":
            self._enter_recovery(f"{reason}; torque off is not confirmed on {', '.join(self._not_off())}. "
                                 "Support the arm and release again, or cut motor power")
            return
        faulted = self._faulted()
        if fault or faulted:
            self.state, self.fault_text = "fault", reason if fault else faulted
        else:
            self.state, self.fault_text = "idle", None

    # ── commands ──
    def handle(self, cmd: str, args: dict) -> Any:
        args = dict(args)
        request_id = args.pop("request_id", None)
        deadline = args.pop("deadline", None)
        fn = getattr(self, f"cmd_{cmd.replace('/', '_')}", None)
        if fn is None:
            raise CommandFailed(404, f"unknown command {cmd!r}")
        if request_id is not None and not (isinstance(request_id, str) and REQUEST_ID_RE.match(request_id)):
            raise CommandFailed(400, "request_id: 1-64 letters, digits, '_' or '-'")
        try:
            if deadline is not None:
                deadline = float(deadline)
                if not time.monotonic() <= deadline:
                    raise CommandFailed(408, f"{cmd} expired before the worker reached it; nothing was done")
            self._deadline = deadline
            try:
                data = fn(**args)
            finally:
                self._deadline = None
        except CommandFailed as e:
            self._record(request_id, cmd, {"ok": False, "code": e.code, "error": e.message})
            raise
        self._record(request_id, cmd, {"ok": True, "data": data})
        return data

    def _record(self, request_id: Optional[str], cmd: str, outcome: dict) -> None:
        if request_id is None:
            return
        self.requests[request_id] = {"request_id": request_id, "cmd": cmd, "at": round(time.time(), 3), **outcome}
        self.requests.move_to_end(request_id)
        while len(self.requests) > REQUESTS_KEPT:
            self.requests.popitem(last=False)

    def cmd_request(self, id: str) -> dict:   # noqa: A002 (request_id is taken by handle())
        out = self.requests.get(id)
        if out is None:
            raise CommandFailed(404, f"no outcome for request {id!r} (never received, or too old)")
        return out

    def api_heartbeat(self) -> None:
        self.api_seen = time.monotonic()

    def _need(self, *states: str, during_shutdown: bool = False) -> None:
        if self.state not in states:
            raise conflict(f"the station is {self.state}; this needs {' or '.join(states)}")
        if self.op is not None:
            raise conflict(f"busy ({self.op.name}); try again shortly")
        if self.shutdown_requested and not during_shutdown:
            raise conflict("the station is shutting down")

    def _need_torque_off(self, what: str) -> None:
        if self.torque != "off" or self._torque_state() != "off":
            raise conflict(f"{what} needs every motor to report torque off; not confirmed on "
                           f"{', '.join(self._not_off())}")

    def cmd_status(self) -> dict:
        return self.status()

    def cmd_state(self) -> dict:
        s = self.sample
        if s is None or not self.connected:
            raise CommandFailed(503, "no reading: the robot is not connected")
        return {"t": time.time(), "seq": self.seq, "joints": [
            {"name": n, "q": _r([s.q[i]])[0], "dq": _r([s.dq[i]])[0], "tau": _r([s.tau[i]], 3)[0],
             "temp": _r([s.temp[i]], 1)[0], "cmd": _r([s.cmd[i]])[0], "fault": s.faults[i],
             "feedback_age_s": round(s.feedback_age[i], 3) if math.isfinite(s.feedback_age[i]) else None}
            for i, n in enumerate(self.names)]}

    def cmd_run(self, trajectory: str = DEFAULT_NAME, loops: Optional[int] = None, speed: float = 1.0) -> dict:
        self._need("idle")
        self._need_torque_off("a run")
        try:
            traj = self.store.load(trajectory)
        except KeyError:
            raise CommandFailed(404, f"no trajectory {trajectory!r}") from None
        except TrajectoryError as e:
            raise CommandFailed(422, str(e)) from None
        s = self.robot.sample()
        stale = [n for n, age in zip(self.names, s.feedback_age) if not age < FRESH_S]
        if stale:
            raise conflict(f"no fresh reading from {', '.join(stale)}: check motor power")
        hot = self._temperature_problem(s, FRESH_S)
        if hot:
            raise conflict(f"too hot to start ({hot}); let it cool")
        away = self._away_from_rest(s.q)
        if away:
            raise conflict(self._not_at_rest(away))
        lim = self.cfg.limits
        try:
            plan = make_plan(traj, self.names, self.robot.limits, s.q, speed, loops, lim.max_speed,
                             math.radians(lim.max_joint_speed_deg_s), 1.0 / self.cfg.loop_hz)
        except (TrajectoryError, TypeError, ValueError) as e:
            raise CommandFailed(422, str(e)) from None
        speed = plan.speed
        try:
            free = free_bytes(self.cfg.runs_dir)
        except OSError as e:
            raise CommandFailed(507, f"cannot check the runs directory: {e}") from None
        if free < self.cfg.min_free_mb * 1e6:
            raise CommandFailed(507, f"only {free / 1e6:.0f} MB free for run logs (station.min_free_mb is "
                                     f"{self.cfg.min_free_mb:g}); free some space")
        rid = new_run_id(self.cfg.runs_dir)
        try:
            runlog = RunLog(self.cfg.runs_dir, rid, self.names,
                            {"trajectory": traj.name, "loops": loops, "speed": speed, "robot": self.robot.type,
                             "limits": {"max_temp_c": lim.max_temp_c,
                                        "joint_temp_c": {n: self._temp_limit(i) for i, n in enumerate(self.names)}},
                             "watchdog_ms": self.watchdog_ms},
                            max_bytes=self.cfg.run_log_max_mb * 1e6, min_free_bytes=self.cfg.min_free_mb * 1e6 / 2)
        except OSError as e:
            raise CommandFailed(507, f"cannot write the run log: {e}") from None
        deadline = self._deadline
        if deadline is not None and time.monotonic() > deadline:
            try:
                runlog.close("the start request expired during the start checks", "not started", s, 0, 0)
            except Exception:
                log.exception("run %s: closing the run log failed", rid)
            raise CommandFailed(408, "run expired during the start checks (slow disk?); nothing was done")
        r = self.run = Run(id=rid, plan=plan, log=runlog)
        self.state, self.fault_text, self.message = "running", None, ""
        self.stall.reset()
        self.control_stall = None
        self._next_log = 0.0
        approach = math.radians(lim.approach_speed_deg_s)
        r.cancel.check = lambda: self._enable_problem(r, deadline)

        def enable():
            try:
                try:
                    self.watchdog_ms = self.robot.read_watchdogs()   # read-only, before torque comes on
                except Exception as e:
                    log.warning("motor watchdog read failed: %s", e)
                if not self.robot.read_idle():   # a fresh reading for the gate, right before the enable
                    raise RuntimeError("not every motor answered the reading right before torque on")
                if r.cancel.is_set():
                    raise RuntimeError(r.cancel.reason)
                self.robot.enable(speed=approach, cancel=r.cancel)   # checks the gate before every frame
            finally:
                self._confirm_read()

        self._start_op("enable", enable, self._enable_done)
        log.info("run %s: %s, loops=%s, speed=%g", rid, traj.name, loops, speed)
        return {"run_id": rid, "trajectory": traj.name, "loops": loops, "speed": speed,
                "loop_seconds": round(plan.loop_seconds, 3)}

    def _away_from_rest(self, q: list[float]) -> Optional[str]:
        """The rest joints of pose ``q`` outside the rest envelope, or None."""
        away = [f"{n} {math.degrees(q[self.names.index(n)]):+.1f}°" for n, rest in self.rest.items()
                if not abs(q[self.names.index(n)] - rest) <= self.rest_tol]
        return ", ".join(away) or None

    def _not_at_rest(self, away: str) -> str:
        return (f"the arm is not at its rest pose ({away}; rest within {self.cfg.robot.rest_tolerance_deg:g}°): "
                "a run starts only from rest. Put the arm at rest first")

    def _api_lost(self, now: float) -> Optional[str]:
        if self.api_watchdog and now - self.api_seen > self.cfg.api_grace_s:
            return f"the API process was silent for {now - self.api_seen:.1f} s"
        return None

    def _enable_problem(self, r: Run, deadline: Optional[float]) -> Optional[str]:
        """The enable gate, checked by the robot before every enable frame: a reason not to turn
        torque on, or None. Uses only what was received: the deadline, the API's own heartbeats
        and the latest motor replies."""
        now = time.monotonic()
        if r.stop_requested:
            return r.stop_requested
        if deadline is not None and now > deadline:
            return "the start request expired before torque came on"
        lost = self._api_lost(now)
        if lost:
            return lost
        s = self.robot.sample()
        stale = [n for n in self.rest if not s.feedback_age[self.names.index(n)] < FRESH_S]
        if stale:
            return f"no fresh reading from {', '.join(stale)} before torque came on"
        away = self._away_from_rest(s.q)
        return f"the arm left its rest pose before torque came on ({away})" if away else None

    def _enable_done(self, _result, err: Optional[BaseException]) -> None:
        r = self.run
        if err is not None:
            reason = r.cancel.reason or r.stop_requested
            (log.info if reason else log.error)("run %s: %s", r.id, reason or f"enable failed: {err}")
            self._finish_run(reason or f"enable failed: {err}", False, "not started")
            return
        # Torque is on. Nothing moves until the enable pose and every stop rule have been checked again.
        pose = self.robot.enable_pose
        away = self._away_from_rest(pose) if pose is not None else "no enable pose"
        if away:
            self._begin_stop(f"torque came on away from the rest pose ({away})", fault=True)
            return
        now = time.monotonic()
        s = self.robot.sample()
        self._check_control(now)
        blocker = self._run_blocker(now, s)
        if self.shutdown_requested and not blocker:
            blocker = ("shutdown", False)
        if blocker:
            self._begin_stop(*blocker)
            return
        r.plan.hold = [q if math.isfinite(q) else h for q, h in zip(s.q, r.plan.hold)]
        self._approach(now)

    def cmd_stop(self) -> dict:
        if self.state == "stopping" and self.op is not None:
            return {"message": "already stopping"}
        if self.op is None and self._half_settled():
            self._abandon_run("a stop did not complete")
        if self.state == "running":
            if self.op is not None:   # enabling: cancel it; no waypoint is sent
                self.run.stop_requested = "stopped by request"
                self.run.cancel.cancel("stopped by request")
            else:
                self._begin_stop("stopped by request")
            return {"message": "stopping: returning to rest"}
        if self.state == "recovery":
            self._need("recovery", during_shutdown=True)
            if not self.owned:
                raise conflict("this station's session does not hold the arm (motors report torque "
                               f"{self.torque}), so it cannot return it to rest: support the arm and release, "
                               "or cut motor power")
            self.state = "stopping"
            self._start_op("stop", self._park, self._retry_stop_done)
            return {"message": "retrying the return to rest"}
        raise conflict(f"nothing to stop: the station is {self.state}")

    def _retry_stop_done(self, holding: Optional[str], err: Optional[BaseException]) -> None:
        if err is not None:
            log.error("return to rest failed: %s", err)
            holding = f"the return to rest failed ({err})"
        self._settle("stop retried", False, holding)

    def cmd_release(self, confirm: bool = False) -> dict:
        if confirm is not True:
            raise CommandFailed(400, "release drops the arm where it is: support it, then send confirm=true")
        if self.op is None and self._half_settled():
            self._abandon_run("a stop did not complete")
        self._need("recovery", during_shutdown=True)

        def release():
            try:
                self.robot.release()
            finally:
                self._confirm_read()

        self._start_op("release", release, self._release_done)
        return {"message": "releasing torque"}

    def _release_done(self, _result, err: Optional[BaseException]) -> None:
        if err is not None:
            log.error("release failed: %s", err)
        if self._torque_state() == "off":
            self.state = "fault"
            self.fault_text = "torque released from recovery; check the arm, then clear faults to continue"
        else:
            self._enter_recovery(f"release could not be confirmed on {', '.join(self._not_off())}"
                                 f"{f' ({err})' if err else ''}; cut motor power")

    def cmd_faults_clear(self) -> dict:
        self._need("idle", "fault")
        self._need_torque_off("clearing faults")

        def clear():
            try:
                self.robot.clear_faults()
            finally:
                self._confirm_read()

        self._start_op("clear_faults", clear, self._clear_done)
        return {"message": "clearing faults"}

    def _clear_done(self, _result, err: Optional[BaseException]) -> None:
        if err is not None:
            if self._torque_state() == "off":
                self.state, self.fault_text = "fault", f"clear faults failed: {err}"
            else:
                self._settle(f"clear faults failed: {err}", True)
            return
        self._settle("faults cleared", False)

    def cmd_connect(self, clear_faults: bool = False) -> dict:
        self._need("offline")
        self._connect(clear_faults=clear_faults is True)
        return {"message": "connecting (read-only)" + ("; clearing motor faults" if clear_faults is True else "")}

    def cmd_record_start(self, name: str, overwrite: bool = False) -> dict:
        self._need("idle")
        self._need_torque_off("recording")
        try:
            check_name(name)
        except TrajectoryError as e:
            raise CommandFailed(422, str(e)) from None
        if name == DEFAULT_NAME:
            raise conflict(f"{DEFAULT_NAME!r} is built in; choose another name")
        if self.store.exists(name) and not overwrite:
            raise conflict(f"trajectory {name!r} exists; delete it or pass overwrite=true")
        s = self.robot.sample()
        stale = [n for n, age in zip(self.names, s.feedback_age) if not age < RECORD_GAP_S]
        if stale:
            raise conflict(f"no fresh reading from {', '.join(stale)}: check motor power")
        self.recorder = Recorder(name, self.names)
        self.state, self.message = "recording", ""
        log.info("recording %s", name)
        return {"name": name, "max_s": self.cfg.max_recording_s,
                "message": "recording: torque is OFF, the arm drops unless someone holds it"}

    def _abort_recording(self, why: str) -> None:
        rec, self.recorder = self.recorder, None
        log.error("recording %s aborted, nothing saved: %s", rec.name, why)
        self.last_recording = {"name": rec.name, "saved": False, "reason": why}
        if self.state == "recording":
            self.state = "idle"
        self.message = f"recording {rec.name!r} aborted, nothing saved: {why}"

    def _finish_recording(self, why: str) -> dict:
        gap = self._recording_gap(time.monotonic(), self.robot.sample()) if self.connected else "not connected"
        if gap:
            self._abort_recording(gap)
            raise conflict(f"nothing saved: {gap}")
        rec, self.recorder = self.recorder, None
        if self.state == "recording":
            self.state = "idle"
        try:
            traj = rec.finish()
            path = self.store.save(traj)
        except TrajectoryError as e:
            self.last_recording = {"name": rec.name, "saved": False, "reason": str(e)}
            raise CommandFailed(422, f"nothing saved: {e}") from None
        except OSError as e:
            self.last_recording = {"name": rec.name, "saved": False, "reason": str(e)}
            raise CommandFailed(507, f"nothing saved: {e}") from None
        log.info("saved %s (%d samples, %.1f s): %s", path, len(traj.t), traj.duration, why)
        self.last_recording = {"name": rec.name, "saved": True, "reason": why}
        if why != "stopped by request":
            self.message = f"recording {rec.name!r} saved: {why}"
        return {**traj.summary(), "rate_hz": round((len(traj.t) - 1) / traj.duration, 1) if traj.duration else None,
                "skipped": rec.gaps}

    def cmd_record_stop(self) -> dict:
        if self.state != "recording":
            raise conflict(f"not recording: the station is {self.state}")
        return self._finish_recording("stopped by request")

    # ── shutdown ──
    def request_shutdown(self) -> None:
        """SIGTERM / SIGINT (repeating it changes nothing): a run comes to rest first and a holding
        arm waits for an operator (stop retries the return, release drops it)."""
        if not self.shutdown_requested:
            log.info("shutdown requested")
        self.shutdown_requested = True

    def _shutdown_step(self) -> None:
        if self.state == "running" and self.run is not None and self.run.stop_requested is None:
            self.run.stop_requested = "shutdown"
            self.run.cancel.cancel("shutdown")
            return
        if self.state == "recording":
            try:
                self._finish_recording("shutdown")
            except CommandFailed as e:
                log.warning("recording not saved: %s", e.message)
        if self.op is not None or self.state in ("running", "stopping"):
            return
        if self.connected and (self.owned or self._torque_state() != "off"):
            # Never drop the arm to exit: wait for an operator (stop / release) or motor power off.
            self.waiting = True
            now = time.monotonic()
            self.message = ("shutting down once torque is off: stop retries the return to rest, release drops "
                            "the arm (support it first)")
            if now >= self._next_shutdown_note:
                self._next_shutdown_note = now + SHUTDOWN_NOTE_S
                log.warning("shutdown waiting: torque is %s (%s)", self._torque_state(), self.fault_text)
            return
        self.waiting = False
        if self.connected:
            try:
                self.robot.disconnect()
            except Exception as e:
                log.error("disconnect failed: %s", e)
            self.connected = False
        self.state, self.message = "offline", "shut down"
        self.done = True


def serve(cfg: config_mod.StationConfig, robot: Optional[Robot] = None,
          stop: Optional[threading.Event] = None, instance: Optional[str] = None) -> int:
    """Run the worker until SIGTERM/SIGINT (or, for tests, until ``stop`` is set; then also when
    the shutdown would wait for an operator). ``instance`` (default: random) is this worker's
    identity; it goes, with the socket path and the robot type, profile and backend, into the
    identity file the API reads, and an IPC client must present it (and the same robot fields)
    before anything else."""
    cfg.ensure_dirs()
    instance = secrets.token_hex(16) if instance is None else instance
    if not (isinstance(instance, str) and instance):
        raise ValueError("the worker instance id must be a non-empty string")
    lock = open(cfg.worker_lock_path, "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        log.error("another worker for this station is running (%s)", cfg.worker_lock_path)
        lock.close()
        return ipc.EXIT_LOCKED
    sys.setswitchinterval(0.001)   # the SDK control thread gets the GIL back quickly
    robot = robot or robots.create(cfg.robot)
    server = ipc.Server(cfg.socket_path)
    identity = {"instance": instance, "socket": str(cfg.socket_path), **ipc.robot_identity(cfg), "pid": os.getpid()}
    worker = Worker(cfg, robot, publish=lambda obj, droppable: server.broadcast(obj, droppable))
    worker.api_watchdog = True

    def on_message(conn, msg: dict) -> None:
        rid, cmd, args = msg.get("id"), msg.get("cmd"), msg.get("args") or {}
        if not conn.ready:   # nothing is accepted before this station's API proves who it is
            problem = ipc.hello_problem(args, identity) if cmd == "hello" else f"expected hello, got {cmd!r}"
            if problem is None:
                conn.ready = True
                server.send(conn, {"type": "reply", "id": rid, "ok": True, "data": identity})
                server.send(conn, {"type": "status", **worker.status()})
            else:
                log.error("refused an IPC client: %s", problem)
                server.send(conn, {"type": "reply", "id": rid, "ok": False, "code": 403, "error": problem})
                server.drop(conn)
            return
        if cmd == "heartbeat":
            worker.api_heartbeat()
            return
        try:
            if not isinstance(cmd, str) or not isinstance(args, dict):
                raise CommandFailed(400, "expected {id, cmd, args}")
            data = worker.handle(cmd, args)
            reply = {"type": "reply", "id": rid, "ok": True, "data": data}
        except CommandFailed as e:
            reply = {"type": "reply", "id": rid, "ok": False, "code": e.code, "error": e.message}
        except TypeError as e:
            reply = {"type": "reply", "id": rid, "ok": False, "code": 400, "error": f"bad arguments: {e}"}
        except Exception as e:
            log.exception("command %r failed", cmd)
            reply = {"type": "reply", "id": rid, "ok": False, "code": 500, "error": str(e)}
        try:
            server.send(conn, reply)
        except (TypeError, ValueError) as e:
            log.error("command %r: reply not encodable: %s", cmd, e)
            server.send(conn, {"type": "reply", "id": rid, "ok": False, "code": 500,
                               "error": f"reply not encodable: {e}"})

    if stop is None:
        signal.signal(signal.SIGTERM, lambda *_: worker.request_shutdown())
        signal.signal(signal.SIGINT, lambda *_: worker.request_shutdown())
    ipc.write_identity(cfg.identity_path, identity)
    log.info("worker %s: robot %s (%s via %s), socket %s", instance[:8], cfg.robot.type, cfg.robot.profile,
             cfg.robot.backend, cfg.socket_path)
    worker.start()
    period = 1.0 / cfg.loop_hz

    def loop() -> None:
        next_t = time.monotonic()
        while not worker.done:
            if stop is not None and stop.is_set():
                if worker.waiting:
                    return   # tests only: never wait for an operator
                worker.request_shutdown()
            try:
                worker.step()
            except Exception as e:   # never leave the loop over a bug: the arm may be powered
                worker.on_error(e)
            now = time.monotonic()
            next_t += period
            if next_t < now:
                next_t = now
            try:
                server.poll(max(0.0, next_t - time.monotonic()), on_message)   # at least once
                while (remain := next_t - time.monotonic()) > 0:
                    server.poll(remain, on_message)
            except Exception as e:   # an IPC bug must not end the loop either
                worker.on_error(e)
                time.sleep(max(0.0, next_t - time.monotonic()))

    try:
        while True:
            try:
                loop()
                break
            except BaseException as e:   # whatever left the loop, a held arm keeps it running
                if not (worker.connected and robot.torque_owned) or stop is not None:
                    raise
                log.critical("the worker loop was left (%r) with the arm powered: staying up; stop retries "
                             "the return to rest, release drops the arm", e)
                worker.on_error(e if isinstance(e, Exception) else RuntimeError(repr(e)))
    finally:
        if worker.connected and not robot.torque_owned:
            try:
                robot.disconnect()
            except Exception:
                log.exception("disconnect failed")
        if worker.connected and robot.torque_owned:
            log.critical("worker exiting while the arm is powered: J2/J3 drop ~200 ms after commands stop")
        ipc.remove_identity(cfg.identity_path, instance)
        server.close()
        lock.close()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="mm-worker", description="makermods-station arm worker (the only process "
                                 "that talks to the robot)")
    ap.add_argument("--config", help="station YAML file")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s worker %(levelname)s %(message)s")
    logging.getLogger("maker_arm").setLevel(logging.INFO)
    faulthandler.register(signal.SIGUSR1, all_threads=True)   # kill -USR1 <pid>: stack dump to the log
    return serve(config_mod.load(a.config))


if __name__ == "__main__":
    sys.exit(main())
