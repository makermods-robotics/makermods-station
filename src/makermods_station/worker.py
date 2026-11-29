"""Arm worker: the one process that talks to the robot.

It runs a fixed-rate loop (``station.loop_hz``). While torque is off it reads every joint each
iteration (idle, recording); while a run is active the SDK's own control loop drives the motors and
this loop feeds it interpolated trajectory targets, applies the station's stop rules and writes the
run log. Slow SDK calls (enable, return to rest, release, clear faults, connect) run on a helper
thread so state keeps streaming while they work. Commands and state go over ipc.Server.

States: offline (no connection to the robot), idle (torque off), recording (torque off, sampling
a hand-guided motion), running (phases enabling, approach, playing), stopping (returning to rest),
fault (a fault to clear, or torque still on after a return to rest could not be verified).
"""

from __future__ import annotations

import argparse
import faulthandler
import fcntl
import logging
import math
import os
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from . import config as config_mod
from . import ipc, robots
from .robots import Robot, Sample
from .runlog import RunLog, new_run_id
from .trajectory import (DEFAULT_NAME, Plan, Recorder, TrajectoryError, TrajectoryStore, check_name,
                         make_plan)

log = logging.getLogger("makermods_station.worker")

FRESH_S = 0.5            # a reading older than this does not count for starting a run
APPROACH_EXTRA_S = 3.0   # time allowed beyond distance / approach speed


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
        self.op: Optional[_Op] = None
        self.run: Optional[Run] = None
        self.last_run: Optional[dict] = None
        self.recorder: Optional[Recorder] = None
        self.sample: Optional[Sample] = None
        self.stall = StallWatch(cfg.stall, self.names)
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
        self._last_status: Optional[tuple] = None
        self._last_status_push = 0.0
        self.shutdown_requested = False
        self.done = False

    # ── helpers ──
    def _start_op(self, name: str, fn: Callable[[], Any], done: Callable[[Any, Optional[BaseException]], None]) -> None:
        assert self.op is None, f"{self.op.name} still running"
        self.op = _Op(name, fn, done)

    @property
    def busy(self) -> bool:
        return self.op is not None

    def start(self) -> None:
        self._connect()

    def _connect(self) -> None:
        self.state, self.message = "offline", "connecting"
        self._start_op("connect", self.robot.connect, self._connect_done)

    def _connect_done(self, _result, err: Optional[BaseException]) -> None:
        if err is not None:
            self.connected = False
            self.state, self.message = "offline", f"connect failed: {err}"
            log.error("connect failed: %s", err)
            return
        self.connected = True
        self.state, self.message = "idle", ""
        log.info("robot connected (%s, %d joints)", self.robot.type, len(self.names))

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
                   "elapsed_s": round(self.recorder.elapsed, 2)}
        last = None
        if self.last_run is not None:
            last = {k: self.last_run.get(k) for k in ("id", "trajectory", "loops_completed", "stop_reason", "result")}
        return {"state": self.state, "phase": r.phase if r is not None else None,
                "torque": self.connected and self.robot.torque_on, "busy": self.op.name if self.op else None,
                "loop_hz": round(self.loop_hz, 1), "loop_gap_max_ms": round(self.gap_ms, 1),
                "worker_hz": round(self.worker_hz, 1), "fault": self.fault_text, "message": self.message,
                "run": run, "last_run": last, "recording": rec,
                "robot": {"type": self.robot.type, "joints": self.names, "connected": self.connected,
                          "limits": [[round(lo, 5), round(hi, 5)] for lo, hi in self.robot.limits]}}

    def _status_key(self) -> tuple:
        r = self.run
        return (self.state, r.phase if r else None, r.loops_done if r else None, self.fault_text, self.message,
                self.op.name if self.op else None, self.connected and self.robot.torque_on,
                self.recorder is not None, self.last_run.get("id") if self.last_run else None)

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
        if (self.connected and self.op is None and not self.robot.torque_on and now >= self._next_read
                and self.state in ("idle", "recording", "fault")):
            self._next_read = max(self._next_read + self._read_period, now - self._read_period)
            try:
                self.robot.read_idle()
            except Exception as e:   # a transport error: report it, keep looping
                self.message = f"read failed: {e}"
            self._reads += 1
        if self.connected:
            s = self.sample = self.robot.sample()
            if self.recorder is not None:
                self.recorder.add(now, s.q)
            if self.state == "idle" and not self.robot.torque_on and self.op is None:
                faulted = [f"{n}: {f}" for n, f in zip(self.names, s.faults) if f]
                if faulted:
                    self.state, self.fault_text = "fault", "; ".join(faulted)
            if self.run is not None and self.state == "running" and self.op is None:
                self._run_step(now, s)
            if self.run is not None and now >= self._next_log:
                self._next_log = max(self._next_log + self._log_period, now - self._log_period)
                self.run.log.row(s, self.robot.ticks, self.run.phase, self.run.loops_done)
            self.seq += 1
            self.publish({"type": "sample", "seq": self.seq, "t": round(time.time(), 4), "q": _r(s.q),
                          "dq": _r(s.dq), "tau": _r(s.tau, 3), "temp": _r(s.temp, 1), "cmd": _r(s.cmd),
                          "faults": s.faults}, True)
        if now - self._rate_t >= 1.0:
            self._rates(now)
        if self.shutdown_requested:
            self._shutdown_step()
        self._push_status(now)

    def _rates(self, now: float) -> None:
        dt = now - self._rate_t
        ticks = self.robot.ticks
        gap = self.robot.tick_gap_max()
        torque = self.connected and self.robot.torque_on
        whole_window = torque and self._torque_at_window_start   # torque on for the whole window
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
    def _too_hot(self, s: Sample) -> Optional[str]:
        limit = self.cfg.limits.max_temp_c
        for name, temp in zip(self.names, s.temp):
            if name not in self.cfg.limits.temp_exempt and math.isfinite(temp) and temp >= limit:
                return f"temperature: {name} {temp:.1f} °C >= {limit:g} °C"
        return None

    def _run_step(self, now: float, s: Sample) -> None:
        r = self.run
        fault = self.robot.fault
        if fault:
            self._begin_stop(f"fault: {fault}", fault=True)
            return
        if r.stop_requested:
            self._begin_stop(r.stop_requested)
            return
        hot = self._too_hot(s)
        if hot:
            self._begin_stop(hot)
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
        if r.phase == "playing":
            t = now - r.t0
            plan = r.plan
            if t >= plan.loop_seconds:
                r.loops_done += 1
                r.log.update(loops_completed=r.loops_done)
                if plan.loops is not None and r.loops_done >= plan.loops:
                    self.robot.command(plan.pose(plan.loop_seconds), math.radians(lim.max_joint_speed_deg_s))
                    self._begin_stop(f"completed {r.loops_done} loop{'s' if r.loops_done != 1 else ''}")
                    return
                if plan.traj.seamless:
                    r.t0 += plan.loop_seconds
                    t -= plan.loop_seconds
                else:
                    self._approach(now)
                    return
            self.robot.command(plan.pose(t), math.radians(lim.max_joint_speed_deg_s))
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
        self.robot.command(target, speed)

    def _begin_stop(self, reason: str, fault: bool = False) -> None:
        r = self.run
        log.info("run %s stopping: %s", r.id, reason)
        r.stop_reason, r.fault = reason, fault
        r.phase = "returning"
        self.state = "stopping"
        self._start_op("stop", self.robot.stop, self._stop_done)

    def _stop_done(self, ok, err: Optional[BaseException]) -> None:
        r = self.run
        reason = r.stop_reason or "stopped"
        if err is not None:
            log.error("return to rest failed: %s", err)
            ok = False
        torque = self.robot.torque_on
        result = "rest" if ok and not torque else "holding"
        s = self.robot.sample()
        self.last_run = r.log.close(reason, result, s, self.robot.ticks, r.loops_done)
        self.run = None
        self._after_motion(reason, r.fault, torque)

    def _after_motion(self, reason: str, fault: bool, torque: bool) -> None:
        if torque:
            self.state = "fault"
            self.fault_text = (f"{reason}; the return to rest could not be verified and the arm is holding. "
                               "Retry with stop, or support the arm and release")
        elif fault:
            self.state, self.fault_text = "fault", reason
        else:
            self.state, self.fault_text = "idle", None

    # ── commands ──
    def handle(self, cmd: str, args: dict) -> Any:
        fn = getattr(self, f"cmd_{cmd.replace('/', '_')}", None)
        if fn is None:
            raise CommandFailed(404, f"unknown command {cmd!r}")
        return fn(**args)

    def _need(self, *states: str) -> None:
        if self.state not in states:
            raise conflict(f"the station is {self.state}; this needs {' or '.join(states)}")
        if self.op is not None:
            raise conflict(f"busy ({self.op.name}); try again shortly")
        if self.shutdown_requested:
            raise conflict("the station is shutting down")

    def cmd_status(self) -> dict:
        return self.status()

    def cmd_state(self) -> dict:
        s = self.sample
        if s is None:
            raise CommandFailed(503, "no reading yet")
        return {"t": time.time(), "seq": self.seq, "joints": [
            {"name": n, "q": _r([s.q[i]])[0], "dq": _r([s.dq[i]])[0], "tau": _r([s.tau[i]], 3)[0],
             "temp": _r([s.temp[i]], 1)[0], "cmd": _r([s.cmd[i]])[0], "fault": s.faults[i],
             "feedback_age_s": round(s.feedback_age[i], 3) if math.isfinite(s.feedback_age[i]) else None}
            for i, n in enumerate(self.names)]}

    def cmd_run(self, trajectory: str = DEFAULT_NAME, loops: Optional[int] = None, speed: float = 1.0) -> dict:
        self._need("idle")
        if self.robot.torque_on:
            raise conflict("torque is already on")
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
        hot = self._too_hot(s)
        if hot:
            raise conflict(f"too hot to start ({hot}); let it cool")
        lim = self.cfg.limits
        try:
            speed = float(speed)
            plan = make_plan(traj, self.names, self.robot.limits, s.q, speed, loops, lim.max_speed,
                             math.radians(lim.max_joint_speed_deg_s))
        except (TrajectoryError, TypeError, ValueError) as e:
            raise CommandFailed(422, str(e)) from None
        rid = new_run_id(self.cfg.runs_dir)
        runlog = RunLog(self.cfg.runs_dir, rid, self.names,
                        {"trajectory": traj.name, "loops": loops, "speed": speed, "robot": self.robot.type,
                         "limits": {"max_temp_c": lim.max_temp_c, "temp_exempt": lim.temp_exempt}})
        self.run = Run(id=rid, plan=plan, log=runlog)
        self.state, self.fault_text, self.message = "running", None, ""
        self.stall.reset()
        self._next_log = 0.0
        self._start_op("enable", self.robot.enable, self._enable_done)
        log.info("run %s: %s, loops=%s, speed=%g", rid, traj.name, loops, speed)
        return {"run_id": rid, "trajectory": traj.name, "loops": loops, "speed": speed,
                "loop_seconds": round(plan.loop_seconds, 3)}

    def _enable_done(self, _result, err: Optional[BaseException]) -> None:
        r = self.run
        if err is not None:
            reason = f"enable failed: {err}"
            log.error(reason)
            torque = self.robot.torque_on
            self.last_run = r.log.close(reason, "holding" if torque else "not started", self.robot.sample(),
                                        self.robot.ticks, 0)
            self.run = None
            self._after_motion(reason, False, torque)
            return
        r.plan.hold = [q if math.isfinite(q) else h for q, h in zip(self.robot.sample().q, r.plan.hold)]
        self._approach(time.monotonic())

    def cmd_stop(self) -> dict:
        if self.state == "stopping":
            return {"message": "already stopping"}
        if self.state == "running":
            if self.op is not None:   # enabling: stop as soon as it finishes
                self.run.stop_requested = "stopped by request"
            else:
                self._begin_stop("stopped by request")
            return {"message": "stopping: returning to rest"}
        if self.state == "fault" and self.robot.torque_on:
            self._need("fault")
            self.state = "stopping"
            self._start_op("stop", self.robot.stop, self._retry_stop_done)
            return {"message": "retrying the return to rest"}
        raise conflict(f"nothing to stop: the station is {self.state}")

    def _retry_stop_done(self, ok, err: Optional[BaseException]) -> None:
        if err is not None:
            log.error("return to rest failed: %s", err)
        self._after_motion("stop retried", False, self.robot.torque_on)

    def cmd_release(self, confirm: bool = False) -> dict:
        if not confirm:
            raise CommandFailed(400, "release drops the arm where it is: support it, then send confirm=true")
        self._need("fault")
        if not self.robot.torque_on:
            raise conflict("torque is already off")
        self._start_op("release", self.robot.release, self._release_done)
        return {"message": "releasing torque"}

    def _release_done(self, _result, err: Optional[BaseException]) -> None:
        if err is not None:
            log.error("release failed: %s", err)
        torque = self.robot.torque_on
        if torque:
            self.state, self.fault_text = "fault", f"release could not be confirmed ({err}); cut motor power"
        else:
            self.state, self.fault_text = "fault", "torque released after a failed return to rest; clear faults to continue"

    def cmd_faults_clear(self) -> dict:
        self._need("idle", "fault")
        if self.robot.torque_on:
            raise conflict("torque is on: stop (return to rest) or release first")
        self._start_op("clear_faults", self.robot.clear_faults, self._clear_done)
        return {"message": "clearing faults"}

    def _clear_done(self, _result, err: Optional[BaseException]) -> None:
        if err is not None:
            self.state, self.fault_text = "fault", f"clear faults failed: {err}"
        else:
            self.state, self.fault_text = "idle", None

    def cmd_connect(self) -> dict:
        self._need("offline")
        self._connect()
        return {"message": "connecting"}

    def cmd_record_start(self, name: str, overwrite: bool = False) -> dict:
        self._need("idle")
        if self.robot.torque_on:
            raise conflict("torque is on; recording needs torque off")
        try:
            check_name(name)
        except TrajectoryError as e:
            raise CommandFailed(422, str(e)) from None
        if name == DEFAULT_NAME:
            raise conflict(f"{DEFAULT_NAME!r} is built in; choose another name")
        if self.store.exists(name) and not overwrite:
            raise conflict(f"trajectory {name!r} exists; delete it or pass overwrite=true")
        self.recorder = Recorder(name, self.names)
        self.state, self.message = "recording", ""
        log.info("recording %s", name)
        return {"name": name, "message": "recording: torque is OFF, the arm drops unless someone holds it"}

    def cmd_record_stop(self) -> dict:
        if self.state != "recording":
            raise conflict(f"not recording: the station is {self.state}")
        rec, self.recorder = self.recorder, None
        self.state = "idle"
        try:
            traj = rec.finish()
        except TrajectoryError as e:
            raise CommandFailed(422, f"nothing saved: {e}") from None
        path = self.store.save(traj)
        log.info("saved %s (%d samples, %.1f s)", path, len(traj.t), traj.duration)
        return {**traj.summary(), "rate_hz": round((len(traj.t) - 1) / traj.duration, 1) if traj.duration else None,
                "skipped": rec.gaps}

    # ── shutdown ──
    def request_shutdown(self) -> None:
        if not self.shutdown_requested:
            log.info("shutdown requested")
        self.shutdown_requested = True

    def _shutdown_step(self) -> None:
        if self.state == "running" and self.run is not None and self.run.stop_requested is None:
            self.run.stop_requested = "daemon shutdown"
            return
        if self.state == "recording":
            try:
                self.cmd_record_stop()
            except CommandFailed as e:
                log.warning("recording not saved: %s", e.message)
        if self.op is not None or self.state in ("running", "stopping"):
            return
        if self.connected:
            if self.robot.torque_on:
                log.error("shutting down while the arm holds: releasing torque")
            try:
                self.robot.disconnect()
            except Exception as e:
                log.error("disconnect failed: %s", e)
            self.connected = False
        self.state, self.message = "offline", "shut down"
        self.done = True


def serve(cfg: config_mod.StationConfig, robot: Optional[Robot] = None,
          stop: Optional[threading.Event] = None) -> int:
    """Run the worker until SIGTERM/SIGINT (or until ``stop`` is set, when given: for tests)."""
    cfg.ensure_dirs()
    lock = open(cfg.run_dir / "worker.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        log.error("another station worker is running (%s)", cfg.run_dir / "worker.lock")
        return 1
    sys.setswitchinterval(0.001)   # the SDK control thread gets the GIL back quickly
    robot = robot or robots.create(cfg.robot)
    server = ipc.Server(cfg.socket_path)
    worker = Worker(cfg, robot, publish=lambda obj, droppable: server.broadcast(obj, droppable))

    def on_message(conn, msg: dict) -> None:
        rid, cmd, args = msg.get("id"), msg.get("cmd"), msg.get("args") or {}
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
        server.send(conn, reply)

    def on_connect(conn) -> None:
        server.send(conn, {"type": "status", **worker.status()})

    if stop is None:
        signal.signal(signal.SIGTERM, lambda *_: worker.request_shutdown())
        signal.signal(signal.SIGINT, lambda *_: worker.request_shutdown())
    ppid = os.getppid()
    worker.start()
    period = 1.0 / cfg.loop_hz
    next_t = time.monotonic()
    last_parent_check = next_t
    try:
        while not worker.done:
            if stop is not None and stop.is_set():
                worker.request_shutdown()
            worker.step()
            now = time.monotonic()
            if now - last_parent_check >= 1.0:
                last_parent_check = now
                if stop is None and ppid != 1 and os.getppid() != ppid:
                    log.error("the daemon process is gone; stopping")
                    worker.request_shutdown()
            next_t += period
            if next_t < now:
                next_t = now
            server.poll(max(0.0, next_t - time.monotonic()), on_message, on_connect)   # at least once
            while (remain := next_t - time.monotonic()) > 0:
                server.poll(remain, on_message, on_connect)
    finally:
        if not worker.done and worker.connected:
            try:
                robot.disconnect()
            except Exception:
                log.exception("disconnect failed")
        server.close()
        lock.close()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="mm-worker", description="makermods-station arm worker (started by mm-daemon)")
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
