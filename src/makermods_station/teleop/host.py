"""mm-teleop-host: the robot computer's process that owns one arm's CAN adapter.

Streams encoders at up to 100 Hz and follows one authenticated operator. Without --allow-motion it can
never turn torque on. Torque comes on only near rest and after the operator confirms the area is clear;
it goes off only through POST /v1/stop, after the arm is verified back where it started.
"""

from __future__ import annotations

import argparse
import csv
import hmac
import json
import logging
import math
import queue
import secrets
import signal
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Callable, Optional

from metal_arm.arm import ArmState
from metal_arm.teleop import SpeedCap

from .control import Follower, JointsTogether, Limits
from .ik import StreamIK, layout
from .reach import Reach, Solver, ready_pose, valid
from .wire import LIMITED, MAX_DATAGRAM, Channel, Command, PoseCommand, State, saturate_ms

log = logging.getLogger("makermods_station.teleop.host")

RATE_HZ = 100.0
ENABLE_SPEED = 0.3                       # rad/s
REST_JOINTS = ("shoulder_lift", "elbow_flex")
REST_TOLERANCE = math.radians(5.0)
LIMIT_TOLERANCE = math.radians(2.5)      # the folded elbow reads a little past its limit
MAX_TEMP_C = 70.0
HANDLED_MOVE = math.radians(0.5)
HANDLED_QUIET_S = 10.0                   # torque stays off this long after someone moved the arm by hand
SESSION_SILENT_S = 2.0                   # a quieter session than this may be replaced
NOT_READY = 75                           # exit status (EX_TEMPFAIL): torque never came on, so starting again is safe


def damping_lead(joints) -> list[float]:
    """The SDK commands zero velocity, so a moving joint's damping holds it back by kd * speed. Moving the position
    target ahead by kd / kp * speed cancels that. The gripper's own grip control takes its target as it is."""
    return [0.0 if j.name == "gripper" or j.kp <= 0 else j.kd / j.kp for j in joints]


class Refused(Exception):
    def __init__(self, message: str, status: int = 409):
        super().__init__(message)
        self.status = status


class Session:
    def __init__(self, follower: Follower, reach=None):
        self.id, self.secret = secrets.token_bytes(16), secrets.token_bytes(32)
        self.channel = Channel(self.id, self.secret)
        self.follower = follower
        self.reach = reach
        self.press_kind: dict[int, str] = {}     # "joint" or "pose", for the newest presses
        self.settles_with = 0            # the hand counts again after a command that echoes this state or a newer one
        self.settling_q: list[float] = []
        self.peer = None
        self.last_heard = time.monotonic()
        self.last_command = None         # (seq, sent_us, received)
        self.state_seq = 0
        self.state_times: dict[int, float] = {}

    def drives_pose(self) -> bool:
        return self.press_kind.get(self.follower.press) == "pose"

    def echo_age(self, state_seq: int, now: float) -> Optional[float]:
        sent = self.state_times.get(state_seq)
        return None if sent is None else now - sent


class CsvLog(threading.Thread):
    """Rows go through a queue, so a slow disk never delays a control tick."""

    def __init__(self, path: Path, joints: list[str]):
        super().__init__(daemon=True, name="teleop-log")
        self.path, self.joints = path, joints
        self.rows: queue.Queue = queue.Queue(maxsize=6000)
        self.dropped = 0
        self.start()

    def put(self, row) -> None:
        try:
            self.rows.put_nowait(row)
        except queue.Full:
            self.dropped += 1

    def close(self) -> None:
        self.rows.put(None)
        self.join(5.0)

    def run(self) -> None:
        with open(self.path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "limited"] + [f"{j}_{k}" for j in self.joints for k in ("cmd", "pos", "torque", "temp_c")])
            while (row := self.rows.get()) is not None:
                w.writerow(row)


class Host:
    def __init__(self, arm, bind: str, port: int, limits: Limits, allow_motion: bool, log_path: Optional[Path] = None, lead: bool = False,
                 clock: Callable[[], float] = time.monotonic):
        self.arm, self.limits, self.allow_motion, self.clock = arm, limits, allow_motion, clock
        self.joints = list(arm.joint_names)
        self.lead_s = damping_lead(arm.config.joints) if lead else None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind, port))
        self.sock.settimeout(0.2)
        self.udp_port = self.sock.getsockname()[1]
        self.lock = threading.Lock()         # session and follower
        self.lifecycle = threading.Lock()    # torque-off reads, enable and stop exclude each other
        self.session: Optional[Session] = None
        self.parking = False
        self.enabling = False
        self.unparked: Optional[str] = None
        self.done = threading.Event()
        self.exit_asked = False     # set from a signal handler, which must not take a lock the loop may hold
        self.still_pose: Optional[list[float]] = None
        self.still_since = self.clock()
        self.tick_gap_ms = 0.0
        self.loop_hz = 0.0
        self.started = self.clock()
        self.log = CsvLog(log_path, self.joints) if log_path else None
        self.ik = _ik(arm.config)
        self.solver = Solver(self.ik) if self.ik else None
        self.ready = [*ready_pose(self.ik), *[None] * (len(self.joints) - self.ik.n)] if self.ik else None
        self.gripper = next((i for i, j in enumerate(arm.config.joints) if j.name == "gripper"), None)
        self.grip_open = None
        if self.gripper is not None:
            j = arm.config.joints[self.gripper]
            self.grip_open = j.open_position if j.open_position is not None else j.hi
        self.skeleton = None
        if self.ik is not None:
            self.skeleton = {**layout(self.ik.chain), "model": Path(arm.config.urdf).stem, "gripper": self.gripper,
                             "gripper_open": self.grip_open}

    # ── requests ──
    @property
    def torque_on(self) -> bool:
        return self.arm.state in (ArmState.ENABLED, ArmState.FAULT)

    def _follower(self) -> Follower:
        return Follower([(j.lo, j.hi) for j in self.arm.config.joints], self.limits, self._shaper, self.lead_s,
                        [j.name == "gripper" for j in self.arm.config.joints])

    def _shaper(self, start: list[float]):
        return JointsTogether(start) if self.session.drives_pose() else SpeedCap(start)

    def open_session(self) -> dict:
        with self.lock:
            old = self.session
            if old is not None and self.clock() - old.last_heard < SESSION_SILENT_S:
                raise Refused("another operator's session is active")
            if self.enabling:
                raise Refused("torque is coming on for another session")
            if self.torque_on and not self.parking:
                self.arm.hold_current_position()
            self.session = s = Session(self._follower(), Reach(self.ik, solver=self.solver) if self.ik else None)
        log.info("session opened")
        return {"session": s.id.hex(), "secret": s.secret.hex(), "udp_port": self.udp_port, "joints": self.joints,
                "limits": [[j.lo, j.hi] for j in self.arm.config.joints], "allow_motion": self.allow_motion,
                "torque": "on" if self.torque_on else "off", "rate_hz": RATE_HZ, "pose": self.ik is not None,
                "ready": self.ready, "skeleton": self.skeleton}

    def close_session(self, session_id: str) -> dict:
        with self.lock:
            if self.session is None or self.session.id.hex() != session_id:
                raise Refused("no such session", 404)
            # The session that asked for torque must still be there when it is on.
            if self.enabling:
                raise Refused("torque is coming on: close the session afterwards")
            self.session = None
            if self.torque_on and not self.parking:
                self.arm.hold_current_position()
        return {"torque": "on" if self.torque_on else "off"}

    def enable(self, session_id: str, confirm_clear: bool) -> dict:
        if not self.allow_motion:
            raise Refused("this host was started without --allow-motion")
        if not confirm_clear:
            raise Refused("confirm_clear is required: confirm that nobody is near the arm", 422)
        with self.lifecycle:
            if self.done.is_set():
                raise Refused("the host is shutting down")
            # From the session check on, the session stays (see close_session) and the control tick stands by. The
            # SDK reports torque on before enable() returns: until the new follower is in place, the tick must not
            # act on what the old one was sent while torque was off.
            with self.lock:
                if self.session is None or self.session.id.hex() != session_id:
                    raise Refused("no such session", 404)
                self.enabling = True
            try:
                self._enable()
            finally:
                # Also when enable() fails: torque may already be on. A press sent before torque and delivered
                # after it echoes a state from before: forgetting those makes the new follower refuse it.
                with self.lock:
                    if self.torque_on:
                        fresh = self._follower()
                        fresh.last_seq = self.session.follower.last_seq
                        self.session.follower = fresh
                        self.session.state_times.clear()
                    self.enabling = False
        log.warning("torque ON")
        return {"torque": "on"}

    def _enable(self) -> None:
        if self.arm.state is not ArmState.CONNECTED:
            raise Refused(f"the arm is {self.arm.state.value}, not connected with torque off")
        if not all(self.arm.refresh()):
            raise Refused("not every motor answered")
        pose = self.arm.get_joint_positions()
        if self.still_pose is None or not all(abs(a - b) <= HANDLED_MOVE for a, b in zip(pose, self.still_pose)):
            self.still_pose, self.still_since = pose, self.clock()
        quiet = self.clock() - self.still_since
        if quiet < HANDLED_QUIET_S:
            raise Refused(f"the arm was moved by hand {quiet:.0f} s ago")
        for j, q in zip(self.arm.config.joints, pose):
            if not j.lo - LIMIT_TOLERANCE <= q <= j.hi + LIMIT_TOLERANCE:
                raise Refused(f"{j.name} is at {math.degrees(q):.1f} deg, outside its limits: move it by hand first")
            if j.name in REST_JOINTS and abs(q) > REST_TOLERANCE:
                raise Refused(f"{j.name} is at {math.degrees(q):.1f} deg: fold the arm to rest first")
        self.arm.enable(speed=ENABLE_SPEED)

    def _not_off(self) -> list[int]:
        """With torque off: the motors that have not confirmed it, by the SDK's count or by their newest feedback."""
        if self.torque_on:
            return []
        return sorted(set(self.arm.unconfirmed_disable)
                      | {m.motor_id for m in self.arm.motors if m.feedback is None or m.feedback.enabled is not False})

    def stop(self, confirm_clear: bool) -> dict:
        """Return to the pose torque came on at, verify it, then torque off."""
        # Decided under the lock: an enable in progress must finish first, or its torque would outlive this answer.
        with self.lifecycle:
            if not self.torque_on:
                return {"torque": "off", "unconfirmed_motors": self._not_off()}
            if not confirm_clear:
                raise Refused("confirm_clear is required: the arm moves back to rest", 422)
            with self.lock:
                self.parking = True
                self.arm.hold_current_position()
            try:
                released = self.arm.stop()
            finally:
                with self.lock:
                    self.parking = False
                    self.still_pose = None
                    if self.session is not None:
                        self.session.follower.fault("the arm was parked: open a new session")
            if not released:
                self.unparked = "the arm could not be verified at rest and is still holding"
                raise Refused(self.unparked)
            unconfirmed = self._not_off()
            self.unparked = f"at rest, but motors {unconfirmed} did not confirm torque off" if unconfirmed else None
        log.warning(self.unparked or "at rest, torque off")
        return {"torque": "off", "unconfirmed_motors": unconfirmed}

    def status(self) -> dict:
        with self.lock:
            s = self.session
            teleop = None if s is None else {
                "phase": s.follower.phase if self.torque_on else "disarmed", "reason": s.follower.reason,
                "accepted": s.follower.accepted, "refused": dict(s.follower.refused),
                "silent_s": round(self.clock() - s.last_heard, 3), "last_seq": s.follower.last_seq}
        return {"state": self.arm.state.value, "torque": "on" if self.torque_on else "off", "fault": self.arm.fault_reason,
                "unconfirmed_motors": self._not_off(),
                "message": self.unparked, "allow_motion": self.allow_motion, "loop_hz": round(self.loop_hz, 1),
                "tick_gap_max_ms": round(self.tick_gap_ms, 1), "uptime_s": round(self.clock() - self.started, 1),
                "robot": {"joints": self.joints}, "teleop": teleop}

    def joint_state(self) -> dict:
        finite = lambda xs: [x if math.isfinite(x) else None for x in xs]   # noqa: E731
        a = self.arm
        return {"t": time.time(), "joints": self.joints, "q": finite(a.get_joint_positions()),
                "dq": finite(a.get_joint_velocities()), "tau": finite(a.get_joint_torques()),
                "temp": finite(a.get_temperatures()), "feedback_age_s": finite([m.feedback_age for m in a.motors])}

    # ── the UDP and control threads ──
    def receive(self) -> None:
        while not self.done.is_set():
            try:
                data, peer = self.sock.recvfrom(MAX_DATAGRAM + 1)
            except TimeoutError:
                continue
            except OSError:
                if self.done.is_set():
                    return
                continue
            now = self.clock()
            with self.lock:
                s = self.session
                c = s.channel.open_command(data) if s is not None else None
                if c is not None:
                    self._notice_gap(s, c, now)
                    c = self._kind(s, c, "joint")
                elif s is not None and s.reach is not None:
                    c = self._pose(s, s.channel.open_pose(data), now)
                if c is None:
                    continue
                if c.seq > s.follower.last_seq:
                    s.peer, s.last_heard = peer, now
                if s.follower.receive(c, now, s.echo_age(c.echo_state_seq, now)):
                    s.last_command = (c.seq, c.sent_us, now)

    def _kind(self, s: Session, c, kind: str):
        """A press drives joints or a pose, never both: switching needs a new press, which starts a slow sync."""
        if c.seq <= s.follower.last_seq:
            return c
        known = s.press_kind.setdefault(c.press, kind)
        if c.deadman and known != kind:
            s.follower._refuse("mode_changed_within_a_press")
            return None
        if len(s.press_kind) > 64:
            s.press_kind.pop(next(iter(s.press_kind)))
        return c

    def _notice_gap(self, s: Session, c, now: float) -> None:
        """Commands that a gap delayed arrive after it, and would replay what the hand did in it. One that echoes a
        state sent after the gap was made after it too."""
        heard = s.last_command[2] if s.last_command is not None else -math.inf
        if c.seq > s.follower.last_seq and now - heard > self.limits.hold_after_s:
            s.settles_with = s.state_seq + 1

    def _pose(self, s: Session, p: Optional[PoseCommand], now: float) -> Optional[Command]:
        if p is None:
            return None
        self._notice_gap(s, p, now)
        if self._kind(s, p, "pose") is None:
            return None
        if not valid(p.move, p.turn, p.grip):
            s.follower._refuse("bad_pose")
            return None
        q, settling = list(self.arm.get_joint_positions()), False
        if p.seq > s.follower.last_seq:
            age = s.echo_age(p.echo_state_seq, now)
            # Only a command the follower takes: one it refuses must not move the anchor either.
            fresh = age is not None and age <= self.limits.max_echo_age_s
            if not p.deadman:
                s.reach.rest()
            elif fresh:
                # An arm that holds starts from where it stands also after a gap: the solution at hand is from before
                # the gap, so the follower could not tell how far the hand has gone since.
                s.follower.expire(now)
                if p.press != s.reach.press or s.follower.phase == "held":
                    s.settling_q = q
                    s.reach.anchor(p.press, q, p.move, p.turn)
                elif s.settles_with:
                    s.reach.anchor(p.press, s.settling_q, p.move, p.turn)
                s.reach.want(p.press, p.move, p.turn, now)
                settling = s.settles_with > 0
                if p.echo_state_seq >= s.settles_with:
                    s.settles_with = 0
        if settling:
            q = list(s.settling_q)
        if settling or p.press != s.reach.press:
            return Command(p.seq, p.sent_us, p.deadman, p.echo_state_seq, tuple(q), p.press)
        if not s.reach.late(now):
            q[:s.reach.n] = s.reach.joints()
        elif p.deadman:
            s.follower.refused["solver_late"] = s.follower.refused.get("solver_late", 0) + 1
        if self.gripper is not None:
            q[self.gripper] = min(1.0, max(0.0, p.grip)) * self.grip_open
        return Command(p.seq, p.sent_us, p.deadman, p.echo_state_seq, tuple(q), p.press)

    def solve(self) -> None:
        while not self.done.is_set():
            with self.lock:
                session = self.session
            reach = session.reach if session is not None else None
            try:
                solved = reach is not None and reach.work(self.arm.get_joint_positions, 0.1)
            except Exception as e:
                if self.done.is_set():
                    return
                # Without this the thread would end and the arm would stop following with nothing to show for it.
                with self.lock:
                    if session.follower.phase != "fault":
                        log.exception("the reach solver failed")
                        session.follower.fault(f"the reach solver failed: {e!r}")
                self.done.wait(0.1)
                continue
            if not solved:
                self.done.wait(0.002 if reach is not None else 0.1)

    def _read_idle(self) -> None:
        # Arm.refresh() waits for each motor in turn (57 ms for seven); every reply also carries the status.
        for m in self.arm.motors:
            m.poll_status()
        q = self.arm.get_joint_positions()
        if self.still_pose is None or not all(abs(a - b) <= HANDLED_MOVE for a, b in zip(q, self.still_pose)):
            self.still_pose, self.still_since = q, self.clock()

    def _control(self) -> None:
        arm = self.arm
        with self.lock:
            if not self.torque_on or self.parking or self.enabling or self.session is None:
                return
            f = self.session.follower
            if arm.state is ArmState.FAULT:
                f.fault(arm.fault_reason or "arm fault")
            hot = [j for j, t in zip(self.joints, arm.get_temperatures()) if t > MAX_TEMP_C]
            if hot:
                f.fault(f"{', '.join(hot)} above {MAX_TEMP_C:.0f} C")
            action = f.tick(self.clock(), arm.get_joint_positions())
            if action.hold:
                arm.hold_current_position()
                log.info("hold: %s", f.reason)
            elif action.target is not None:
                arm.set_joint_targets(action.target)

    def _publish(self) -> None:
        arm = self.arm
        q, tau, temp = arm.get_joint_positions(), arm.get_joint_torques(), arm.get_temperatures()
        with self.lock:
            s = self.session
            phase = "disarmed" if not self.torque_on or s is None else s.follower.phase
            limited = s.reach.limited if s is not None and s.drives_pose() else ""
            if s is not None and s.peer is not None:
                now = self.clock()
                s.state_seq += 1
                s.state_times[s.state_seq] = now
                s.state_times.pop(s.state_seq - 512, None)
                seq, sent_us, received = s.last_command or (0, 0, now)
                packet = s.channel.seal_state(State(
                    s.state_seq, int(now * 1e6), phase, seq, sent_us, min(2**32 - 1, int((now - received) * 1e6)),
                    tuple(q), tuple(arm.get_joint_velocities()), tuple(tau), tuple(temp),
                    saturate_ms([m.feedback_age for m in arm.motors]),
                    LIMITED if limited else 0))
                try:
                    self.sock.sendto(packet, s.peer)
                except OSError as e:
                    log.debug("state send failed: %s", e)
        if self.log and self.torque_on:
            cmd = arm.get_commanded_positions()
            row = [f"{self.clock() - self.started:.4f}", phase, limited]
            for i in range(len(q)):
                row += [f"{cmd[i]:.5f}", f"{q[i]:.5f}", f"{tau[i]:.4f}", f"{temp[i]:.1f}"]
            self.log.put(row)

    def _leave(self) -> None:
        """Asked to exit. With torque on the host holds and stays: nothing else could stop or park the arm."""
        if not self.lifecycle.acquire(blocking=False):
            return      # torque is coming on or going off: decided once that is over
        try:
            self.exit_asked = False
            if not self.torque_on:
                self.done.set()
                return
            with self.lock:
                if self.session is not None:
                    self.session.follower.fault("the host was told to exit")
            log.error("torque is ON: holding and staying alive. Park the arm with `mm teleop park` first")
        finally:
            self.lifecycle.release()

    def run(self) -> None:
        threading.Thread(target=self.receive, daemon=True, name="teleop-udp").start()
        if self.ik is not None:
            threading.Thread(target=self.solve, daemon=True, name="teleop-ik").start()
        period, last = 1.0 / RATE_HZ, self.clock()
        window, ticks = last, 0
        while not self.done.is_set():
            begin = self.clock()
            if self.exit_asked:
                self._leave()
            if not self.torque_on and self.lifecycle.acquire(blocking=False):
                try:
                    if self.arm.state is ArmState.CONNECTED:
                        self._read_idle()
                finally:
                    self.lifecycle.release()
            self._control()
            self._publish()
            now = self.clock()
            self.tick_gap_ms = max(self.tick_gap_ms, (begin - last) * 1e3)
            last, ticks = begin, ticks + 1
            if now - window >= 1.0:
                self.loop_hz, window, ticks = ticks / (now - window), now, 0
            time.sleep(max(0.0, period - (now - begin)))

    def close(self) -> None:
        self.done.set()
        self.sock.close()
        if self.solver:
            self.solver.close()
        if self.log:
            self.log.close()


def make_http(host: Host, bind: str, port: int, token: str) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        timeout = 10

        def log_message(self, *args):
            pass

        def _reply(self, status: int, body: dict) -> None:
            data = json.dumps(body).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _handle(self, method: str) -> None:
            if not hmac.compare_digest(self.headers.get("Authorization", "").encode(), f"Bearer {token}".encode()):
                return self._reply(401, {"detail": "missing or wrong token"})
            try:
                size = int(self.headers.get("Content-Length") or 0)
                if size > 4096:
                    raise Refused("body too large", 413)
                body = json.loads(self.rfile.read(size) or b"{}")
                if not isinstance(body, dict):
                    raise Refused("the body must be a JSON object", 422)
                self._reply(200, self._route(method, body))
            except Refused as e:
                self._reply(e.status, {"detail": str(e)})
            except ValueError as e:
                self._reply(422, {"detail": str(e)})
            except Exception as e:
                log.exception("%s %s failed", method, self.path)
                self._reply(500, {"detail": f"{type(e).__name__}: {e}"})

        def _route(self, method: str, body: dict) -> dict:
            clear = body.get("confirm_clear") is True
            sessions = "/v1/teleop/sessions"
            if (method, self.path) == ("GET", "/v1/status"):
                return host.status()
            if (method, self.path) == ("GET", "/v1/state"):
                return host.joint_state()
            if (method, self.path) == ("POST", sessions):
                return host.open_session()
            if method == "DELETE" and self.path.startswith(sessions + "/"):
                return host.close_session(self.path[len(sessions) + 1:])
            if (method, self.path) == ("POST", "/v1/teleop/enable"):
                return host.enable(str(body.get("session")), clear)
            if (method, self.path) == ("POST", "/v1/stop"):
                return host.stop(clear)
            raise Refused("not found", 404)

        def do_GET(self):
            self._handle("GET")

        def do_POST(self):
            self._handle("POST")

        def do_DELETE(self):
            self._handle("DELETE")

    server = ThreadingHTTPServer((bind, port), Handler)
    server.daemon_threads = True
    return server


def _ik(config):
    try:
        return StreamIK.from_config(config)
    except (ValueError, OSError) as e:
        log.warning("no pose commands: %s", e)
        return None


def _arm(a):
    if a.sim:
        from metal_arm.testing import simulated_arm
        return simulated_arm()[0]
    from metal_arm.rig import Rig
    return Rig.load().arm(a.arm)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="mm-teleop-host", description=__doc__)
    which = ap.add_mutually_exclusive_group(required=True)
    which.add_argument("--arm", help="arm name in the SDK rig file")
    which.add_argument("--sim", action="store_true", help="simulated motors")
    ap.add_argument("--bind", default="127.0.0.1", help="address for HTTP and UDP, such as the tailnet address")
    ap.add_argument("--port", type=int, default=8700, help="TCP and UDP port (default 8700)")
    ap.add_argument("--token-file", type=Path, required=True)
    ap.add_argument("--allow-motion", action="store_true", help="let an operator turn torque on")
    ap.add_argument("--max-velocity", type=float, default=Limits.max_velocity, help="rad/s")
    ap.add_argument("--max-acceleration", type=float, default=Limits.max_acceleration, help="rad/s^2")
    ap.add_argument("--damping-lead", action="store_true", help="command ahead of the target to cancel motor damping lag")
    ap.add_argument("--hold-after", type=float, default=Limits.hold_after_s, help="s without a command before holding")
    ap.add_argument("--log", type=Path, help="CSV of every tick with torque on")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    token = a.token_file.read_text().strip()
    if len(token) < 24:
        ap.error("the token must have at least 24 characters")
    limits = Limits(max_velocity=a.max_velocity, max_acceleration=a.max_acceleration, hold_after_s=a.hold_after)
    arm = _arm(a)
    try:
        arm.connect()
    except Exception as e:
        log.error("the arm did not connect: %s", e)
        return NOT_READY
    try:
        host = Host(arm, a.bind, a.port, limits, a.allow_motion, a.log, a.damping_lead)
        server = make_http(host, a.bind, a.port, token)
    except OSError as e:
        log.error("%s:%d cannot be used: %s", a.bind, a.port, e)
        arm.disconnect()
        return NOT_READY
    threading.Thread(target=server.serve_forever, daemon=True, name="teleop-http").start()

    def on_signal(signum, _frame):
        host.exit_asked = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    log.info("%s on %s:%d, motion %s", a.arm or "simulated arm", a.bind, a.port, "ALLOWED" if a.allow_motion else "off")
    try:
        host.run()
    finally:
        if not host.torque_on:
            server.shutdown()
            host.close()
            arm.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())
