"""The operator side of `mm teleop`: reads a leader, streams its targets and measures the link."""

from __future__ import annotations

import ctypes
import json
import math
import socket
import sys
import threading
import time
import urllib.parse
from typing import Callable, Optional, Sequence

from ..client import StationClient, StationError
from .wire import MAX_DATAGRAM, Channel, Command, State

RATE_HZ = 100.0
TRIGGER_PULL = math.radians(35.0)      # of the leader's gripper travel, which reads about 0 to 105 deg
TRIGGER_LET_GO = math.radians(20.0)
CONTROL_OPTION = 0x40000 | 0x80000


def mac_deadman() -> Callable[[], bool]:
    """True while Control and Option are physically down: key state, so a release is never missed as with key repeat."""
    if sys.platform != "darwin":
        raise RuntimeError("the keyboard deadman needs macOS")
    cg = ctypes.CDLL("/System/Library/Frameworks/ApplicationServices.framework/ApplicationServices")
    cg.CGEventSourceFlagsState.restype = ctypes.c_uint64
    cg.CGEventSourceFlagsState.argtypes = [ctypes.c_int32]
    return lambda: cg.CGEventSourceFlagsState(1) & CONTROL_OPTION == CONTROL_OPTION


class StarSource:
    """Follower targets by joint name. A reading counts only when every servo answered: the SDK mapper
    otherwise repeats the last value of a silent one."""

    def __init__(self, port: str, joints: Sequence[str]):
        from metal_arm.leaders import StarLeader
        from metal_arm.mapping import JointMapper
        self.leader = StarLeader(port)
        names = self.leader.mapper.names
        self.trigger_joint = None if "gripper" in joints else names.index("gripper")
        if self.trigger_joint is not None:
            # Some leaders' triggers turn the other way, which would read 0 throughout.
            joints_map = [dict(j) for j in self.leader.mapper._joints]
            joints_map[self.trigger_joint]["magnitude"] = True
            self.leader.mapper = JointMapper(joints_map)
        self.trigger_angle, self.trigger = 0.0, False
        self.index = [names.index(j) for j in joints]
        self.leader.connect()

    def read(self) -> Optional[list[float]]:
        q = self.leader.read()
        if q is None or any(self.leader.misses.values()):
            return None
        if self.trigger_joint is not None:
            self.trigger_angle = abs(q[self.trigger_joint])
            self.trigger = self.trigger_angle > (TRIGGER_LET_GO if self.trigger else TRIGGER_PULL)
        return [q[i] for i in self.index]

    def close(self) -> None:
        self.leader.close()


def percentile(values: Sequence[float], p: float) -> float:
    s = sorted(values)
    return s[min(len(s) - 1, int(len(s) * p))] if s else math.nan


class Operator:
    def __init__(self, client: StationClient, source_factory, deadman: Callable[[], bool] = lambda: False):
        self.client, self.deadman = client, deadman
        self.info = client._post("/v1/teleop/sessions")
        self.session = self.info["session"]
        self.channel = Channel(bytes.fromhex(self.session), bytes.fromhex(self.info["secret"]))
        self.address = (urllib.parse.urlsplit(client.url).hostname, self.info["udp_port"])
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)
        self.joints = self.info["joints"]
        self.source = source_factory(self.joints)
        self.lock = threading.Lock()
        self.latest: Optional[State] = None
        self.states = self.state_gaps = self.reordered = self.sent = self.leader_misses = 0
        self.first_state_seq = None
        self.rtt_ms: list[float] = []
        self.arrival_ms: list[float] = []
        self.tracking: list[float] = []
        self._arrived = None
        self.done = threading.Event()
        self.target: Optional[list[float]] = None

    def _receive(self) -> None:
        while not self.done.is_set():
            try:
                data = self.sock.recv(MAX_DATAGRAM + 1)
            except (TimeoutError, OSError):
                continue
            now = time.monotonic()
            s = self.channel.open_state(data)
            if s is None:
                continue
            with self.lock:
                self.states += 1
                if self.first_state_seq is None:
                    self.first_state_seq = s.seq
                if self.latest is not None and s.seq <= self.latest.seq:
                    self.reordered += 1
                    continue
                if self._arrived is not None:
                    self.arrival_ms.append((now - self._arrived) * 1e3)
                self._arrived = now
                if s.echo_command_seq and (self.latest is None or s.echo_command_seq > self.latest.echo_command_seq):
                    self.rtt_ms.append(now * 1e3 - s.echo_sent_us / 1e3 - s.residence_us / 1e3)
                self.latest = s
                if self.target is not None and s.phase == "following":
                    self.tracking.append(max(abs(a - b) for a, b in zip(self.target, s.q)))

    def run(self, seconds: Optional[float] = None, report: Optional[Callable[[dict], None]] = None,
            stop: Optional[threading.Event] = None) -> dict:
        receiver = threading.Thread(target=self._receive, daemon=True, name="teleop-state")
        receiver.start()
        start = time.monotonic()
        next_report, i = start + 1.0, 0
        try:
            while (seconds is None or time.monotonic() - start < seconds) and not (stop and stop.is_set()):
                with self.lock:
                    echo = self.latest.seq if self.latest else 0
                sampled = time.monotonic()
                q = self.source.read()
                if q is None:
                    self.leader_misses += 1
                else:
                    self.target = q
                    self._send(Command(self.sent + 1, int(sampled * 1e6), self.deadman(), echo, tuple(q),
                                       getattr(self.source, "trigger", False)))
                if report and time.monotonic() >= next_report:
                    next_report += 1.0
                    report(self.summary())
                i += 1
                time.sleep(max(0.0, start + i / RATE_HZ - time.monotonic()))
                if time.monotonic() - start - i / RATE_HZ > 0.1:
                    i = int((time.monotonic() - start) * RATE_HZ)
        finally:
            for _ in range(5):
                if self.target is not None:
                    self._send(Command(self.sent + 1, int(time.monotonic() * 1e6), False, 0, tuple(self.target)))
                    time.sleep(0.01)
            time.sleep(0.5)
            self.done.set()
            receiver.join(1.0)
        return self.summary()

    def _send(self, c: Command) -> None:
        self.sent += 1
        try:
            self.sock.sendto(self.channel.seal_command(c), self.address)
        except OSError:
            pass

    def summary(self) -> dict:
        with self.lock:
            s = self.latest
            expected = 0 if s is None else s.seq - self.first_state_seq + 1
            r, g = list(self.rtt_ms), list(self.arrival_ms)
            stats = lambda v: {k: round(percentile(v, p), 1) for k, p in   # noqa: E731
                               (("p50", .5), ("p95", .95), ("p99", .99), ("max", 1.0))}
            return {"phase": s.phase if s else None, "sent": self.sent, "states": self.states,
                    "state_loss_pct": round(100 * (1 - self.states / expected), 3) if expected else None,
                    "reordered": self.reordered, "leader_misses": self.leader_misses, "rtt_ms": stats(r),
                    "state_gap_ms": stats(g), "encoder_age_ms_max": max(s.age_ms) if s else None,
                    "leader_error_deg_p95": round(math.degrees(percentile(self.tracking, .95)), 2) if self.tracking else None,
                    "q_deg": [round(math.degrees(v), 1) for v in s.q] if s else None}

    def close(self) -> None:
        self.done.set()
        self.source.close()
        self.sock.close()
        try:
            self.client._request("DELETE", f"/v1/teleop/sessions/{self.session}")
        except StationError:
            pass


def _line(s: dict) -> str:
    r, g = s["rtt_ms"], s["state_gap_ms"]
    return (f"{s['phase'] or 'no reply':<10} rtt {r['p50']}/{r['p95']}/{r['p99']} ms  gap p99 {g['p99']} max {g['max']} ms  "
            f"loss {s['state_loss_pct']}%  q {s['q_deg']}")


def command(client: StationClient, a) -> int:
    if a.action == "park":
        if input("The arm will move back to rest. Is the area clear on site? Type 'clear': ").strip() != "clear":
            return 1
        client.timeout = 120.0
        print(json.dumps(client._post("/v1/stop", {"confirm_clear": True})))
        return 0
    kind, _, port = (a.leader or "").partition(":")
    if kind != "star" or not port:
        print("mm: --leader must be star:<serial port>", file=sys.stderr)
        return 2
    drive = a.action == "drive"
    op = Operator(client, lambda joints: StarSource(port, joints), mac_deadman() if drive else lambda: False)
    try:
        if drive and op.info["torque"] == "off":
            if input("Torque will come ON. Has someone on site confirmed the area is clear, with a hand on the e-stop? "
                     "Type 'clear': ").strip() != "clear":
                return 1
            client._post("/v1/teleop/enable", {"session": op.session, "confirm_clear": True})
        if drive:
            print("Hold Control+Option to move. Ctrl-C ends with the arm holding; then run `mm teleop park`.")
        try:
            result = op.run(a.seconds, None if a.json else lambda s: print(_line(s), flush=True))
        except KeyboardInterrupt:
            result = op.summary()
        result["host"] = client.status()
        print(json.dumps(result, indent=2))
        return 0
    finally:
        op.close()
