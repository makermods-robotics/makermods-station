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
from .hand import Clutch, HandReading
from .wire import MAX_DATAGRAM, Channel, Command, PoseCommand, State

RATE_HZ = 100.0
NEUTRAL_AFTER_S = 1.0      # a hand not read for this long must be seen with everything let go before it moves the arm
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
        self.leader = StarLeader(port)
        names = self.leader.mapper.names
        self.index = [names.index(j) for j in joints]
        self.leader.connect()

    def read(self) -> Optional[list[float]]:
        q = self.leader.read()
        if q is None or any(self.leader.misses.values()):
            return None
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
        self.presses, self._pressed = 0, False
        self.first_state_seq = None
        self.rtt_ms: list[float] = []
        self.arrival_ms: list[float] = []
        self.tracking: list[float] = []
        self._arrived = None
        self.done = threading.Event()
        self.target: Optional[list[float]] = None
        self.leader_read_at = time.monotonic()
        # A source of HandReading drives the tool and has a clutch of its own (see _step_hand).
        self.hands = bool(getattr(self.source, "hands", False))
        if self.hands:
            self.source.attach(self.info)
        self.clutch = Clutch()
        self.press_key: Optional[tuple] = None
        self.reading: Optional[HandReading] = None
        self.idle = True                     # the source's clutch is released: the arm holds by design
        # When a reading last showed everything let go, and since when one has to: each written by one thread only.
        self._neutral_at = self._neutral_after = -math.inf
        self._hand_at = -math.inf            # when the newest reading arrived

    @property
    def stops(self) -> int:
        """How often the source's stop button has been pressed, also before this operator."""
        return self.source.stops if self.hands else 0

    def wait_for_neutral(self) -> None:
        """What is held now does not count: the next press must be a new one."""
        self._neutral_after = time.monotonic()

    @property
    def neutral(self) -> bool:
        """Whether the hand has been seen with everything let go, so that what it holds is a press made since."""
        return self._neutral_at > self._neutral_after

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
                if self.hands:
                    self._step_hand(self.source.read(), sampled, echo)
                else:
                    self._step_joints(self.source.read(), sampled, echo)
                if report and time.monotonic() >= next_report:
                    next_report += 1.0
                    report(self.summary())
                i += 1
                time.sleep(max(0.0, start + i / RATE_HZ - time.monotonic()))
                if time.monotonic() - start - i / RATE_HZ > 0.1:
                    i = int((time.monotonic() - start) * RATE_HZ)
        finally:
            for _ in range(5):
                if self.hands and self.press_key is not None:
                    self._send_hand(False, int(time.monotonic() * 1e6), 0)
                    time.sleep(0.01)
                elif self.target is not None:
                    self._send(Command(self.sent + 1, int(time.monotonic() * 1e6), False, 0, tuple(self.target), self.presses))
                    time.sleep(0.01)
            time.sleep(0.5)
            self.done.set()
            receiver.join(1.0)
        return self.summary()

    def _step_joints(self, q: Optional[list[float]], sampled: float, echo: int) -> None:
        # Also while the leader misses readings: a release and a new press in that time must still count.
        pressed = self.deadman()
        self.presses = (self.presses + (pressed and not self._pressed)) & 0xFFFFFFFF
        self._pressed = pressed
        if q is not None:
            self.target, self.leader_read_at = q, sampled
            self._send(Command(self.sent + 1, int(sampled * 1e6), pressed, echo, tuple(q), self.presses))
        else:
            self.leader_misses += 1
            if not pressed and self.target is not None:
                self._send(Command(self.sent + 1, int(sampled * 1e6), False, echo, tuple(self.target), self.presses))

    def _step_hand(self, r: Optional[HandReading], sampled: float, echo: int) -> None:
        """The deadman and the source's clutch together make a press. A new clutch press, a change of mode or a
        deadman that comes back is a new press, which the host anchors at the arm's measured pose; the hand's
        origin is taken at the same moment, so the arm never jumps to make up for motion made while it held."""
        engaged = self.deadman()      # before neutral is looked at: control that starts asks for a new one first
        if r is None:
            self.leader_misses += 1
        else:
            self.leader_read_at = sampled
            if not r.held:
                self._neutral_at = r.at
            elif r.at - self._hand_at >= NEUTRAL_AFTER_S:
                self._neutral_at = -math.inf
            self._hand_at = r.at
        ready = self._ready()
        pressed = (r is not None and r.mode is not None and (r.mode == "pose" or ready is not None)
                   and engaged and self.neutral)
        key = (r.mode, r.clutch) if pressed else None
        if pressed and (not self._pressed or key != self.press_key):
            self.presses = (self.presses + 1) & 0xFFFFFFFF
            r = self.source.unfiltered()
            self.clutch.begin(r)
            self.press_key = key
        self._pressed, self.idle = pressed, not pressed
        # Sent also before the first press: the host answers only an operator it hears.
        if self.press_key is None:
            self.press_key = ("pose", 0)
        if r is not None:
            self.reading = r
        self._send_hand(pressed, int(sampled * 1e6), echo, ready)
        self.source.feedback(self.latest, pressed)

    def _ready(self) -> Optional[tuple[float, ...]]:
        """The host's ready pose, its unset joints (the gripper) where the arm is."""
        ready, s = self.info.get("ready"), self.latest
        if not ready or s is None:
            return None
        return tuple(q if v is None else v for v, q in zip(ready, s.q))

    def _send_hand(self, pressed: bool, sent_us: int, echo: int, ready: Optional[tuple] = None) -> None:
        if self.press_key[0] == "ready":
            target = ready or (tuple(self.latest.q) if self.latest else None)
            if target is not None:
                self.target = list(target)
                self._send(Command(self.sent + 1, sent_us, pressed, echo, target, self.presses))
            return
        r = self.reading
        move, turn = self.clutch.motion(r) if r is not None else ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        self.target = None
        self._send_pose(PoseCommand(self.sent + 1, sent_us, pressed, echo, self.presses, move, turn,
                                    r.grip if r is not None else 1.0))

    def _send_pose(self, c: PoseCommand) -> None:
        self.sent += 1
        try:
            self.sock.sendto(self.channel.seal_pose(c), self.address)
        except OSError:
            pass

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
                    "q_deg": [round(math.degrees(v), 1) for v in s.q] if s else None,
                    **({"leader": self.source.status()} if self.hands else {})}

    def close(self) -> None:
        self.done.set()
        self.source.close()
        self.sock.close()
        try:
            self.client._request("DELETE", f"/v1/teleop/sessions/{self.session}")
        except StationError:
            pass


class Leader:
    """Opens a leader for the follower's joints. ``hands``: it drives the tool, with a clutch of its own."""

    def __init__(self, open_source, hands: bool):
        self.open_source, self.hands = open_source, hands

    def __call__(self, joints):
        return self.open_source(joints)


def leader(text: str, a=None) -> Leader:
    """star:<serial port> or quest3s:<left|right>."""
    kind, _, where = text.partition(":")
    if kind == "star" and where:
        return Leader(lambda joints: StarSource(where, joints), hands=False)
    if kind == "quest3s" and where in ("left", "right"):
        def quest(joints):
            from .quest import Quest3sSource, link_for
            return Quest3sSource(link_for(a), where)
        return Leader(quest, hands=True)
    raise ValueError(f"a leader is star:<serial port> or quest3s:<left|right>, not {text!r}")


def _line(s: dict) -> str:
    r, g = s["rtt_ms"], s["state_gap_ms"]
    return (f"{s['phase'] or 'no reply':<10} rtt {r['p50']}/{r['p95']}/{r['p99']} ms  gap p99 {g['p99']} max {g['max']} ms  "
            f"loss {s['state_loss_pct']}%  q {s['q_deg']}" + (f"  {s['leader']}" if "leader" in s else ""))


def warn_of_torque(name: str, client: StationClient) -> None:
    try:
        torque = client.status()["torque"]
    except StationError as e:
        torque = f"unknown ({e.message})"
    if torque != "off":
        print(f"{name}: torque is {torque.upper()} and the arm holds. Park it: mm --host "
              f"{client.url.removeprefix('http://')} teleop park", file=sys.stderr, flush=True)


def command(client: StationClient, a) -> int:
    if a.action == "park":
        if input("The arm will move back to rest. Is the area clear on site? Type 'clear': ").strip() != "clear":
            return 1
        client.timeout = 120.0
        print(json.dumps(client._post("/v1/stop", {"confirm_clear": True})))
        return 0
    try:
        if a.action == "drive" and a.arm:
            from .cockpit import drive as drive_arms
            return drive_arms(client.token, a)
        source = leader(a.leader or "", a)
    except ValueError as e:
        print(f"mm: {e}", file=sys.stderr)
        return 2
    drive = a.action == "drive"
    if not drive:
        deadman = lambda: False   # noqa: E731
    elif source.hands:
        deadman = lambda: True    # noqa: E731   the controller's grip is the deadman
    else:
        deadman = mac_deadman()
    op = Operator(client, source, deadman)
    try:
        if drive and op.info["torque"] == "off":
            if input("Torque will come ON. Has someone on site confirmed the area is clear, with a hand on the e-stop? "
                     "Type 'clear': ").strip() != "clear":
                return 1
            client._post("/v1/teleop/enable", {"session": op.session, "confirm_clear": True})
        if drive:
            print(f"Hold {'the grip' if source.hands else 'Control+Option'} to move. "
                  f"{'B, Y or ' if source.hands else ''}Ctrl-C ends with the arm holding; then run `mm teleop park`.")
        stop, stops = threading.Event(), op.stops
        op.wait_for_neutral()

        def end_on_stop_button() -> None:
            while not stop.wait(0.02):
                if op.stops != stops:
                    stop.set()
        threading.Thread(target=end_on_stop_button, daemon=True).start()
        try:
            result = op.run(a.seconds, None if a.json else lambda s: print(_line(s), flush=True), stop)
        except KeyboardInterrupt:
            result = op.summary()
        result["host"] = client.status()
        print(json.dumps(result, indent=2))
        return 0
    finally:
        op.close()
        if drive:
            warn_of_torque("the arm", client)
