"""Teleoperation on the worst of a recorded satellite link.

A scripted leader lifts each arm to a hover pose and swings every actuator by 10 degrees. Between the operators and
their hosts every packet waits as long as pings between an operator and a site on Starlink waited, and is lost where
they were lost. The motors trail their commands by what the real arm trailed in the same session.

The first replay runs in simulated time, so its numbers are the same on every computer: the follower, the cockpit and
the wire types are the real ones, the host's and the operator's loops are repeated here. The last test sends the same
replay through the real processes in real time, on request:

    MM_REPLAY_HOSTS=sim python -m pytest tests/test_teleop_replay.py -s        # simulated motors
    MM_REPLAY_HOSTS=left=<site>:8700,right=<site>:8701 MM_TOKEN=... MM_REPLAY_EVIDENCE=<folder outside any repo> \\
        python -m pytest tests/test_teleop_replay.py -s                        # real arms

Real arms need `mm-teleop-host --allow-motion`, the arm folded at rest and nobody near it. MM_REPLAY_TRACE=<file.json>
saves every sample of a run.
"""

import heapq
import json
import math
import os
import queue
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import pytest

pytest.importorskip("metal_arm")
from metal_arm.arm import ArmState
from metal_arm.kinematics import chain_from_config
from metal_arm.testing import simulated_arm

from makermods_station.client import StationClient
from makermods_station.teleop import cockpit as cockpit_mod
from makermods_station.teleop.cockpit import ArmSpec, Cockpit
from makermods_station.teleop.control import Follower, Limits
from makermods_station.teleop.host import RATE_HZ
from makermods_station.teleop.operator import Operator
from makermods_station.teleop.wire import Command, State
from metal_arm.teleop import SpeedCap
from test_teleop_host import Site, short_quiet_time, until  # noqa: F401

# Round trips of pings from the operator to the site every 0.2 s, in ms; 0: no reply. Four stretches of 15 s out of
# 50 minutes over Starlink on 2026-12-02: the longest run of losses, losses at satellite handovers, the operator's
# Wi-Fi sharing its radio with AWDL, and the longest delay.
PING_S = 0.2
RECORDED_RTT_MS = (
    71, 61, 46, 108, 46, 47, 69, 46, 55, 56, 45, 116, 51, 66, 45, 40, 96, 40, 62, 55, 50, 129, 52, 54, 96, 57, 51,
    39, 45, 127, 48, 55, 59, 134, 100, 70, 74, 95, 53, 140, 51, 43, 0, 0, 0, 0, 46, 120, 50, 55, 53, 46, 116, 55,
    52, 99, 50, 54, 64, 51, 158, 69, 49, 92, 49, 171, 96, 86, 116, 120, 147, 88, 54, 116, 48,

    68, 50, 45, 42, 100, 77, 58, 59, 84, 143, 72, 44, 112, 50, 63, 48, 52, 128, 44, 70, 66, 64, 113, 70, 79, 79, 35,
    45, 70, 48, 102, 55, 61, 53, 61, 135, 87, 62, 87, 56, 118, 42, 58, 76, 66, 68, 68, 64, 122, 78, 39, 55, 43, 106,
    105, 108, 0, 170, 141, 149, 261, 154, 40, 172, 0, 0, 274, 0, 203, 162, 195, 0, 107, 241, 0,

    71, 91, 81, 56, 72, 83, 189, 123, 85, 103, 95, 262, 110, 245, 98, 111, 146, 110, 122, 206, 158, 161, 73, 103, 0,
    0, 214, 115, 116, 120, 95, 106, 114, 89, 142, 83, 131, 248, 0, 175, 102, 79, 162, 0, 193, 101, 110, 134, 90,
    120, 121, 139, 169, 474, 270, 224, 100, 214, 250, 113, 188, 86, 0, 99, 0, 297, 94, 106, 148, 0, 181, 87, 60,
    164, 177,

    98, 185, 130, 58, 47, 64, 110, 98, 53, 71, 70, 139, 128, 66, 101, 130, 57, 50, 74, 97, 137, 55, 57, 214, 372,
    455, 605, 943, 896, 768, 744, 556, 416, 257, 206, 213, 179, 113, 172, 108, 78, 97, 134, 127, 40, 115, 112, 75,
    66, 80, 138, 111, 64, 60, 55, 116, 105, 54, 91, 88, 140, 132, 44, 117, 91, 79, 60, 60, 280, 114, 47, 52, 45,
    124, 112,
)
QUIET_RTT_MS = 60
# Not from the recording, which has no outage this long: the link gone while the leader keeps moving.
OUTAGE_S = (61.0, 63.5)

# How long each motor's encoder trailed its command while following in the same session, in s.
MOTOR_LAG_S = {"shoulder_pan": 0.07, "shoulder_lift": 0.09, "elbow_flex": 0.09, "wrist_flex": 0.13,
               "wrist_yaw": 0.05, "wrist_roll": 0.05, "gripper": 0.03}

HOVER = {"shoulder_lift": math.radians(-40.0), "elbow_flex": math.radians(40.0), "gripper": math.radians(15.0)}
SWING = math.radians(10.0)
SWING_PERIOD_S = 2.0
LIFT_S, SWING_S, TOGETHER_S = 4.0, 8.0, 8.0
LIMIT_MARGIN = math.radians(2.0)
SAMPLE_S = 0.02
STEP_S = 0.005
TICK_S = 2 * STEP_S

LIMITS = Limits()
STALL_S = 0.1              # a host without a command it can accept for longer than this: the link has stalled
LONG_STALL_S = 0.75        # a stall at least this long may pause the arms; a shorter one never does
RETURN_S = 0.6             # moving again this soon after a stall that did not pause the arms
RESUME_S = 2.0             # and this soon after one that did
REJOINED = math.radians(3.0)     # the arm counts as back with the leader within this of it
REJOIN_S = 1.5             # back with the leader this soon after a stall that did not pause the arms
REJOIN_PAUSED_S = 3.0      # and this soon after one that did
OVERHEAD_S = 6.0           # time not following a live leader beyond the link's own stalls, over the whole replay
BLIP_S = 0.3               # a hold with no stall behind it is this computer's own, and lasts no longer than this
STILL_AFTER_S = 0.7        # without a command for this long the arm stands still
STILL_SPEED = 0.03         # rad/s
SPEED_SLACK = 1.15         # on the speed of the arm itself, read from samples 0.1 s apart
STEADY_S = 1.0             # following for this long: no longer catching up
ERROR_P95 = math.radians(8.0)    # the arm behind the leader in steady following


def one_way_s(t: Optional[float]) -> Optional[float]:
    """How long a packet sent ``t`` seconds into the replay travels, or None when it is lost."""
    if t is None or t < 0:
        return QUIET_RTT_MS / 2000
    if OUTAGE_S[0] <= t < OUTAGE_S[1]:
        return None
    i = int(t / PING_S)
    if i + 1 >= len(RECORDED_RTT_MS):
        return QUIET_RTT_MS / 2000
    before, after = RECORDED_RTT_MS[i], RECORDED_RTT_MS[i + 1]
    # A lost ping shows the link down at one instant. Everything up to the pings that did return is dropped as
    # well: the longest outage the recording allows.
    if not before or not after:
        return None
    return (before + (after - before) * (t / PING_S - i)) / 2000


def stalls() -> list[tuple[float, float]]:
    """Spans of a host's time without a command it can accept: lost, overtaken by a later one, or made on a state
    older than the follower takes."""
    steps = round(duration(len(MOTOR_LAG_S)) / TICK_S)
    lands = [None if (delay := one_way_s(k * TICK_S)) is None else k * TICK_S + delay for k in range(steps + 1)]
    arriving = sorted((land, k) for k, land in enumerate(lands) if land is not None)
    usable, state, seen = [], 0, 0
    for k, land in enumerate(lands):
        while seen < len(arriving) and arriving[seen][0] <= k * TICK_S:
            state, seen = max(state, arriving[seen][1]), seen + 1
        if land is not None and land - state * TICK_S <= LIMITS.max_echo_age_s:
            usable.append((land, k))
    accepted, newest, usable = [], -1, set(usable)
    for land, k in arriving:
        if k > newest:
            newest = k
            if (land, k) in usable:
                accepted.append(land)
    return [(a, b) for a, b in zip(accepted, accepted[1:]) if b - a > STALL_S]


def duration(joints: int) -> float:
    return 2 * LIFT_S + joints * SWING_S + TOGETHER_S


def hover_pose(config, rest: list[float]) -> list[float]:
    return [min(j.hi - SWING - LIMIT_MARGIN, max(j.lo + SWING + LIMIT_MARGIN, HOVER.get(j.name, q)))
            for j, q in zip(config.joints, rest)]


def routine(t: float, rest: list[float], hover: list[float]) -> list[float]:
    """The leader's pose ``t`` seconds in: up to the hover pose, each actuator in turn through four swings, all of
    them together through two slower ones of half the size, and back down."""
    def blend(a, b, f):
        f = (1 - math.cos(math.pi * min(1.0, max(0.0, f)))) / 2
        return [x + (y - x) * f for x, y in zip(a, b)]

    if t < LIFT_S:
        return blend(rest, hover, t / LIFT_S)
    t -= LIFT_S
    if t < len(rest) * SWING_S:
        q, i = list(hover), int(t / SWING_S)
        q[i] += SWING * math.sin(2 * math.pi * (t - i * SWING_S) / SWING_PERIOD_S)
        return q
    t -= len(rest) * SWING_S
    if t < TOGETHER_S:
        return [h + SWING / 2 * math.sin(math.pi * t / SWING_PERIOD_S) for h in hover]
    return blend(hover, rest, (t - TOGETHER_S) / LIFT_S)


class SimOperator:
    """What a cockpit driver reads from an operator."""

    def __init__(self):
        self.latest: Optional[State] = None
        self.sent = self.presses = self.stops = 0
        self.pressed = self.hands = False
        self.rtt_ms: list[float] = []
        self._arrived: Optional[float] = None


class SimDriver(cockpit_mod.Driver):
    """A cockpit driver without its thread: the simulation plays the operator."""

    def __init__(self, name: str, clock):
        self.spec, self.clock = ArmSpec(name, None, None), clock
        self.op, self.error = SimOperator(), None
        self._stops = 0
        self.held_since = self.refusing_since = None
        self.renew = threading.Event()

    def silent_s(self) -> float:
        return 1e9 if self.op._arrived is None else self.clock() - self.op._arrived

    def leader_silent_s(self) -> float:
        return 0.0


class SimArm:
    """One arm's operator, link, host and motors."""

    def __init__(self, config, driver: SimDriver, offset: int):
        joints = config.joints
        self.driver, self.offset = driver, offset
        self.follower = Follower([(j.lo, j.hi) for j in joints], LIMITS, self._limiter, None, [j.name == "gripper" for j in joints])
        self.limiter, self.velocity = None, [0.0] * len(joints)
        self.lag = [MOTOR_LAG_S[j.name] / 2 for j in joints]
        self.pos = [min(j.hi, max(j.lo, 0.0)) for j in joints]
        self.halfway, self.target = list(self.pos), list(self.pos)
        self.up: list = []
        self.down: list = []
        self.state_seq, self.state_times, self.last_command = 0, {}, None
        self.delivered: Optional[Command] = None
        self.moving = 0
        self.fastest = self.hardest = 0.0

    def operate(self, t: float, q: list[float], deadman: bool) -> None:
        op = self.driver.op
        op.presses += deadman and not op.pressed
        op.pressed = deadman
        command = Command(op.sent + 1, int(t * 1e6), deadman, op.latest.seq if op.latest else 0, tuple(q), op.presses)
        op.sent += 1
        delay = one_way_s(t)
        if delay is not None:
            heapq.heappush(self.up, (t + delay, command.seq, command))

    def deliver(self, t: float) -> None:
        while self.up and self.up[0][0] <= t:
            command = heapq.heappop(self.up)[2]
            self.delivered = command
            made_on = self.state_times.get(command.echo_state_seq)
            if self.follower.receive(command, t, None if made_on is None else t - made_on):
                self.last_command = (command.seq, command.sent_us, t)
        op = self.driver.op
        while self.down and self.down[0][0] <= t:
            state = heapq.heappop(self.down)[2]
            if op.latest is None or state.seq > op.latest.seq:
                if state.echo_command_seq and (op.latest is None or state.echo_command_seq > op.latest.echo_command_seq):
                    op.rtt_ms.append(t * 1e3 - state.echo_sent_us / 1e3 - state.residence_us / 1e3)
                op.latest, op._arrived = state, t

    def host(self, t: float) -> None:
        action = self.follower.tick(t, self.pos)
        if action.target is None:
            self.moving = 0
            if action.hold:
                self.target = list(self.pos)
        else:
            self._shaped(action.target)
            self.target = list(action.target)
        if self.delivered is None:
            return
        self.state_seq += 1
        self.state_times[self.state_seq] = t
        self.state_times.pop(self.state_seq - 512, None)
        seq, sent_us, received = self.last_command or (0, 0, t)
        n = len(self.pos)
        state = State(self.state_seq, int(t * 1e6), self.follower.phase, seq, sent_us, int((t - received) * 1e6),
                      tuple(self.pos), (0.0,) * n, (0.0,) * n, (30.0,) * n, (0,) * n)
        delay = one_way_s(t)
        if delay is not None:
            heapq.heappush(self.down, (t + delay, state.seq, state))

    def _limiter(self, start: list[float]):
        self.limiter, self.velocity = SpeedCap(start), [0.0] * len(start)
        return self.limiter

    def _shaped(self, target: list[float]) -> None:
        """The speed of the commands themselves, and how fast the limiter changed its own speed: a command that
        catches a moving leader takes on the leader's speed at once, which the limiter allows. The first command
        after a hold starts from the arm, not from the last one."""
        capped = [i for i, free in enumerate(self.follower.free) if not free]
        last = self.target if self.moving else self.pos
        self.fastest = max(self.fastest, *(abs(target[i] - last[i]) / TICK_S for i in capped))
        self.hardest = max(self.hardest, *(abs(self.limiter.velocity[i] - self.velocity[i]) / TICK_S for i in capped))
        self.velocity, self.moving = list(self.limiter.velocity), self.moving + 1

    def sample(self, t: float, leader: list[float]) -> dict:
        accepted = self.last_command[2] if self.last_command else -math.inf
        row = {"phase": self.follower.phase, "command_age": t - accepted, "deadman": self.delivered.deadman,
               "leader": leader, "sent": list(self.delivered.q), "pos": list(self.pos), "site_s": t,
               "torque": [0.0] * len(self.pos), "temp": [30.0] * len(self.pos), "motor": list(self.target),
               "command_speed": self.fastest, "command_acceleration": self.hardest}
        self.fastest = self.hardest = 0.0
        return row

    def move(self) -> None:
        for i, lag in enumerate(self.lag):
            step = 1 - math.exp(-STEP_S / lag)
            self.halfway[i] += (self.target[i] - self.halfway[i]) * step
            self.pos[i] += (self.halfway[i] - self.pos[i]) * step


def simulate(arms=("left", "right")) -> tuple[list[dict], list[str]]:
    config = simulated_arm()[0].config
    now = [-3.0]
    cockpit = Cockpit([], clock=lambda: now[0])
    cockpit.done.set()
    sims = {name: SimArm(config, SimDriver(name, lambda: now[0]), offset) for offset, name in enumerate(arms)}
    cockpit.drivers = [a.driver for a in sims.values()]
    rest = next(iter(sims.values())).pos[:]
    hover = hover_pose(config, rest)
    rows, end = [], duration(len(rest))
    for k in range(round((end - now[0]) / STEP_S)):
        t = now[0] = -3.0 + k * STEP_S
        cockpit.seen("page")
        if k == round(1.0 / STEP_S):
            cockpit.start("page", 1)
        leader = routine(t, rest, hover) if t >= 0 else rest
        for a in sims.values():
            a.deliver(t)
            if (k + a.offset) % 2 == 0:
                a.operate(t, leader, cockpit.engaged and cockpit.paused_at is None)
                a.host(t)
            a.move()
        if k % round(cockpit_mod.WATCH_S / STEP_S) == 0:
            cockpit._check()
        if t >= 0 and k % round(SAMPLE_S / STEP_S) == 0:
            delay = one_way_s(t)
            rows.append({"t": t, "rtt_ms": None if delay is None else 2000 * delay, "paused": cockpit.paused_at is not None,
                         "engaged": cockpit.engaged, "message": cockpit.message,
                         "arms": {name: a.sample(t, leader) for name, a in sims.items()}})
    return rows, [j.name for j in config.joints]


class Link:
    def __init__(self):
        self.started: Optional[float] = None

    def elapsed(self) -> Optional[float]:
        return None if self.started is None else time.monotonic() - self.started


@dataclass
class Tap:
    """What the site sent and was sent, seen where the link meets the site."""
    command: Optional[object] = None
    state: Optional[object] = None


class LinkedSocket:
    """An operator's UDP socket behind the recorded link, in both directions."""

    def __init__(self, sock, link: Link, channel, tap: Tap):
        self.sock, self.link, self.channel, self.tap = sock, link, channel, tap
        self.waiting: list = []
        self.count = 0
        self.ready = threading.Condition()
        self.arrived: queue.Queue = queue.Queue()
        self.closed = False
        sock.settimeout(0.05)
        for target in (self._listen, self._release):
            threading.Thread(target=target, daemon=True).start()

    def sendto(self, data: bytes, address) -> None:
        self._travel(data, address)

    def recv(self, size: int) -> bytes:
        try:
            return self.arrived.get(timeout=0.2)
        except queue.Empty:
            raise TimeoutError from None

    def close(self) -> None:
        self.closed = True
        self.sock.close()

    def _travel(self, data: bytes, address) -> None:
        delay = one_way_s(self.link.elapsed())
        if delay is None:
            return
        with self.ready:
            self.count += 1
            heapq.heappush(self.waiting, (time.monotonic() + delay, self.count, data, address))
            self.ready.notify()

    def _listen(self) -> None:
        while not self.closed:
            try:
                data = self.sock.recv(2048)
            except TimeoutError:
                continue
            except OSError:
                return
            state = self.channel.open_state(data)
            if state is not None:
                self.tap.state = state
            self._travel(data, None)

    def _release(self) -> None:
        while not self.closed:
            with self.ready:
                wait = self.waiting[0][0] - time.monotonic() if self.waiting else 0.05
                if wait > 0:
                    self.ready.wait(min(wait, 0.05))
                    continue
                _, _, data, address = heapq.heappop(self.waiting)
            if address is None:
                self.arrived.put(data)
                continue
            self.tap.command = self.channel.open_command(data)
            try:
                self.sock.sendto(data, address)
            except OSError:
                return


class ScriptedLeader:
    def __init__(self, link: Link, tap: Tap, rest: list[float], hover: list[float]):
        self.link, self.tap, self.rest, self.hover = link, tap, rest, hover

    def read(self) -> list[float]:
        t = self.link.elapsed()
        return list(self.rest) if t is None else routine(t, self.rest, self.hover)

    def close(self) -> None:
        pass


class LinkedOperator(Operator):
    def __init__(self, client, source_factory, deadman=lambda: False):
        super().__init__(client, source_factory, deadman)
        leader = self.source.source    # the cockpit wraps the leader it was given
        self.sock = LinkedSocket(self.sock, leader.link, self.channel, leader.tap)


class Inertia(threading.Thread):
    """Simulated motors that reach a commanded position late: two lags in a row, so they start without a jump and
    trail a steady motion by ``MOTOR_LAG_S``."""

    def __init__(self, sims):
        super().__init__(daemon=True)
        self.motors = [(m, MOTOR_LAG_S[name] / 2) for sim in sims for name, m in sim.motors.items()]
        self.done = threading.Event()
        for m, _ in self.motors:
            m.track = False
            m.halfway = m.position
        self.start()

    def run(self) -> None:
        last = time.monotonic()
        while not self.done.wait(0.005):
            now = time.monotonic()
            dt, last = now - last, now
            for m, lag in self.motors:
                moving = m.enabled and m.last_kp > 0 and m.commands
                goal = m.commands[-1][0] if moving else m.position
                if not moving:
                    m.halfway = m.position
                step = 1 - math.exp(-dt / lag)
                m.halfway += (goal - m.halfway) * step
                position = m.position + (m.halfway - m.position) * step
                m.velocity, m.position = (position - m.position) / dt, position


@dataclass
class Stations:
    clients: dict[str, StationClient]
    sites: dict[str, Site]

    @property
    def real(self) -> bool:
        return not self.sites


@pytest.fixture
def stations():
    hosts = os.environ.get("MM_REPLAY_HOSTS")
    if hosts != "sim":
        yield Stations({name: StationClient(address, timeout=60.0) for name, address in
                        (entry.split("=", 1) for entry in hosts.split(","))}, {})
        return
    sites = {"left": Site(), "right": Site()}
    inertia = Inertia([s.sim for s in sites.values()])
    yield Stations({name: s.client for name, s in sites.items()}, sites)
    inertia.done.set()
    for s in sites.values():
        s.close()


def spans(flags: list[bool], times: list[float]) -> list[tuple[float, float]]:
    out, start = [], None
    for flag, t in zip(flags, times):
        if flag and start is None:
            start = t
        elif not flag and start is not None:
            out.append((start, t))
            start = None
    if start is not None:
        out.append((start, times[-1]))
    return out


def percentile(values: list[float], p: float) -> float:
    s = sorted(values)
    return s[min(len(s) - 1, int(len(s) * p))]


def test_the_hover_pose_leaves_room_for_every_swing():
    config = simulated_arm()[0].config
    chain = chain_from_config(config)
    rest = [min(j.hi, max(j.lo, 0.0)) for j in config.joints]
    hover = hover_pose(config, rest)
    height = lambda q: chain.fk(q[:chain.n])[2, 3]   # noqa: E731
    assert 0.10 <= height(hover) - height(rest) <= 0.20
    for k in range(round(duration(len(rest)) / 0.02) + 1):
        q = routine(k * 0.02, rest, hover)
        assert all(j.lo <= v <= j.hi for j, v in zip(config.joints, q))
        if LIFT_S <= k * 0.02 <= duration(len(rest)) - LIFT_S:
            assert height(q) - height(rest) >= 0.05


def test_the_arms_ride_out_the_recorded_link():
    rows, names = simulate()
    trace = os.environ.get("MM_REPLAY_TRACE")
    if trace:
        Path(trace).write_text(json.dumps({"joints": names, "stalls": stalls(), "rows": rows}))
    print("\n" + judge(rows, names))


def evidence_folder() -> Path:
    """Where a powered run is recorded, pass or fail: asked for before anything moves, and never inside a repository."""
    root = Path(os.environ.get("MM_REPLAY_EVIDENCE") or "")
    assert os.environ.get("MM_REPLAY_EVIDENCE") and root.is_dir(), "set MM_REPLAY_EVIDENCE to an existing folder"
    inside = subprocess.run(["git", "rev-parse", "--is-inside-work-tree"], cwd=root, capture_output=True, text=True)
    assert inside.stdout.strip() != "true", f"{root} is inside a git repository"
    return root


def parked(client: StationClient, rest: list[float]) -> bool:
    """Torque off, confirmed by every motor, with a fresh reading of every joint at rest."""
    try:
        status, state = client.status(), client.state()
        q, ages = state["q"], state["feedback_age_s"]
        return (status["state"] == ArmState.CONNECTED.value and status["torque"] == "off"
                and status["unconfirmed_motors"] == [] and len(q) == len(ages) == len(rest)
                and all(0.0 < age < 1.0 and abs(a - b) < math.radians(3.0) for a, b, age in zip(q, rest, ages)))
    except Exception:
        return False


@pytest.mark.skipif(not os.environ.get("MM_REPLAY_HOSTS"), reason="real time: set MM_REPLAY_HOSTS to sim or to hosts")
def test_the_same_replay_through_the_real_processes(stations, monkeypatch):
    config = simulated_arm()[0].config
    names = [j.name for j in config.joints]
    evidence = evidence_folder() if stations.real else None
    for name, c in stations.clients.items():
        status = c.status()
        assert status["torque"] == "off" and not status["unconfirmed_motors"], f"{name}: torque must be off before the replay"
    link, taps = Link(), {name: Tap() for name in stations.clients}
    rest = {name: list(c.state()["q"]) for name, c in stations.clients.items()}
    hover = {name: hover_pose(config, q) for name, q in rest.items()}
    monkeypatch.setattr(cockpit_mod, "Operator", LinkedOperator)
    cockpit = Cockpit([ArmSpec(name, c, lambda joints, name=name: ScriptedLeader(link, taps[name], rest[name], hover[name]))
                       for name, c in stations.clients.items()])
    phases = lambda: [d.phase for d in cockpit.drivers]   # noqa: E731
    rows, started, result, reason = [], time.strftime("%Y-%m-%dT%H:%M:%S"), "fail", ""
    powered, at_rest = [], {}
    try:
        assert until(lambda: all(p == "disarmed" for p in phases()))
        for d in cockpit.drivers:
            limits = [v for joint in d.op.info["limits"] for v in joint]
            assert d.op.info["joints"] == names and limits == pytest.approx([v for j in config.joints for v in (j.lo, j.hi)]), \
                f"{d.spec.name} is not the arm this replay was written for"
        time.sleep(0.3)
        for d in cockpit.drivers:
            powered.append(d.spec.name)
            d.spec.client._post("/v1/teleop/enable", {"session": d.op.session, "confirm_clear": True})
        assert until(lambda: phases() == ["held"] * len(taps)), cockpit.message
        # The first press needs a release that each site took after torque came on.
        sent = {d: d.sent() for d in cockpit.drivers}
        assert until(lambda: all(d.acknowledged(count + 5) for d, count in sent.items()))
        cockpit.start("page", 1)
        assert until(lambda: cockpit.seen("page") or phases() == ["following"] * len(taps), 5.0), cockpit.message

        end = duration(len(names))
        first = {name: tap.state for name, tap in taps.items()}
        link.started = time.monotonic()
        while (t := link.elapsed()) < end:
            cockpit.seen("page")
            delay = one_way_s(t)
            rows.append({"t": t, "rtt_ms": None if delay is None else 2000 * delay, "paused": cockpit.paused_at is not None,
                         "engaged": cockpit.engaged, "message": cockpit.message, "arms": {
                             name: {"phase": tap.state.phase, "command_age": tap.state.residence_us / 1e6,
                                    "deadman": tap.command.deadman, "leader": routine(t, rest[name], hover[name]),
                                    "sent": list(tap.command.q), "pos": list(tap.state.q), "site_s": tap.state.sent_us / 1e6,
                                    "torque": list(tap.state.tau),
                                    "temp": list(tap.state.temp),
                                    "motor": stations.sites[name].arm.get_commanded_positions() if name in stations.sites else None}
                             for name, tap in taps.items()}})
            time.sleep(max(0.0, link.started + len(rows) * SAMPLE_S - time.monotonic()))
        link.started = None
        for name, tap in taps.items():
            rate = (tap.state.seq - first[name].seq) / ((tap.state.sent_us - first[name].sent_us) / 1e6)
            assert rate >= 0.95 * RATE_HZ, (f"{name}: the host's loop ran at {rate:.0f} Hz instead of {RATE_HZ:.0f}; "
                                            "on a host this slow the run says nothing about the link")
        report = judge(rows, names)
        result = "pass"
    except BaseException as e:
        reason = f"{type(e).__name__}: {e}"
        raise
    finally:
        link.started = None
        try:
            cockpit.stop("replay finished")
            # Every arm this run asked torque of is parked and checked on its own: one that fails must not hide
            # another, and an arm the run never powered is not this run's to move.
            for name in powered:
                c = stations.clients[name]
                try:
                    c.timeout = 120.0
                    c._post("/v1/stop", {"confirm_clear": True})
                except Exception as e:
                    reason += f" Park of {name}: {e}."
                at_rest[name] = parked(c, rest[name])
        finally:
            cockpit.close()
            record(rows, names, stations, evidence, started, result, reason, at_rest)
            # Raised from here so that it also shows when the run itself has already failed.
            assert all(at_rest.values()), f"NOT VERIFIED AT REST WITH TORQUE OFF: {at_rest}.{reason}"
    print("\n" + report)


def judge(rows: list[dict], names: list[str]) -> str:
    """Raises when a run is not acceptable; otherwise the numbers of the run."""
    times = [r["t"] for r in rows]
    stalled = stalls()
    long_stalls = [s for s in stalled if s[1] - s[0] >= LONG_STALL_S]
    pauses = spans([r["paused"] for r in rows], times)
    lines = [f"replay {times[-1]:.0f} s; link stalls: {len(stalled)}, {len(long_stalls)} of them {LONG_STALL_S} s or longer, "
             f"longest {max(b - a for a, b in stalled):.2f} s; dashboard pauses: {len(pauses)}"]
    assert all(r["engaged"] for r in rows), f"control stopped by itself: {rows[-1]['message']}"
    for start, _ in pauses:
        assert any(a <= start <= b + 1.0 for a, b in long_stalls), f"paused at {start:.2f} s without a long stall"
    for arm in rows[0]["arms"]:
        a = [r["arms"][arm] for r in rows]
        assert not any(x["phase"] in ("fault", "disarmed") for x in a), f"{arm} faulted"
        holds, back, blips = spans([x["phase"] == "held" for x in a], times), [], 0
        for start, stop in holds:
            behind = [s for s in stalled if s[0] - 0.05 <= stop and s[1] + LIMITS.hold_after_s + 0.3 >= start]
            if not behind:
                blips += 1
                assert stop - start <= BLIP_S, f"{arm} held for {stop - start:.2f} s at {start:.2f} s without a stall"
                continue
            paused = any(p[0] <= stop and p[1] >= start for p in pauses)
            back.append((stop - behind[-1][1], paused, start))
            assert back[-1][0] <= (RESUME_S if paused else RETURN_S), \
                f"{arm} moved again {back[-1][0]:.2f} s after the stall that ended at {behind[-1][1]:.2f} s"
        window = round(0.1 / SAMPLE_S)
        capped = [i for i, joint in enumerate(names) if joint != "gripper"]    # the gripper moves at its motor's own limit
        speed = [max(abs(x["pos"][i] - y["pos"][i]) for i in capped) / max(x["site_s"] - y["site_s"], window * SAMPLE_S / 2)
                 for x, y in zip(a[window:], a)]
        assert max(speed) <= LIMITS.max_velocity * SPEED_SLACK, f"{arm} moved at {max(speed):.2f} rad/s"
        if "command_speed" in a[0]:
            fastest, hardest = max(x["command_speed"] for x in a), max(x["command_acceleration"] for x in a)
            assert fastest <= LIMITS.max_velocity * 1.001, f"{arm} was commanded at {fastest:.3f} rad/s"
            assert hardest <= LIMITS.max_acceleration * 1.001, f"{arm}'s commands sped up at {hardest:.2f} rad/s^2"
            assert not blips, f"{arm} held {blips} times without a stall"
        still = [v for v, x in zip(speed, a[window:]) if x["command_age"] > STILL_AFTER_S]
        assert still and max(still) <= STILL_SPEED, f"{arm} moved at {max(still, default=0):.3f} rad/s with no command for {STILL_AFTER_S} s"
        behind = [max(abs(x["leader"][i] - x["pos"][i]) for i in capped) for x in a]
        steady, since = [], -math.inf
        for x, t, e in zip(a, times, behind):
            if x["phase"] != "following":
                since = t
            elif t - since >= STEADY_S:
                steady.append(e)
        assert percentile(steady, 0.95) <= ERROR_P95, f"{arm} was {math.degrees(percentile(steady, 0.95)):.1f} deg behind the leader"
        rejoin, settle = [], round(0.2 / SAMPLE_S)
        for k, (start, stop) in enumerate(stalled):
            first = next(i for i, t in enumerate(times) if t >= stop)
            at = next((times[i] for i in range(first, len(times) - settle) if max(behind[i:i + settle]) < REJOINED), None)
            room = (stalled[k + 1][0] if k + 1 < len(stalled) else times[-1]) - stop
            paused = any(p[0] <= (stop + REJOIN_S if at is None else at) and p[1] >= start for p in pauses)
            limit = REJOIN_PAUSED_S if paused else REJOIN_S
            if at is None or at - stop > room:
                assert room < limit + settle * SAMPLE_S, \
                    f"{arm} was not back with the leader after the stall that ended at {stop:.2f} s"
                continue
            rejoin.append((at - stop, paused))
            assert at - stop <= limit, \
                f"{arm} was back with the leader {at - stop:.2f} s after the stall that ended at {stop:.2f} s"
        assert rejoin, f"{arm} was never back with the leader after a stall"
        lost = sum(after - t for x, t, after in zip(a, times, times[1:])
                   if x["phase"] != "following" or any(s <= t < b for s, b in stalled))
        overhead = lost - sum(b - s for s, b in stalled)
        assert overhead <= OVERHEAD_S, f"{arm} did not follow for {overhead:.1f} s more than the link was unusable"
        for i, joint in enumerate(names):
            swing = [x["pos"][i] for x, t in zip(a, times) if LIFT_S + i * SWING_S <= t < LIFT_S + (i + 1) * SWING_S]
            assert max(swing) - min(swing) >= 1.5 * SWING, f"{arm} {joint} swung only {math.degrees(max(swing) - min(swing)):.1f} deg"
        rode, resumed = [b for b, paused, _ in back if not paused], [b for b, paused, _ in back if paused]
        lines.append(
            f"{arm}: not following a live leader for {lost:.1f} s, {overhead:.1f} s more than the {lost - overhead:.1f} s the link was unusable\n"
            f"  {len(rode)} holds ridden out, moving again {max(rode, default=0):.2f} s after the link returned at worst; "
            f"{len(resumed)} under a pause, {max(resumed, default=0):.2f} s at worst\n"
            f"  back within {math.degrees(REJOINED):.0f} deg of the leader after a stall: "
            f"{max((r for r, paused in rejoin if not paused), default=0):.2f} s at worst without a pause, "
            f"{max((r for r, paused in rejoin if paused), default=0):.2f} s with one\n"
            f"  behind the leader in steady following: p50 {math.degrees(percentile(steady, 0.5)):.1f}, p95 "
            f"{math.degrees(percentile(steady, 0.95)):.1f}, max {math.degrees(max(steady)):.1f} deg; fastest {max(speed):.2f} rad/s"
            + (f"\n  {blips} holds with no stall behind them" if blips else ""))
    return "\n".join(lines)


def record(rows, names, stations: Stations, root: Optional[Path], started: str, result: str, reason: str, at_rest: dict) -> None:
    trace = os.environ.get("MM_REPLAY_TRACE")
    if trace:
        Path(trace).write_text(json.dumps({"joints": names, "stalls": stalls(), "rows": rows}))
    if root is None:
        return
    git = lambda *args: subprocess.run(["git", *args], capture_output=True, text=True, cwd=Path(__file__).parent).stdout.strip()   # noqa: E731
    for arm in stations.clients:
        folder = root / started[:10] / f"metal-{arm}" / f"{started[11:].replace(':', '')}_makermods-station_link-replay"
        folder.mkdir(parents=True)
        (folder / "run.json").write_text(json.dumps({
            "purpose": "Hover, then swing every actuator by 10 degrees while the link replays the worst of a recorded "
                       "Starlink session. A pass: no fault, short stalls ridden out, the arm back at rest with torque off.",
            "arm": f"metal-{arm}", "repo": "makermods-station", "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "commit": git("rev-parse", "HEAD"), "command": "python -m pytest tests/test_teleop_replay.py",
            "start": started, "end": time.strftime("%Y-%m-%dT%H:%M:%S"), "result": result if at_rest.get(arm, True) else "fail",
            "reason": reason + ("" if at_rest.get(arm, True) else " The arm was NOT verified at rest.")}, indent=1))
        with open(folder / "log.csv", "w") as f:
            f.write(",".join(["t_s"] + [f"{j}_{k}" for j in names for k in ("cmd", "pos", "torque", "temp_c")]) + "\n")
            for r in rows:
                x = r["arms"][arm]
                f.write(",".join([f"{r['t']:.3f}"] + [f"{v:.5f}" for i in range(len(names))
                                                      for v in (x["sent"][i], x["pos"][i], x["torque"][i], x["temp"][i])]) + "\n")
