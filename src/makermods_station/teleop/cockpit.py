"""Start/stop control of one or two remote arms from one page, each driven by its own leader.

``start`` engages every arm and ``stop`` holds every arm. Control also stops by itself, for all arms, when the page
that started it goes quiet, when a leader fails or when an arm faults; starting again is then a new press.

A stall shorter than ``RIDE_S`` is left to the host: its arm holds after 0.25 s without a command and moves again
by itself when commands return, through a slow sync if the leader has moved far. Operator Wi-Fi and satellite links
stall like this many times an hour, and pausing both arms for each one costs more than the stall itself.

A longer stall, or an arm that will not follow again by itself, pauses: every arm holds, and once all links have been
steady for ``STEADY_S`` and every host has acknowledged the release, each arm is engaged again, which the host begins
with a slow sync to its leader. Control ends when ``MAX_OUTAGE_S`` after a pause the arms have still not all moved
together again.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from ..client import StationClient, StationError
from .operator import Operator, warn_of_torque

log = logging.getLogger("makermods_station.teleop.cockpit")

PAGE_SILENT_S = 1.5
ENGAGE_GRACE_S = 1.0       # after a start or a resume an arm may take this long to show as moving
RECONNECT_S = 2.0
STALE_S = 0.3              # no packet from an arm for this long: its link is not steady
RIDE_S = 1.0               # the host resumes by itself after a shorter stall than this (Limits.auto_resume_s)
REFUSED_S = 0.2            # an arm that hears commands again and still holds for this long needs a release
HEARD_S = 0.2              # the host's newest accepted command is fresher than this: commands are arriving
LEADER_SILENT_S = 0.5      # no complete leader reading for this long: the leader has failed
STEADY_S = 0.5
ROUND_TRIP_S = 0.35        # a press made on a slower link than this would be refused (Limits.max_echo_age_s)
MAX_OUTAGE_S = 15.0
WATCH_S = 0.05
CONNECT_S = 10.0
STOP_PRESSED = "stop pressed on the leader"


@dataclass
class ArmSpec:
    name: str
    client: StationClient
    source: Optional[Callable[[list[str]], object]]    # opens the leader for these joints; None: view only


class WatchedSource:
    """Reports a failing leader at once: Operator.run() first spends half a second telling the host to hold."""

    def __init__(self, source, failed: Callable[[str], None]):
        self.source, self.failed = source, failed

    def read(self):
        try:
            return self.source.read()
        except Exception as e:
            self.failed(str(e))
            raise

    def close(self) -> None:
        self.source.close()

    def __getattr__(self, name):
        return getattr(self.source, name)


class Driver:
    """One arm's operator session, reconnected until closed."""

    def __init__(self, spec: ArmSpec, engaged: Callable[[], bool]):
        self.spec, self.engaged = spec, engaged
        self.op: Optional[Operator] = None
        self.error: Optional[str] = "connecting"
        self.closing, self.renew = threading.Event(), threading.Event()
        self.held_since: Optional[float] = None      # holding although control is engaged
        self._stops = 0                              # presses of the leader's stop button at the last look
        self.refusing_since: Optional[float] = None  # holding although commands arrive
        self.thread = threading.Thread(target=self._run, daemon=True, name=f"leader-{spec.name}")
        self.thread.start()

    @property
    def phase(self) -> Optional[str]:
        op = self.op
        return op.latest.phase if op is not None and op.latest is not None else None

    def _failed(self, error: str) -> None:
        self.error = error

    def silent_s(self) -> float:
        op = self.op
        return 1e9 if op is None or op._arrived is None else time.monotonic() - op._arrived

    def leader_silent_s(self) -> float:
        op = self.op
        # A leader with a clutch of its own lets go of it when its readings stop: a controller out of the
        # headset's sight holds its arm and need not end control of both.
        return 0.0 if op is None or op.hands else time.monotonic() - op.leader_read_at

    def hears_commands(self) -> bool:
        op = self.op
        s = op.latest if op is not None else None
        return s is not None and s.echo_command_seq > 0 and s.residence_us < HEARD_S * 1e6

    def round_trip_s(self) -> float:
        op = self.op
        measured = op.rtt_ms if op is not None else None
        return measured[-1] / 1e3 if measured else math.inf

    def acknowledged(self, seq: int) -> bool:
        op = self.op
        s = op.latest if op is not None else None
        return s is not None and s.echo_command_seq > seq

    def idle(self) -> bool:
        """The leader's own clutch is released, so this arm holds by design."""
        op = self.op
        return op is not None and op.hands and op.idle

    def fresh_start(self) -> None:
        """What the leader's own clutch or stop button did before control started does not count."""
        self.stop_asked()
        if self.op is not None and self.op.hands:
            self.op.wait_for_neutral()

    def stop_asked(self) -> bool:
        op = self.op
        if op is None:
            return False        # a press in the meantime counts once there is an operator again
        seen, self._stops = self._stops, op.stops
        return self._stops > seen

    def sent(self) -> int:
        op = self.op
        return -1 if op is None else op.sent

    def _run(self) -> None:
        while not self.closing.is_set():
            op = None
            try:
                op = Operator(self.spec.client, lambda joints: WatchedSource(self.spec.source(joints), self._failed),
                              self.engaged)
                self.renew.clear()
                self.op, self.error = op, None
                op.run(stop=self.renew)
                self.error = "reconnecting"
            except Exception as e:
                self.error = str(e)
            self.op = None
            if op is not None:
                op.close()
            self.closing.wait(0.1 if self.renew.is_set() else RECONNECT_S)

    def close(self) -> None:
        self.closing.set()
        self.renew.set()
        self.thread.join(5.0)


class Cockpit:
    def __init__(self, specs: list[ArmSpec], clock: Callable[[], float] = time.monotonic):
        self.clock = clock
        self.lock = threading.RLock()
        self.busy = threading.Lock()
        self.engaged = False
        self.message = ""
        self.page: Optional[str] = None
        self.page_seen = self.engaged_at = -1e9
        self.newest: dict[str, int] = {}
        self.moving: set[str] = set()     # arms seen moving since the last start
        self.released: set[str] = set()   # arms whose leader's own clutch is let go
        self.gripped_at: dict[str, float] = {}
        self.specs = [s for s in specs if s.source is not None]
        self.paused_at: Optional[float] = None
        self.outage_since: Optional[float] = None    # the first pause since all arms last moved together
        self.steady_since: Optional[float] = None
        self.sent_at_pause: dict[str, int] = {}
        self.drivers = [Driver(s, self._pressed) for s in self.specs]
        self.done = threading.Event()
        threading.Thread(target=self._watch, daemon=True, name="cockpit-watch").start()

    def _pressed(self) -> bool:
        # Under the lock: a stop clears both, and a reading between the two would send one more press.
        with self.lock:
            return self.engaged and self.paused_at is None

    def seen(self, page: str) -> None:
        with self.lock:
            if page and page == self.page:
                self.page_seen = self.clock()

    def _fresh(self, page: str, number: int) -> bool:
        if number <= self.newest.get(page, -1):
            return False
        self.newest[page] = number
        return True

    def start(self, page: str, number: int) -> None:
        with self.lock:
            # A delayed start must never undo the stop pressed after it.
            if not page or not self._fresh(page, number) or self.engaged:
                return
            # While torque comes on a host already reports an arm that holds, and is not ready for a press yet.
            if self.busy.locked():
                return
            faulted = [d for d in self.drivers if d.phase == "fault"]
            if faulted:
                for d in faulted:
                    d.renew.set()
                self.message = "reconnecting after a fault: press again when ready"
                return
            for d in self.drivers:
                if d.error or d.phase != "held":
                    self.message = f"{d.spec.name}: {d.error or ('turn torque on first' if d.phase == 'disarmed' else d.phase)}"
                    return
                if d.leader_silent_s() > LEADER_SILENT_S:
                    self.message = f"{d.spec.name}: the leader is not answering"
                    return
            if not self.drivers:
                self.message = "no leader arm configured"
                return
            for d in self.drivers:
                d.fresh_start()
            self.page, self.page_seen, self.engaged_at = page, self.clock(), self.clock()
            self._forget_stalls()
            self.paused_at = self.outage_since = self.steady_since = None
            self.engaged, self.message = True, ""

    def stop(self, reason: str = "stopped", page: str = "", number: int = 0) -> None:
        with self.lock:
            if page:
                self._fresh(page, number)
            if self.engaged:
                self.engaged, self.message = False, reason
                self.paused_at = self.outage_since = self.steady_since = None
                log.info("control stopped: %s", reason)

    def _forget_stalls(self) -> None:
        self.moving.clear()
        self.released.clear()
        self.gripped_at.clear()
        for d in self.drivers:
            d.held_since = d.refusing_since = None

    def _watch(self) -> None:
        while not self.done.wait(WATCH_S):
            try:
                self._check()
            except Exception as e:
                # Control must never outlive the only thread that can end it.
                log.exception("the cockpit check failed")
                self.stop(f"the dashboard's own check failed: {e}")

    def _check(self) -> None:
        # start() and stop() must not land between a decision here and the change it leads to.
        with self.lock:
            self._judge()

    def _judge(self) -> None:
        if not self.engaged:
            return
        now = self.clock()
        if now - self.page_seen > PAGE_SILENT_S:
            self.stop("the dashboard page went quiet")
        for d in self.drivers:
            if d.stop_asked():
                self.stop(f"{d.spec.name}: {STOP_PRESSED}")
            elif d.error:
                self.stop(f"{d.spec.name}: {d.error}")
            elif d.phase in ("fault", "disarmed"):
                self.stop(f"{d.spec.name} stopped following ({d.phase})")
            elif d.leader_silent_s() > LEADER_SILENT_S:
                self.stop(f"{d.spec.name}: the leader is not answering")
        if self.outage_since is not None and now - self.outage_since > MAX_OUTAGE_S:
            self.stop(f"the link has not held for {MAX_OUTAGE_S:.0f} s: press start again")
        if not self.engaged:
            return
        if self.paused_at is not None:
            self._try_resume(now)
            return
        for d in self.drivers:
            if self.paused_at is not None or not self.engaged:
                return
            if d.idle():
                self.released.add(d.spec.name)
            elif d.spec.name in self.released:
                self.released.discard(d.spec.name)
                self.gripped_at[d.spec.name] = now
            if d.silent_s() > RIDE_S:
                self._pause(now, f"{d.spec.name}: link lost")
            elif d.silent_s() > STALE_S:
                continue
            elif d.idle():
                self.moving.discard(d.spec.name)
                d.held_since = d.refusing_since = None
            elif d.phase in ("syncing", "following"):
                self.moving.add(d.spec.name)
                d.held_since = d.refusing_since = None
            elif d.spec.name in self.moving:
                d.held_since = now if d.held_since is None else d.held_since
                d.refusing_since = (now if d.refusing_since is None else d.refusing_since) if d.hears_commands() else None
                if d.refusing_since is not None and now - d.refusing_since >= REFUSED_S:
                    self._pause(now, f"{d.spec.name}: holding, it needs a new press")
                elif now - d.held_since > RIDE_S:
                    self._pause(now, f"{d.spec.name}: holding, commands did not arrive")
            elif now - max(self.engaged_at, self.gripped_at.get(d.spec.name, self.engaged_at)) > ENGAGE_GRACE_S:
                # An arm with a clutch has the same time to show as moving from each grip.
                if self.outage_since is None:
                    self.stop(f"{d.spec.name} did not start ({d.phase})")
                else:
                    self._pause(now, f"{d.spec.name}: did not start again")
        if self.paused_at is None and all(d.silent_s() <= STALE_S and (d.idle() or d.phase in ("syncing", "following"))
                                          for d in self.drivers):
            self.outage_since = None

    def _pause(self, now: float, reason: str) -> None:
        with self.lock:
            if self.engaged and self.paused_at is None:
                self.paused_at, self.steady_since = now, None
                self.outage_since = now if self.outage_since is None else self.outage_since
                # One command may already be on its way with the deadman still held.
                self.sent_at_pause = {d.spec.name: d.sent() + 1 for d in self.drivers}
                self.message = f"{reason}. The arms hold and resume by themselves"
                log.info("paused: %s", reason)

    def _try_resume(self, now: float) -> None:
        paused_at = self.paused_at
        if paused_at is None:
            return
        # Telemetry alone shows only the way back. Each host must also have accepted a release sent since the pause,
        # must still be accepting commands, and must be near enough in time to accept a press.
        if any(d.silent_s() > STALE_S or d.phase != "held" or not d.hears_commands() or d.round_trip_s() > ROUND_TRIP_S
               or not d.acknowledged(self.sent_at_pause.get(d.spec.name, 0)) for d in self.drivers):
            self.steady_since = None
            return
        self.steady_since = now if self.steady_since is None else self.steady_since
        if now - self.steady_since >= STEADY_S:
            with self.lock:
                if self.engaged and self.paused_at is not None:
                    self._forget_stalls()
                    self.engaged_at, self.paused_at, self.steady_since, self.message = now, None, None, ""
                    log.info("resumed")

    def torque_on(self, confirm_clear: bool) -> None:
        def enable(d: Driver) -> None:
            op = d.op
            if op is None:
                raise StationError(0, d.error or "not connected")
            d.spec.client._post("/v1/teleop/enable", {"session": op.session, "confirm_clear": confirm_clear})
        self._each("torque on", enable, skip="held")

    def park(self, confirm_clear: bool) -> None:
        self.stop("parking")

        def park(d: Driver) -> None:
            answer = d.spec.client._post("/v1/stop", {"confirm_clear": confirm_clear})
            d.renew.set()       # a parked arm needs a new session
            if answer.get("unconfirmed_motors"):
                raise StationError(0, f"at rest, but motors {answer['unconfirmed_motors']} did not confirm torque off")
        self._each("park", park, every=True)

    def _each(self, what: str, action: Callable[[Driver], object], skip: Optional[str] = None, every: bool = False) -> None:
        """One arm after the other, so two arms never start moving on their own together. ``every``: an arm that
        fails does not keep the ones after it from their turn."""
        if not self.busy.acquire(blocking=False):
            return
        try:
            with self.lock:
                self.message = f"{what}..."
            failed = []
            for d in self.drivers:
                if skip is not None and d.phase == skip:
                    continue
                try:
                    action(d)
                except StationError as e:
                    failed.append(f"{d.spec.name}: {e.message}")
                    if not every:
                        break
            with self.lock:
                self.message = f"{what}: {'; '.join(failed) or 'done'}"
        finally:
            self.busy.release()

    def snapshot(self) -> dict:
        with self.lock:
            return {"available": bool(self.drivers), "engaged": self.engaged, "paused": self.paused_at is not None,
                    "message": self.message, "busy": self.busy.locked(),
                    "arms": {d.spec.name: {"phase": d.phase, "error": d.error} for d in self.drivers}}

    def close(self) -> None:
        self.stop("dashboard closed")
        self.done.set()
        for d in self.drivers:
            d.close()


def arm_spec(text: str, token: Optional[str], a=None) -> ArmSpec:
    """NAME=HOST[:PORT][,star:SERIAL_PORT|,quest3s:left|right]"""
    from .operator import leader as open_leader
    name, _, rest = text.partition("=")
    host, _, leader = rest.partition(",")
    if not name or not host:
        raise ValueError(f"--arm expects NAME=HOST[:PORT][,LEADER], not {text!r}")
    return ArmSpec(name, StationClient(host, token, timeout=120.0), open_leader(leader, a) if leader else None)


def arm_specs(texts: list[str], token: Optional[str], a=None) -> list[ArmSpec]:
    specs = [arm_spec(x, token, a) for x in texts]
    leaders = [x.split(",", 1)[1] for x in texts if "," in x]
    for what, values in (("name", [s.name for s in specs]), ("leader", leaders)):
        twice = sorted({v for v in values if values.count(v) > 1})
        if twice:
            raise ValueError(f"two arms have the same {what}: {', '.join(twice)}")
    return specs


def drive(token: Optional[str], a) -> int:
    """`mm teleop drive --arm ... --arm ...`: several arms from this terminal, each with a leader that has a clutch
    of its own. This loop stands in for the dashboard page: control stops when it does."""
    specs = arm_specs(a.arm, token, a)
    if not all(s.source is not None and s.source.hands for s in specs):
        raise ValueError("drive --arm needs a quest3s leader for every arm; leader arms are driven from the dashboard")
    if not confirm_clear():
        return 1
    try:
        return control(specs, a.seconds)
    finally:
        for s in specs:
            warn_of_torque(s.name, s.client)


def confirm_clear() -> bool:
    return input("Torque will come ON for every arm. Has someone on site confirmed the area is clear, with a hand on "
                 "the e-stop? Type 'clear': ").strip() == "clear"


def control(specs: list[ArmSpec], seconds: Optional[float] = None) -> int:
    """Torque on, then control until a stop. The arms hold, with torque on, when it returns."""
    cockpit = Cockpit(specs)
    terminal, started = "terminal", False

    def wait(ready: Callable[[Driver], bool]) -> bool:
        end = time.monotonic() + CONNECT_S
        while not all(ready(d) for d in cockpit.drivers):
            if time.monotonic() > end:
                return False
            time.sleep(WATCH_S)
        return True

    def lines() -> str:
        return "\n".join(f"{d.spec.name:<8} {d.phase or d.error or 'connecting':<10} "
                         f"rtt {d.round_trip_s() * 1e3:.0f} ms  {d.op.source.status() if d.op else ''}"
                         for d in cockpit.drivers)

    try:
        if not wait(lambda d: d.phase is not None):
            print("\n".join(f"mm: {d.spec.name}: {d.error or 'no reply'}" for d in cockpit.drivers if d.phase is None))
            return 1
        cockpit.torque_on(True)
        if not wait(lambda d: d.phase == "held"):
            print(f"mm: {cockpit.snapshot()['message']}")
            return 1
        cockpit.start(terminal, 1)
        if not cockpit.snapshot()["engaged"]:
            print(f"mm: {cockpit.snapshot()['message']}")
            return 1
        started = True
        print("Hold a grip to move its arm. B, Y or Ctrl-C ends control of every arm, with the arms holding.", flush=True)
        end = math.inf if seconds is None else time.monotonic() + seconds
        report = time.monotonic() + 1.0
        while cockpit.snapshot()["engaged"] and time.monotonic() < end:
            cockpit.seen(terminal)
            if time.monotonic() >= report:
                report += 1.0
                print(lines(), flush=True)
            time.sleep(WATCH_S)
        message = cockpit.snapshot()["message"]
        print(f"control ended: {message or 'time is up'}", flush=True)
        return 0 if not message or message.endswith(STOP_PRESSED) else 1
    except KeyboardInterrupt:
        return 0 if started else 1
    finally:
        cockpit.close()
