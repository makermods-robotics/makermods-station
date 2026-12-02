"""Start/stop control of one or two remote arms from one page, each driven by its own leader.

``start`` engages every arm and ``stop`` holds every arm. Control also stops by itself, for all arms, when the page
that started it goes quiet, when a leader fails or when an arm faults; starting again is then a new press.

A lost link only pauses: every arm holds, and once all links have been steady for ``STEADY_S`` each arm is engaged again,
which the site always begins with a slow sync to its leader. An outage longer than ``MAX_OUTAGE_S`` ends control.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from ..client import StationClient, StationError
from .operator import Operator

log = logging.getLogger("makermods_station.teleop.cockpit")

PAGE_SILENT_S = 1.5
ENGAGE_GRACE_S = 1.0       # a fresh start may take this long to show as following
RECONNECT_S = 2.0
STALE_S = 0.3              # no packet from an arm for this long: its link is down
STEADY_S = 0.5
MAX_OUTAGE_S = 15.0
WATCH_S = 0.05


@dataclass
class ArmSpec:
    name: str
    client: StationClient
    source: Optional[Callable[[list[str]], object]]    # opens the leader for these joints; None: view only


class WatchedSource:
    """Reports a failing leader at once: Operator.run() first spends half a second telling the site to hold."""

    def __init__(self, source, failed: Callable[[str], None]):
        self.source, self.failed = source, failed

    def read(self):
        try:
            return self.source.read()
        except Exception as e:
            self.failed(str(e))
            raise

    @property
    def trigger(self) -> bool:
        return getattr(self.source, "trigger", False)

    @property
    def trigger_angle(self) -> Optional[float]:
        return getattr(self.source, "trigger_angle", None) if getattr(self.source, "trigger_joint", None) is not None else None

    def close(self) -> None:
        self.source.close()


class Driver:
    """One arm's operator session, reconnected until closed."""

    def __init__(self, spec: ArmSpec, engaged: Callable[[], bool]):
        self.spec, self.engaged = spec, engaged
        self.op: Optional[Operator] = None
        self.error: Optional[str] = "connecting"
        self.closing, self.renew = threading.Event(), threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name=f"leader-{spec.name}")
        self.thread.start()

    @property
    def phase(self) -> Optional[str]:
        op = self.op
        return op.latest.phase if op is not None and op.latest is not None else None

    def tool(self) -> dict:
        op = self.op
        angle = op.source.trigger_angle if op is not None else None
        return {} if angle is None else {"trigger_deg": round(math.degrees(angle)), "trigger": op.source.trigger}

    def _failed(self, error: str) -> None:
        self.error = error

    def silent_s(self) -> float:
        op = self.op
        return 1e9 if op is None or op._arrived is None else time.monotonic() - op._arrived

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
        self.lock = threading.Lock()
        self.busy = threading.Lock()
        self.engaged = False
        self.message = ""
        self.page: Optional[str] = None
        self.page_seen = self.engaged_at = -1e9
        self.newest: dict[str, int] = {}
        self.moving: set[str] = set()     # arms seen moving since the last start
        self.specs = [s for s in specs if s.source is not None]
        self.paused_at: Optional[float] = None
        self.steady_since: Optional[float] = None
        self.drivers = [Driver(s, lambda: self.engaged and self.paused_at is None) for s in self.specs]
        self.done = threading.Event()
        threading.Thread(target=self._watch, daemon=True, name="cockpit-watch").start()

    def seen(self, page: str) -> None:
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
            if not self.drivers:
                self.message = "no leader arm configured"
                return
            self.page, self.page_seen, self.engaged_at = page, self.clock(), self.clock()
            self.moving.clear()
            self.paused_at = self.steady_since = None
            self.engaged, self.message = True, ""

    def stop(self, reason: str = "stopped", page: str = "", number: int = 0) -> None:
        with self.lock:
            if page:
                self._fresh(page, number)
            if self.engaged:
                self.engaged, self.message = False, reason
                self.paused_at = self.steady_since = None
                log.info("control stopped: %s", reason)

    def _watch(self) -> None:
        while not self.done.wait(WATCH_S):
            if not self.engaged:
                continue
            now = self.clock()
            if now - self.page_seen > PAGE_SILENT_S:
                self.stop("the dashboard page went quiet")
            for d in self.drivers:
                if d.error:
                    self.stop(f"{d.spec.name}: {d.error}")
                elif d.phase in ("fault", "disarmed"):
                    self.stop(f"{d.spec.name} stopped following ({d.phase})")
            if not self.engaged:
                continue
            if self.paused_at is not None:
                self._try_resume(now)
                continue
            for d in self.drivers:
                if d.silent_s() > STALE_S:
                    self._pause(now, f"{d.spec.name}: link lost")
                elif d.phase in ("syncing", "following"):
                    self.moving.add(d.spec.name)
                elif d.spec.name in self.moving:
                    self._pause(now, f"{d.spec.name}: holding, commands did not arrive")
                elif now - self.engaged_at > ENGAGE_GRACE_S:
                    self.stop(f"{d.spec.name} did not start ({d.phase})")

    def _pause(self, now: float, reason: str) -> None:
        with self.lock:
            if self.engaged and self.paused_at is None:
                self.paused_at, self.steady_since = now, None
                self.message = f"{reason}. The arms hold and resume by themselves"
                log.info("paused: %s", reason)

    def _try_resume(self, now: float) -> None:
        if now - self.paused_at > MAX_OUTAGE_S:
            self.stop(f"the link was down for more than {MAX_OUTAGE_S:.0f} s: press start again")
            return
        # Every arm must have reported that it holds, which also shows that it has seen the deadman released.
        if any(d.silent_s() > STALE_S or d.phase != "held" for d in self.drivers):
            self.steady_since = None
            return
        self.steady_since = now if self.steady_since is None else self.steady_since
        if now - self.steady_since >= STEADY_S:
            with self.lock:
                if self.engaged:
                    self.moving.clear()
                    self.engaged_at, self.paused_at, self.steady_since, self.message = now, None, None, ""
                    log.info("resumed")

    def torque_on(self, confirm_clear: bool) -> None:
        self._each("torque on", lambda d: d.spec.client._post(
            "/v1/teleop/enable", {"session": d.op.session, "confirm_clear": confirm_clear}), skip="held")

    def park(self, confirm_clear: bool) -> None:
        self.stop("parking")

        def park(d: Driver) -> None:
            d.spec.client._post("/v1/stop", {"confirm_clear": confirm_clear})
            d.renew.set()       # a parked arm needs a new session
        self._each("park", park)

    def _each(self, what: str, action: Callable[[Driver], object], skip: Optional[str] = None) -> None:
        """One arm after the other, so two arms never start moving on their own together."""
        if not self.busy.acquire(blocking=False):
            return
        try:
            with self.lock:
                self.message = f"{what}..."
            for d in self.drivers:
                if skip is not None and d.phase == skip:
                    continue
                try:
                    if d.op is None:
                        raise StationError(0, d.error or "not connected")
                    action(d)
                except StationError as e:
                    with self.lock:
                        self.message = f"{what}: {d.spec.name}: {e.message}"
                    return
            with self.lock:
                self.message = f"{what}: done"
        finally:
            self.busy.release()

    def snapshot(self) -> dict:
        return {"available": bool(self.drivers), "engaged": self.engaged, "paused": self.paused_at is not None, "message": self.message,
                "busy": self.busy.locked(), "arms": {d.spec.name: {"phase": d.phase, "error": d.error, **d.tool()}
                                                     for d in self.drivers}}

    def close(self) -> None:
        self.stop("dashboard closed")
        self.done.set()
        for d in self.drivers:
            d.close()
