"""Pose commands to joint goals: the operator's hand since a press, applied to the tool pose measured when it began.

The solve runs on its own thread (``work``), never the control tick's, and in its own process (``Solver``): on a
Jetson one solve takes a few ms of Python, which would hold up the control loops through the interpreter lock.
"""

from __future__ import annotations

import math
import multiprocessing
import signal
import threading
from typing import Callable, Optional, Sequence

import numpy as np

from metal_arm.trajectory_ik import so3_exp, so3_log

from .ik import StreamIK, layout
from .skeleton import links

MAX_LEAD_M = 0.25
MAX_LEAD_RAD = 1.0
MAX_ITERS = 8
SOLVE_TIMEOUT_S = 0.5
START_TIMEOUT_S = 15.0
LATE_S = 0.1             # a hand motion that has waited this long for its solution: the last solution is out of date
MAX_MOVE_M = 3.0
NEAR_AXIS_M = 0.10       # the wrist this close to the first joint's axis: a sideways tool move needs a large turn of it
NEAR_AXIS_TURN = 0.1     # rad the first joint may turn while the wrist is that close

READY_LIFT_M, READY_AHEAD_M = 0.20, 0.10     # of the tool from rest; ahead keeps the wrist clear of NEAR_AXIS_M
READY_DOWN_RAD = math.radians(35.0)


def quaternion_matrix(wxyz: Sequence[float]) -> np.ndarray:
    w, x, y, z = np.asarray(wxyz, dtype=float) / np.linalg.norm(wxyz)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def valid(move: Sequence[float], turn: Sequence[float], grip: float) -> bool:
    if not all(math.isfinite(v) for v in (*move, *turn, grip)):
        return False
    return math.hypot(*move) <= MAX_MOVE_M and 0.9 <= math.hypot(*turn) <= 1.1


def ready_pose(ik: StreamIK) -> list[float]:
    """The joints that hold the tool a little above and ahead of rest (all joints at zero), looking down at the
    table."""
    rest = ik.chain.fk(np.zeros(ik.n))
    c, s = math.cos(READY_DOWN_RAD), math.sin(READY_DOWN_RAD)
    target = np.eye(4)
    target[:3, :3] = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]) @ rest[:3, :3]
    target[:3, 3] = rest[:3, 3] + (READY_AHEAD_M, 0.0, READY_LIFT_M)
    q = np.zeros(ik.n)
    for _ in range(100):
        q = ik.solve_tick(target, q)
    return q.tolist()


def _serve(pipe, ik: StreamIK) -> None:
    # Ctrl-C reaches the whole group, and the host must outlive it to hold and park the arm.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        pipe.send(None)
        while True:
            pipe.send(ik.solve_tick(*pipe.recv()))
    except (EOFError, OSError):
        pass


class Solver:
    """``ik.solve_tick`` in a process of its own, which ends with this one. A process that fails to answer is killed,
    so a late answer can never be taken for the next one's, and the next solve starts a new one. ``close`` may come
    from another thread than the solves, and none starts a process after it."""

    def __init__(self, ik: StreamIK):
        self.ik = ik
        self._lock = threading.Lock()
        self._closed = False
        self._start()

    def _start(self) -> None:
        context = multiprocessing.get_context("spawn")
        self._pipe, theirs = context.Pipe()
        self._process = context.Process(target=_serve, args=(theirs, self.ik), daemon=True, name="teleop-solver")
        self._process.start()
        theirs.close()
        self._ready = False

    def _receive(self, timeout: float):
        if not self._pipe.poll(timeout):
            raise TimeoutError(f"no answer within {timeout:g} s")
        return self._pipe.recv()

    def solve_tick(self, target, q_prev, lo=None, hi=None, max_iters: int = 100, rest=None) -> np.ndarray:
        try:
            with self._lock:
                if self._closed:
                    raise RuntimeError("the solver is closed")
                if self._process is None:
                    self._start()
            if not self._ready:
                self._receive(START_TIMEOUT_S)
                self._ready = True
            self._pipe.send((target, q_prev, lo, hi, max_iters, rest))
            return self._receive(SOLVE_TIMEOUT_S)
        except Exception:
            self._stop()
            raise

    def _stop(self, closed: bool = False) -> None:
        with self._lock:
            self._closed = self._closed or closed
            if self._process is not None:
                self._process.kill()
                self._process.join(2.0)
                self._pipe.close()
                self._process = None

    def close(self) -> None:
        self._stop(closed=True)


class Reach:
    """One session's pose target. ``anchor`` starts a press at the measured joints; ``want`` hands over the newest
    hand motion; ``work`` solves it, leaning toward the joints the press began with, so that a hand at rest moves
    nothing. A target further than ``max_lead_m`` or ``max_lead_rad`` from the measured
    tool pose is held at that distance, and the anchor moves by the rest, so the hand coming back moves the arm
    back at once.

    With the arm folded, the wrist stands almost on the first joint's axis, and a few centimetres of sideways tool
    motion would swing that joint and the wrist tens of degrees against each other. A solution that has the wrist
    within ``NEAR_AXIS_M`` of its axis and the first joint more than ``NEAR_AXIS_TURN`` from where it was measured
    when the wrist was last clear is not taken: the arm stays, its first joint within that turn, until the hand comes
    back or leads it away from the axis. On the way out the first joint waits within that turn until the measured
    wrist is clear."""

    def __init__(self, ik: StreamIK, max_lead_m: float = MAX_LEAD_M, max_lead_rad: float = MAX_LEAD_RAD,
                 max_iters: int = MAX_ITERS, solver=None):
        self.ik, self.n = ik, ik.n
        self.solver = solver or ik
        self.max_lead_m, self.max_lead_rad, self.max_iters = max_lead_m, max_lead_rad, max_iters
        self._cv = threading.Condition()
        self._press: Optional[int] = None
        self._anchor: Optional[np.ndarray] = None
        self._solution: Optional[np.ndarray] = None
        self._request = None
        self.limited = ""         # what holds the target back: "distance", "turn", "folded", or nothing
        self._layout = layout(ik.chain)
        first = np.asarray(self._layout["mount"]) @ np.asarray(self._layout["joints"][0]["origin"])
        self._axis_point, self._axis = first[:3, 3], first[:3, :3] @ np.asarray(self._layout["joints"][0]["axis"])
        self._free_turn = 0.0     # the first joint's measured angle when the wrist was last clear of its axis
        self._anchored = 0        # how often the press has been anchored: a solve of an older anchor is dropped
        self._start: Optional[np.ndarray] = None
        self._waiting_since: Optional[float] = None      # the oldest hand motion newer than the solution
        self._next_since: Optional[float] = None         # the oldest one newer than what is being solved

    @property
    def press(self) -> Optional[int]:
        return self._press

    def anchor(self, press: int, q: Sequence[float], move: Sequence[float] = (0.0, 0.0, 0.0),
               turn: Sequence[float] = (1.0, 0.0, 0.0, 0.0)) -> None:
        """``move`` and ``turn``: the hand's motion in the first command taken of this press, which moves nothing."""
        q = np.asarray(q[:self.n], dtype=float)
        anchor = self.ik.chain.fk(q)
        anchor[:3, :3] = quaternion_matrix(turn).T @ anchor[:3, :3]
        anchor[:3, 3] -= move
        with self._cv:
            self._anchored += 1
            self._press, self._anchor, self._solution, self._start = press, anchor, q, q
            self._waiting_since = self._next_since = None
            self._request, self.limited, self._free_turn = None, "", float(q[0])

    def joints(self) -> list[float]:
        with self._cv:
            return self._solution.tolist()

    def rest(self) -> None:
        """The press is over: nothing is wanted and nothing held back."""
        with self._cv:
            self._request, self.limited = None, ""
            self._waiting_since = self._next_since = None

    def late(self, now: float) -> bool:
        """Whether the solution is out of date: the solver has not kept up with the hand."""
        with self._cv:
            return self._waiting_since is not None and now - self._waiting_since > LATE_S

    def want(self, press: int, move: Sequence[float], turn: Sequence[float], now: float = 0.0) -> None:
        with self._cv:
            if press == self._press:
                self._waiting_since = now if self._waiting_since is None else self._waiting_since
                self._next_since = now if self._next_since is None else self._next_since
                self._request = (np.asarray(move, dtype=float), quaternion_matrix(turn))
                self._cv.notify()

    def work(self, measured: Callable[[], Sequence[float]], timeout: float) -> bool:
        """Solve the newest request, waiting up to ``timeout`` for one. False: nothing was solved."""
        with self._cv:
            if self._request is None:
                self._cv.wait(timeout)
            if self._request is None:
                return False
            anchored, anchor, solution, free_turn = self._anchored, self._anchor, self._solution, self._free_turn
            start, (move, turn), self._request, self._next_since = self._start, self._request, None, None
        q = np.asarray(measured()[:self.n], dtype=float)
        if not np.all(np.isfinite(q)):
            return False
        target, led, limited = self._target(anchor, move, turn, self.ik.chain.fk(q))
        found = self.solver.solve_tick(target, solution, max_iters=self.max_iters, rest=start)
        near = self._wrist_from_axis(found) < NEAR_AXIS_M
        folded = self._wrist_from_axis(q) < NEAR_AXIS_M
        if not folded:
            free_turn = float(q[0])
        if (near or folded) and abs(float(found[0]) - free_turn) > NEAR_AXIS_TURN:
            limited = "folded"
            lo, hi = self.ik.bounds(solution)
            lo[0], hi[0] = free_turn - NEAR_AXIS_TURN, free_turn + NEAR_AXIS_TURN
            within = np.clip(solution, lo, hi)
            if near:
                found, led = within, anchor
            else:
                found = self.solver.solve_tick(target, within, lo, hi, self.max_iters, start)
        with self._cv:
            if anchored == self._anchored:
                self._anchor, self._solution, self._free_turn, self.limited = led, found, free_turn, limited
                self._waiting_since = self._next_since
        return True

    def _wrist_from_axis(self, q: np.ndarray) -> float:
        """How far the pivot of the joint before the last (the wrist) is from the first joint's axis."""
        poses, _ = links(self._layout, q.tolist())
        wrist = np.asarray(poses[self.n - 1])[:3, 3] - self._axis_point
        return float(np.linalg.norm(wrist - (wrist @ self._axis) * self._axis))

    def _target(self, anchor, move, turn, tool) -> tuple[np.ndarray, np.ndarray, str]:
        target = np.eye(4)
        target[:3, :3] = turn @ anchor[:3, :3]
        target[:3, 3] = anchor[:3, 3] + move
        limited = ""
        gap = target[:3, 3] - tool[:3, 3]
        distance = float(np.linalg.norm(gap))
        if distance > self.max_lead_m:
            target[:3, 3] = tool[:3, 3] + gap * (self.max_lead_m / distance)
            limited = "distance"
        w = so3_log(target[:3, :3] @ tool[:3, :3].T)
        angle = float(np.linalg.norm(w))
        if angle > self.max_lead_rad:
            target[:3, :3] = so3_exp(w * (self.max_lead_rad / angle)) @ tool[:3, :3]
            limited = "turn"
        if limited:
            anchor = np.eye(4)
            anchor[:3, :3] = turn.T @ target[:3, :3]
            anchor[:3, 3] = target[:3, 3] - move
        return target, anchor, limited
