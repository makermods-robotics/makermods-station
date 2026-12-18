"""Adapter for arms driven by the makermods arm SDKs (``maker_arm``; ``metal_arm`` shares the API)."""

from __future__ import annotations

import inspect
import math
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from ..config import RobotConfig
from . import Sample


class SdkChanged(RuntimeError):
    """The SDK no longer has what the station relies on."""


def install_tick_counter(arm, on_tick: Callable[[], None]) -> None:
    """Call ``on_tick`` before every iteration of the SDK's control loop.

    The SDK has no public hook for this, so the private ``Arm._tick(dt, session)`` is wrapped (as
    the SDK's own ``testing`` module does). The station's loop-rate report and its control-stall
    check depend on it: if the SDK changes that method, the station refuses to start (SdkChanged)
    rather than run without them."""
    tick = getattr(arm, "_tick", None)
    if not callable(tick):
        raise SdkChanged("maker-arm SDK: Arm._tick is gone; update robots/sdk_arm.py to count control-loop ticks")
    try:
        params = list(inspect.signature(tick).parameters)
    except (TypeError, ValueError) as e:
        raise SdkChanged(f"maker-arm SDK: cannot inspect Arm._tick ({e})") from e
    if params[:2] != ["dt", "session"]:
        raise SdkChanged(f"maker-arm SDK: Arm._tick takes {params}, expected (dt, session); "
                         "update robots/sdk_arm.py")

    def counted(dt, session=None):
        on_tick()
        tick(dt, session)

    arm._tick = counted


class SdkArm:
    """Wraps an SDK ``Arm``. While torque is on the SDK runs its own control loop thread; this
    adapter counts its iterations and their spacing to report the loop's real rate, to notice when
    it stops, and to latch any pause longer than ``tick_stall_s`` (even one that has ended)."""

    def __init__(self, arm, type_name: str, sim=None):
        self.arm = arm
        self.sim = sim               # simulated motors (backend: mock), for tests
        self.type = type_name
        self.joint_names = list(arm.joint_names)
        self.limits = [(j.lo, j.hi) for j in arm.config.joints]
        self.temp_limits = [j.max_temperature_c for j in arm.config.joints]
        # A control loop silent this long counts as stalled (J2/J3 of the Maker Arm Pro drop torque after 200 ms
        # without commands). Simulated arms run on a loaded test machine at a lower rate.
        self.tick_stall_s = 0.5 if sim is not None else 0.1
        # The folded zero pose (per the profiles) for every joint the SDK returns to rest; see maker_arm().
        self.rest_pose = {j.label: 0.0 for j in arm.config.joints if j.return_to_rest}
        from maker_arm.protocol import MODE_RESET, MODE_RUN
        self._mode_off, self._mode_on = MODE_RESET, MODE_RUN
        self._ticks = 0
        self._last_tick: Optional[float] = None
        self._gap = 0.0
        self._overrun = 0.0
        self._acked: set[str] = set()   # torque-off acknowledged since connect, no enable since
        self._lock = threading.Lock()
        install_tick_counter(arm, self._on_tick)

    def _on_tick(self) -> None:
        now = time.perf_counter()
        with self._lock:
            if self._last_tick is not None:
                gap = now - self._last_tick
                self._gap = max(self._gap, gap)
                if gap > self.tick_stall_s:
                    self._overrun = max(self._overrun, gap)
            self._last_tick = now
            self._ticks += 1

    def connect(self, clear_faults: bool = False) -> None:
        self._acked = set()
        self.arm.connect(clear_faults=clear_faults)
        # connect() reads every motor before it learns whether the firmware reports torque state;
        # read again so the torque report rests on replies that carry it.
        self.arm.refresh()

    def disconnect(self) -> None:
        """Close the bus. Only for torque off: the SDK's disconnect() releases held motors."""
        if self.torque_owned:
            raise RuntimeError("refusing to disconnect while the SDK holds the arm")
        self._acked = set()
        self.arm.disconnect()

    def read_idle(self) -> bool:
        fresh = self.arm.refresh()
        return bool(fresh) and all(fresh)

    def sample(self) -> Sample:
        arm = self.arm
        q = arm.get_joint_positions()
        torque = self.torque_owned
        cmd = arm.get_commanded_positions() if torque else list(q)
        faults = []
        for m in arm.motors:
            st = m.status
            faults.append(m.fault_latched or (st.text if st is not None and st.has_fault else None))
        return Sample(q=q, dq=arm.get_joint_velocities(), tau=arm.get_joint_torques(), temp=arm.get_temperatures(),
                      cmd=cmd, faults=faults, feedback_age=[m.feedback_age for m in arm.motors])

    @property
    def torque_owned(self) -> bool:
        """This process's SDK session has torque on (its control loop drives the motors)."""
        return self.arm.state.name in ("ENABLED", "FAULT")

    def torque_report(self, fresh_s: float) -> list[str]:
        """Per motor, from the mode bits of its own latest reply: "on" (run mode), "mode N"
        (calibration or an undefined mode: not off), "off" (reset mode, on firmware known to report
        its mode), "unreported" (reset-mode bits from firmware without mode reporting, or whose
        parameter probe failed: they prove nothing) or "stale" (no reply within ``fresh_s``). Mode
        bits other than reset always count, whatever the parameter probe said."""
        out = []
        for m in self.arm.motors:
            fb = m.feedback
            if fb is None or not m.feedback_age < fresh_s:
                out.append("stale")
            elif fb.mode == self._mode_on:
                out.append("on")
            elif fb.mode != self._mode_off:
                out.append(f"mode {fb.mode}")
            elif not m.params_supported:
                out.append("unreported")
            else:
                out.append("off")
        return out

    @property
    def unconfirmed_disable(self) -> list[str]:
        """Joints whose last torque-off the SDK could not confirm."""
        ids = set(self.arm.unconfirmed_disable or ())
        return [j.label for j in self.arm.config.joints if j.motor_id in ids]

    @property
    def disable_acked(self) -> list[str]:
        return [n for n in self.joint_names if n in self._acked]

    def _note_release(self) -> None:
        """After a torque-off this session sent: the joints that acknowledged it."""
        if not self.torque_owned:
            self._acked = set(self.joint_names) - set(self.unconfirmed_disable)

    @property
    def fault(self) -> Optional[str]:
        return self.arm.fault_reason if self.arm.state.name == "FAULT" else None

    @property
    def ticks(self) -> int:
        return self._ticks

    def tick_age(self) -> float:
        """Seconds since the control loop last started an iteration (inf: none this session)."""
        with self._lock:
            last = self._last_tick
        return math.inf if last is None else time.perf_counter() - last

    def tick_gap_max(self) -> float:
        with self._lock:
            gap, self._gap = self._gap, 0.0
        return gap

    def take_overrun(self) -> float:
        with self._lock:
            gap, self._overrun = self._overrun, 0.0
        return gap

    def read_watchdogs(self) -> dict[str, Optional[float]]:
        """Each motor's CAN-timeout watchdog in ms (0: off; None: unreadable), by read-only
        parameter reads. Torque off only (parameter replies share the bus with the idle reads)."""
        from maker_arm.errors import ParamTimeout
        from maker_arm.protocol import CAN_TIMEOUT_TICKS_PER_MS

        out: dict[str, Optional[float]] = {}
        for m, j in zip(self.arm.motors, self.arm.config.joints):
            value = None
            if m.params_supported:
                try:
                    value = m.read_param("can_timeout", timeout=0.12) / CAN_TIMEOUT_TICKS_PER_MS
                except (ParamTimeout, TypeError, ValueError):
                    value = None
            out[j.label] = value
        return out

    def enable(self, speed: Optional[float] = None, cancel: Optional[threading.Event] = None) -> None:
        with self._lock:
            self._last_tick = None
            self._overrun = 0.0
        self._acked = set()   # torque may come on; even a failed enable proves nothing about release
        self.arm.enable(cancel=cancel, speed=speed)

    @property
    def enable_pose(self) -> Optional[list[float]]:
        """The SDK's return target set when torque last came on (rad): the measured pose, with the
        weight-carrying joints pressed slightly toward the support when near it. None before that."""
        pose = self.arm.rest_pose
        return list(pose) if pose is not None else None

    def command(self, q: list[float], speed: Optional[float]) -> Optional[str]:
        """Submit a target unless the control loop has paused (latched, or silent now) since the
        last check; both are decided under the lock the loop latches its gaps with, so a pause can
        never slip in between the check and the target. None: accepted; else why nothing was sent."""
        with self._lock:
            gap, self._overrun = self._overrun, 0.0
            silent = 0.0 if self._last_tick is None else time.perf_counter() - self._last_tick
            if gap:
                return f"control loop paused: {gap * 1e3:.0f} ms between iterations"
            if silent > self.tick_stall_s:
                return f"control loop stalled: no iteration for {silent * 1e3:.0f} ms"
            if not self.arm.move_to(q, speed=speed, wait=False):
                return "the SDK refused the target"
        return None

    def return_and_release(self, rest: dict[str, float], tolerance: float) -> Optional[str]:
        """Drive the joints in ``rest`` (rad) there (the others back to the enable pose), then turn
        torque off only if a reading taken afterwards (not the cached one) has every joint in
        ``rest`` within ``tolerance`` (rad). None: released at rest; otherwise the arm holds where
        it is and the reason says why."""
        arm = self.arm
        if not self.torque_owned:
            return "this session does not hold the arm"
        target = self.enable_pose or arm.get_joint_positions()
        index = {n: i for i, n in enumerate(self.joint_names)}
        for name, q in rest.items():
            lo, hi = self.limits[index[name]]
            target[index[name]] = min(hi, max(lo, q))
        current = arm.get_joint_positions()
        target = [t if math.isfinite(t) else c for t, c in zip(target, current)]
        if not all(math.isfinite(t) for t in target) or not arm.return_to_rest(target):
            arm.hold_current_position()
            return "the return to rest could not be verified"
        away = self.away_from(rest, tolerance, fresh_after=[m.feedback_sequence for m in arm.motors])
        if away:
            arm.hold_current_position()
            return f"after the return to rest {away}"
        arm.disable()
        self._note_release()
        return None

    def away_from(self, rest: dict[str, float], tolerance: float, fresh_after: Optional[list[int]] = None,
                  wait: float = 0.5) -> Optional[str]:
        """Why the joints in ``rest`` are not within ``tolerance`` of it, or None. With
        ``fresh_after`` (feedback sequence numbers) only replies newer than those count, waiting up
        to ``wait`` s for them."""
        motors = self.arm.motors
        index = [self.joint_names.index(n) for n in rest]
        if fresh_after is not None:
            deadline = time.monotonic() + wait
            while any(motors[i].feedback_sequence == fresh_after[i] for i in index):
                if time.monotonic() > deadline:
                    stale = [self.joint_names[i] for i in index if motors[i].feedback_sequence == fresh_after[i]]
                    return f"no new reading from {', '.join(stale)}"
                time.sleep(0.002)
        q = self.arm.get_joint_positions()
        away = [f"{self.joint_names[i]} {math.degrees(q[i]):+.1f}°" for i, goal in zip(index, rest.values())
                if not abs(q[i] - goal) <= tolerance]
        return f"{', '.join(away)} outside {math.degrees(tolerance):g}° of rest" if away else None

    def release(self) -> None:
        connected = self.arm.state.name != "DISCONNECTED"
        self.arm.disable()
        if connected:     # disable() sent a confirmed torque-off to every motor
            self._note_release()

    def clear_faults(self) -> None:
        self.arm.clear_faults()


# The Maker Arm's joints that carry the arm against gravity, at 0 when folded against the base. The
# shoulder pan (a vertical axis) and the wrist roll (about the tool axis) cannot drop the arm and sit
# anywhere at rest; the gripper is not part of the rest return.
MAKER_REST_JOINTS = ("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw")


def maker_arm(cfg: RobotConfig) -> SdkArm:
    from maker_arm.config import ArmConfig, profile_path

    config = ArmConfig.from_yaml(str(profile_path(cfg.profile, None)))
    if cfg.backend == "mock":
        from maker_arm import testing
        arm, sim = testing.simulated_arm(config, temperature=30.0)
        robot = SdkArm(arm, cfg.type, sim)
    else:
        from maker_arm.arm import Arm
        from maker_arm.rig import ArmSpec
        spec = ArmSpec(backend=cfg.backend, port=cfg.port, channel=cfg.channel, profile=cfg.profile)
        robot = SdkArm(Arm(config, spec.open_backend()), cfg.type)
    robot.rest_pose = {n: 0.0 for n in MAKER_REST_JOINTS}
    return robot


def maker_arm_urdf() -> Path:
    from maker_arm._product import URDF
    return URDF
