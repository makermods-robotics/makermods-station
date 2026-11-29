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
    adapter counts its iterations and their spacing to report the loop's real rate and to notice
    when it stops."""

    def __init__(self, arm, type_name: str, sim=None):
        self.arm = arm
        self.sim = sim               # simulated motors (backend: mock), for tests
        self.type = type_name
        self.joint_names = list(arm.joint_names)
        self.limits = [(j.lo, j.hi) for j in arm.config.joints]
        self.temp_limits = [j.max_temperature_c for j in arm.config.joints]
        # A control loop silent this long counts as stalled (J2/J3 of the v2 drop torque after 200 ms
        # without commands). Simulated arms run on a loaded test machine at a lower rate.
        self.tick_stall_s = 0.5 if sim is not None else 0.1
        self._ticks = 0
        self._last_tick: Optional[float] = None
        self._gap = 0.0
        self._lock = threading.Lock()
        install_tick_counter(arm, self._on_tick)

    def _on_tick(self) -> None:
        now = time.perf_counter()
        with self._lock:
            if self._last_tick is not None:
                self._gap = max(self._gap, now - self._last_tick)
            self._last_tick = now
            self._ticks += 1

    def connect(self, clear_faults: bool = False) -> None:
        self.arm.connect(clear_faults=clear_faults)
        # connect() reads every motor before it learns whether the firmware reports torque state;
        # read again so the torque report rests on replies that carry it.
        self.arm.refresh()

    def disconnect(self) -> None:
        """Close the bus. Only for torque off: the SDK's disconnect() releases held motors."""
        if self.torque_owned:
            raise RuntimeError("refusing to disconnect while the SDK holds the arm")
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
        """Per motor, from its own latest reply: "on", "off", "stale" (no reply within ``fresh_s``)
        or "unreported" (old firmware sends no torque state)."""
        out = []
        for m in self.arm.motors:
            fb = m.feedback
            if fb is None or not m.feedback_age < fresh_s:
                out.append("stale")
            elif fb.enabled is None:
                out.append("unreported")
            else:
                out.append("on" if fb.enabled else "off")
        return out

    @property
    def unconfirmed_disable(self) -> list[str]:
        """Joints whose last torque-off the SDK could not confirm."""
        ids = set(self.arm.unconfirmed_disable or ())
        return [j.label for j in self.arm.config.joints if j.motor_id in ids]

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
        self.arm.enable(cancel=cancel, speed=speed)

    def command(self, q: list[float], speed: Optional[float]) -> bool:
        return self.arm.move_to(q, speed=speed, wait=False)

    def stop(self) -> bool:
        return self.arm.stop()

    def release(self) -> None:
        self.arm.disable()

    def clear_faults(self) -> None:
        self.arm.clear_faults()


def maker_arm(cfg: RobotConfig) -> SdkArm:
    from maker_arm.config import ArmConfig, profile_path

    config = ArmConfig.from_yaml(str(profile_path(cfg.profile, None)))
    if cfg.backend == "mock":
        from maker_arm import testing
        arm, sim = testing.simulated_arm(config, temperature=30.0)
        return SdkArm(arm, cfg.type, sim)
    from maker_arm.rig import ArmSpec

    spec = ArmSpec(backend=cfg.backend, port=cfg.port, channel=cfg.channel, profile=cfg.profile)
    from maker_arm.arm import Arm
    return SdkArm(Arm(config, spec.open_backend()), cfg.type)


def maker_arm_urdf() -> Path:
    from maker_arm._product import URDF
    return URDF
