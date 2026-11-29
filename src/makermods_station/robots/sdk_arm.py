"""Adapter for arms driven by the makermods arm SDKs (``maker_arm``; ``metal_arm`` shares the API)."""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Optional

from ..config import RobotConfig
from . import Sample


class SdkArm:
    """Wraps an SDK ``Arm``. While torque is on the SDK runs its own control loop thread; this
    adapter counts its iterations and their spacing to report the loop's real rate."""

    def __init__(self, arm, type_name: str, sim=None):
        self.arm = arm
        self.sim = sim               # simulated motors (backend: mock), for tests
        self.type = type_name
        self.joint_names = list(arm.joint_names)
        self.limits = [(j.lo, j.hi) for j in arm.config.joints]
        self._ticks = 0
        self._last_tick: Optional[float] = None
        self._gap = 0.0
        self._lock = threading.Lock()
        tick = arm._tick   # the SDK's control-loop step (also how its own testing module times ticks)

        def counted(dt, session=None):
            now = time.perf_counter()
            with self._lock:
                if self._last_tick is not None:
                    self._gap = max(self._gap, now - self._last_tick)
                self._last_tick = now
                self._ticks += 1
            tick(dt, session)

        arm._tick = counted

    def connect(self) -> None:
        self.arm.connect()

    def disconnect(self) -> None:
        self.arm.disconnect()

    def read_idle(self) -> bool:
        fresh = self.arm.refresh()
        return bool(fresh) and all(fresh)

    def sample(self) -> Sample:
        arm = self.arm
        q = arm.get_joint_positions()
        torque = self.torque_on
        cmd = arm.get_commanded_positions() if torque else list(q)
        faults = []
        for m in arm.motors:
            st = m.status
            faults.append(m.fault_latched or (st.text if st is not None and st.has_fault else None))
        return Sample(q=q, dq=arm.get_joint_velocities(), tau=arm.get_joint_torques(), temp=arm.get_temperatures(),
                      cmd=cmd, faults=faults, feedback_age=[m.feedback_age for m in arm.motors])

    @property
    def torque_on(self) -> bool:
        return self.arm.state.name in ("ENABLED", "FAULT")

    @property
    def fault(self) -> Optional[str]:
        return self.arm.fault_reason if self.arm.state.name == "FAULT" else None

    @property
    def ticks(self) -> int:
        return self._ticks

    def tick_gap_max(self) -> float:
        with self._lock:
            gap, self._gap = self._gap, 0.0
        return gap

    def enable(self) -> None:
        with self._lock:
            self._last_tick = None
        self.arm.enable()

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
