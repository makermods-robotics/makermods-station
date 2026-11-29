"""Station configuration (YAML). Without a file the station runs simulated motors on loopback;
real hardware and listening beyond loopback both need a file that says so."""

from __future__ import annotations

import ipaddress
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import yaml


class ConfigError(ValueError):
    pass


@dataclass
class CameraConfig:
    id: str
    device: str                  # /dev/v4l/by-path/..., /dev/videoN, or "test" (synthetic frames)
    name: str = ""
    width: int = 640
    height: int = 480
    fps: int = 30


@dataclass
class RobotConfig:
    type: str = "maker_arm"
    profile: str = "maker_arm_v2"
    backend: str = "mock"        # mock (simulated motors) | gs_usb | socketcan | slcan
    port: Optional[str] = None   # gs_usb:<serial> or a serial device
    channel: Optional[str] = None  # socketcan interface


@dataclass
class StallConfig:
    enabled: bool = True
    error_deg: float = 7.0       # commanded - measured
    velocity_deg_s: float = 2.5  # while barely moving
    torque_nm: float = 0.5       # and pushing
    persistence_s: float = 0.5
    exclude: list[str] = field(default_factory=lambda: ["gripper"])


@dataclass
class LimitsConfig:
    max_temp_c: float = 70.0
    temp_exempt: list[str] = field(default_factory=lambda: ["gripper"])   # keep the SDK's own limit
    max_speed: float = 1.5             # largest playback speed factor
    max_joint_speed_deg_s: float = 90.0  # a trajectory faster than this at the requested speed is refused
    approach_speed_deg_s: float = 20.0   # move to the first waypoint
    approach_tolerance_deg: float = 3.0


@dataclass
class StationConfig:
    host: str = "127.0.0.1"      # anything but loopback needs a token
    port: int = 8700
    token: Optional[str] = None
    token_file: Optional[Path] = None   # the token in a file instead (first line)
    data_dir: Path = Path("~/.local/share/makermods-station")
    runtime_dir: Optional[Path] = None
    loop_hz: float = 100.0       # worker loop: trajectory feed, checks, state publish
    idle_hz: float = 100.0       # torque-off reads (Arm.refresh); each costs ~11 ms on a 7-motor bus
    log_hz: float = 50.0         # per-run CSV
    robot: RobotConfig = field(default_factory=RobotConfig)
    limits: LimitsConfig = field(default_factory=LimitsConfig)
    stall: StallConfig = field(default_factory=StallConfig)
    cameras: list[CameraConfig] = field(default_factory=list)
    path: Optional[Path] = None

    @property
    def runs_dir(self) -> Path:
        return self.data_dir / "runs"

    @property
    def trajectories_dir(self) -> Path:
        return self.data_dir / "trajectories"

    @property
    def socket_path(self) -> Path:
        return self.run_dir / "worker.sock"

    @property
    def run_dir(self) -> Path:
        if self.runtime_dir is not None:
            return self.runtime_dir
        base = os.environ.get("XDG_RUNTIME_DIR") or str(self.data_dir)
        return Path(base) / "makermods-station"

    def ensure_dirs(self) -> None:
        for d in (self.runs_dir, self.trajectories_dir, self.run_dir):
            d.mkdir(parents=True, exist_ok=True)


def _section(cls, data, where: str):
    if data is None:
        return cls()
    if not isinstance(data, dict):
        raise ConfigError(f"{where}: expected a mapping")
    known = set(cls.__dataclass_fields__)
    unknown = set(data) - known
    if unknown:
        raise ConfigError(f"{where}: unknown keys {sorted(unknown)} (known: {sorted(known)})")
    return cls(**data)


def is_loopback(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def load(path: Optional[str | Path] = None) -> StationConfig:
    """Read a station YAML file (None: all defaults: simulated motors, loopback only)."""
    raw: dict = {}
    if path is not None:
        path = Path(path).expanduser().resolve()
        try:
            raw = yaml.safe_load(path.read_text()) or {}
        except OSError as e:
            raise ConfigError(f"cannot read {path}: {e}") from e
        if not isinstance(raw, dict):
            raise ConfigError(f"{path}: expected a mapping at the top level")
    raw = dict(raw)
    robot = _section(RobotConfig, raw.pop("robot", None), "robot")
    limits = _section(LimitsConfig, raw.pop("limits", None), "limits")
    stall = _section(StallConfig, raw.pop("stall", None), "stall")
    cams_raw = raw.pop("cameras", None) or []
    if not isinstance(cams_raw, list):
        raise ConfigError("cameras: expected a list")
    cameras = [_section(CameraConfig, c, f"cameras[{i}]") for i, c in enumerate(cams_raw)]
    ids = [c.id for c in cameras]
    if len(set(ids)) != len(ids):
        raise ConfigError(f"cameras: duplicate ids in {ids}")
    station = raw.pop("station", None) or {}
    if raw:
        raise ConfigError(f"unknown top-level keys {sorted(raw)} (known: station, robot, limits, stall, cameras)")
    cfg = _section(StationConfig, station, "station")
    cfg.robot, cfg.limits, cfg.stall, cfg.cameras, cfg.path = robot, limits, stall, cameras, path
    base = path.parent if path is not None else Path.cwd()
    cfg.data_dir = (base / Path(str(cfg.data_dir)).expanduser()).resolve()
    if cfg.runtime_dir is not None:
        cfg.runtime_dir = (base / Path(str(cfg.runtime_dir)).expanduser()).resolve()
    if not 1 <= cfg.loop_hz <= 200:
        raise ConfigError("station.loop_hz must be in [1, 200]")
    if not 1 <= cfg.idle_hz <= cfg.loop_hz:
        raise ConfigError("station.idle_hz must be in [1, loop_hz]")
    if not 1 <= cfg.log_hz <= cfg.loop_hz:
        raise ConfigError("station.log_hz must be in [1, loop_hz]")
    if not 0 < cfg.limits.max_speed <= 3:
        raise ConfigError("limits.max_speed must be in (0, 3]")
    if cfg.token_file is not None:
        if cfg.token:
            raise ConfigError("set station.token or station.token_file, not both")
        tf = (base / Path(str(cfg.token_file)).expanduser()).resolve()
        try:
            cfg.token = (tf.read_text().splitlines() or [""])[0].strip()
        except OSError as e:
            raise ConfigError(f"station.token_file: cannot read {tf}: {e}") from e
        cfg.token_file = tf
    if cfg.token is not None and not str(cfg.token).strip():
        cfg.token = None
    if not is_loopback(cfg.host) and not cfg.token:
        raise ConfigError(f"station.host {cfg.host!r} is reachable from other machines: set station.token "
                          "(or station.token_file), or use 127.0.0.1")
    return cfg
