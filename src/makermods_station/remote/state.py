"""What each computer keeps on disk: the robot's configuration, identity and paired clients; the operator's robots.

Everything lives under ``~/.config/makermods-station`` (``$MM_CONFIG_DIR`` moves it). Files holding a secret are
readable by their owner only. A client's token is stored on the robot as a hash, so the file cannot be used to
drive the arms.
"""

from __future__ import annotations

import contextlib
import hashlib
import hmac
import ipaddress
import json
import math
import os
import re
import secrets
import socket
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator, Optional

import yaml

DEFAULT_PORT = 8700
CAMERA_PORT = 8710
HANDS = ("left", "right")
CODE_ALPHABET = "23456789ABCDEFGHJKLMNPQRSTUVWXYZ"     # no 0/O or 1/I: the code is read aloud and typed
CODE_LENGTH = 12
CODE_TTL_S = 300.0
CODE_ATTEMPTS = 5
NAME = re.compile(r"^[A-Za-z0-9_-]{1,32}$")


class StateError(Exception):
    pass


class Busy(StateError):
    pass


def config_dir() -> Path:
    override = os.environ.get("MM_CONFIG_DIR")
    if override:
        return Path(override).expanduser()
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "makermods-station"


def write_private(path: Path, text: str) -> None:
    """Replace ``path`` in one step, never readable by others, also not while it is written."""
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    temporary = path.with_name(f".{path.name}.{secrets.token_hex(4)}")
    descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(descriptor, "w") as f:
        f.write(text)
    os.replace(temporary, path)


def read_json(path: Path, default):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return default
    except ValueError as e:
        raise StateError(f"{path} is damaged: {e}") from None


@contextlib.contextmanager
def locked(path: Path, wait: bool = True) -> Iterator[None]:
    """One holder at a time across processes: the service and the commands change the same files. Without
    ``wait``, raises Busy when another process holds it."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path.with_name(f".{path.name}.lock"), "w") as f:
        try:
            import fcntl
        except ImportError:
            import msvcrt
            try:
                msvcrt.locking(f.fileno(), msvcrt.LK_LOCK if wait else msvcrt.LK_NBLCK, 1)
            except OSError:
                raise Busy(f"{path.name} is in use") from None
            try:
                yield
            finally:
                f.seek(0)
                msvcrt.locking(f.fileno(), msvcrt.LK_UNLCK, 1)
            return
        try:
            fcntl.flock(f, fcntl.LOCK_EX if wait else fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Busy(f"{path.name} is in use") from None
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)


def digest(secret: str) -> str:
    return hashlib.sha256(secret.encode()).hexdigest()


# ── the robot computer ──
@dataclass
class ArmEntry:
    name: str
    hand: str       # the controller that drives it
    port: int


@dataclass
class RobotConfig:
    name: str
    address: str
    port: int = DEFAULT_PORT
    arms: list[ArmEntry] = field(default_factory=list)
    cameras: dict[str, str] = field(default_factory=dict)      # name the operator sees -> USB port, such as 3-2
    camera_port: int = CAMERA_PORT
    camera_python: Optional[str] = None                        # an interpreter that has GStreamer's bindings
    allow_motion: bool = True
    max_velocity: float = 3.0
    max_acceleration: float = 25.0
    damping_lead: bool = True
    sim: bool = False

    def arm(self, name: str) -> ArmEntry:
        for arm in self.arms:
            if arm.name == name:
                return arm
        raise StateError(f"no arm named {name!r} (arms: {', '.join(a.name for a in self.arms) or 'none'})")

    def validate(self) -> None:
        if not self.arms:
            raise StateError("the robot needs at least one arm")
        for label in [self.name, *self.cameras, *[a.name for a in self.arms]]:
            if not NAME.match(label):
                raise StateError(f"{label!r} is not a usable name: letters, digits, - and _ only")
        try:
            address = ipaddress.IPv4Address(self.address)
        except ValueError:
            raise StateError(f"the address must be this computer's IPv4 address, not {self.address!r}") from None
        if address.is_unspecified or address.is_multicast:
            raise StateError(f"{self.address} is not one computer's address")
        for limit in (self.max_velocity, self.max_acceleration):
            if not (math.isfinite(limit) and limit > 0):
                raise StateError("the speed and acceleration limits must be positive numbers")
        for port in [self.port, self.camera_port, self.camera_port + 1, *[a.port for a in self.arms]]:
            if not 1024 <= port <= 65535:
                raise StateError(f"port {port} is not between 1024 and 65535")
        for what, values in (("name", [a.name for a in self.arms]), ("controller", [a.hand for a in self.arms]),
                             ("port", [self.port, self.camera_port, self.camera_port + 1] + [a.port for a in self.arms])):
            twice = sorted({str(v) for v in values if values.count(v) > 1})
            if twice:
                raise StateError(f"two arms or services have the same {what}: {', '.join(twice)}")
        for arm in self.arms:
            if arm.hand not in HANDS:
                raise StateError(f"arm {arm.name}: the controller is left or right, not {arm.hand!r}")
        usb_ports = list(self.cameras.values())
        twice = sorted({port for port in usb_ports if usb_ports.count(port) > 1})
        if twice:
            raise StateError(f"two cameras are on the same USB port: {', '.join(twice)}")

    def to_dict(self) -> dict:
        return {"name": self.name, "address": self.address, "port": self.port,
                "arms": {a.name: {"hand": a.hand, "port": a.port} for a in self.arms},
                "cameras": dict(self.cameras), "camera_port": self.camera_port, "camera_python": self.camera_python,
                "allow_motion": self.allow_motion, "max_velocity": self.max_velocity,
                "max_acceleration": self.max_acceleration, "damping_lead": self.damping_lead, "sim": self.sim}

    @classmethod
    def from_dict(cls, raw: dict) -> "RobotConfig":
        try:
            arms = [ArmEntry(str(name), str(a["hand"]), int(a["port"])) for name, a in (raw.get("arms") or {}).items()]
            known = {k: raw[k] for k in ("port", "camera_port", "camera_python", "allow_motion", "max_velocity",
                                         "max_acceleration", "damping_lead", "sim") if raw.get(k) is not None}
            config = cls(str(raw["name"]), str(raw["address"]), arms=arms,
                         cameras={str(k): str(v) for k, v in (raw.get("cameras") or {}).items()}, **known)
        except (KeyError, TypeError, ValueError, AttributeError) as e:
            raise StateError(f"the robot configuration is not valid: {e!r}") from None
        config.validate()
        return config


class RobotStore:
    """The robot computer's files."""

    def __init__(self, root: Optional[Path] = None):
        self.root = (root or config_dir()) / "robot"
        self.config_path = self.root / "config.yaml"
        self.token_path = self.root / "token"           # shared by this computer's own processes, never sent out
        self._identity = self.root / "identity.json"
        self._clients = self.root / "clients.json"
        self._pairing = self.root / "pairing.json"
        self._sessions = self.root / "sessions.json"

    # configuration
    def load(self) -> RobotConfig:
        try:
            raw = yaml.safe_load(self.config_path.read_text())
        except FileNotFoundError:
            raise StateError("this computer is not set up as a robot yet: run `mm host setup`") from None
        except yaml.YAMLError as e:
            raise StateError(f"{self.config_path}: {e}") from None
        if not isinstance(raw, dict):
            raise StateError(f"{self.config_path} is not a mapping")
        return RobotConfig.from_dict(raw)

    def save(self, config: RobotConfig) -> None:
        config.validate()
        write_private(self.config_path, yaml.safe_dump(config.to_dict(), sort_keys=False))

    def robot_id(self) -> str:
        """Made once and kept: an operator recognises the robot by it wherever its address moves."""
        with locked(self._identity):
            identity = read_json(self._identity, None)
            if identity is None:
                identity = {"id": uuid.uuid4().hex}
                write_private(self._identity, json.dumps(identity))
        return identity["id"]

    def local_token(self) -> str:
        with locked(self.token_path):
            if not self.token_path.exists():
                write_private(self.token_path, secrets.token_urlsafe(32))
        return self.token_path.read_text().strip()

    # pairing
    def open_pairing(self, now: Optional[float] = None) -> str:
        """A new one-time code. It replaces an unused one."""
        code = "".join(secrets.choice(CODE_ALPHABET) for _ in range(CODE_LENGTH))
        now = time.time() if now is None else now
        with locked(self._pairing):
            write_private(self._pairing, json.dumps({"code": digest(code), "expires": now + CODE_TTL_S, "attempts": 0}))
        return code

    def redeem(self, code: str, client_name: str, address: str, now: Optional[float] = None) -> Optional[str]:
        """The new client's token when the code is the open one, else None. A code works once, and a few wrong
        guesses close it."""
        now = time.time() if now is None else now
        with locked(self._pairing):
            pairing = read_json(self._pairing, None)
            if pairing is None:
                return None
            if now > pairing["expires"]:
                self._pairing.unlink(missing_ok=True)
                return None
            if not hmac.compare_digest(digest(normal_code(code)), pairing["code"]):
                pairing["attempts"] += 1
                if pairing["attempts"] >= CODE_ATTEMPTS:
                    self._pairing.unlink(missing_ok=True)
                else:
                    write_private(self._pairing, json.dumps(pairing))
                return None
            self._pairing.unlink(missing_ok=True)
        token = secrets.token_urlsafe(32)
        with locked(self._clients):
            clients = read_json(self._clients, [])
            clients.append({"id": secrets.token_hex(4), "name": client_name[:64], "token": digest(token),
                            "paired": int(now), "address": address})
            write_private(self._clients, json.dumps(clients, indent=1))
        return token

    def clients(self) -> list[dict]:
        return read_json(self._clients, [])

    def client_of(self, token: str) -> Optional[dict]:
        presented, found = digest(token), None
        for client in self.clients():
            if hmac.compare_digest(presented, client["token"]):
                found = client
        return found

    def is_paired(self, client_id: str) -> bool:
        return any(client["id"] == client_id for client in self.clients())

    # sessions
    def remember_session(self, client: dict, arm: str, session: str) -> None:
        """Whose session an arm has, so that revoking that client can end it. An arm has one session at a time:
        a new one takes the place of the one before."""
        with locked(self._sessions):
            sessions = read_json(self._sessions, {})
            sessions[arm] = {"client": client["id"], "name": client["name"], "session": session}
            write_private(self._sessions, json.dumps(sessions))

    def sessions(self, who: set[str]) -> dict[str, dict]:
        """By arm, the sessions opened by clients with one of these ids or names. They stay remembered until
        forget_session(), so that ending one can be tried again."""
        return {arm: record for arm, record in read_json(self._sessions, {}).items()
                if who & {record["client"], record["name"]}}

    def forget_session(self, arm: str, session: str) -> None:
        with locked(self._sessions):
            sessions = read_json(self._sessions, {})
            if sessions.get(arm, {}).get("session") == session:
                del sessions[arm]
                write_private(self._sessions, json.dumps(sessions))

    def revoke(self, who: str) -> list[dict]:
        """Remove the clients with this id or name; returns them."""
        with locked(self._clients):
            clients = read_json(self._clients, [])
            gone = [c for c in clients if who in (c["id"], c["name"])]
            if gone:
                write_private(self._clients, json.dumps([c for c in clients if c not in gone], indent=1))
        return gone


def normal_code(text: str) -> str:
    return "".join(c for c in text.upper() if c in CODE_ALPHABET)


def spoken_code(code: str) -> str:
    return "-".join(code[i:i + 4] for i in range(0, len(code), 4))


# ── the operator computer ──
@dataclass
class PairedRobot:
    id: str
    name: str
    address: str
    port: int
    token: str

    @property
    def url(self) -> str:
        return f"http://{self.address}:{self.port}"


class OperatorStore:
    """The robots this computer is paired with."""

    def __init__(self, root: Optional[Path] = None):
        self.path = (root or config_dir()) / "robots.json"

    def robots(self) -> list[PairedRobot]:
        try:
            return [PairedRobot(**r) for r in read_json(self.path, [])]
        except TypeError as e:
            raise StateError(f"{self.path} is damaged: {e}") from None

    def _write(self, robots: list[PairedRobot]) -> None:
        write_private(self.path, json.dumps([vars(r) for r in robots], indent=1))

    def add(self, robot: PairedRobot) -> None:
        """A robot paired again replaces its earlier entry, also one of the same name."""
        with locked(self.path):
            self._write([r for r in self.robots() if r.id != robot.id and r.name != robot.name] + [robot])

    def remove(self, name: str) -> bool:
        with locked(self.path):
            robots = self.robots()
            kept = [r for r in robots if r.name != name]
            if len(kept) != len(robots):
                self._write(kept)
        return len(kept) != len(robots)

    def find(self, name: Optional[str] = None) -> PairedRobot:
        robots = self.robots()
        if not robots:
            raise StateError("no robot is paired with this computer: run `mm host pair` on the robot computer, "
                             "then `mm pair <its address> <code>` here")
        if name is None:
            if len(robots) > 1:
                raise StateError(f"several robots are paired: name one of {', '.join(r.name for r in robots)}")
            return robots[0]
        for robot in robots:
            if robot.name == name:
                return robot
        raise StateError(f"no paired robot is named {name!r} (paired: {', '.join(r.name for r in robots)})")


def this_computer() -> str:
    return socket.gethostname().split(".")[0] or "operator"
