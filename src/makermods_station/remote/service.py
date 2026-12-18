"""The robot computer's programs: what each is started with, their systemd user units, and a foreground launcher.

One ``mm-teleop-host`` per arm, the camera sender and the front door. Under systemd each is its own unit, so the
door or the cameras restarting never touches an arm's program. An arm's program is never killed and never restarted
after it held torque: only one that could not start (arm unpowered, address not up yet) is tried again.
"""

from __future__ import annotations

import http.client
import json
import logging
import os
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional

from .state import RobotConfig, RobotStore, StateError

log = logging.getLogger("makermods_station.remote.service")

TARGET = "makermods-teleop.target"
DOOR_UNIT = "makermods-teleop-door.service"
ARM_TEMPLATE = "makermods-teleop-arm@.service"
CAMERAS_UNIT = "makermods-teleop-cameras.service"
NOT_READY = 75           # mm-teleop-host: nothing was powered, so it may be started again
RETRY_S = 5
SESSION_END_TRIES = 10
GST_CHECK = "import gi; gi.require_version('Gst', '1.0'); from gi.repository import Gst"


def arm_unit(name: str) -> str:
    return ARM_TEMPLATE.replace("@", f"@{name}")


def mm_command() -> list[str]:
    return [sys.executable, "-m", "makermods_station.cli"]


def arm_args(config: RobotConfig, store: RobotStore, name: str) -> list[str]:
    """Arguments of ``mm-teleop-host`` for this arm."""
    arm = config.arm(name)
    args = (["--sim"] if config.sim else ["--arm", name]) + [
        "--bind", config.address, "--port", str(arm.port), "--token-file", str(store.token_path),
        "--max-velocity", str(config.max_velocity), "--max-acceleration", str(config.max_acceleration)]
    return args + ["--allow-motion"] * config.allow_motion + ["--damping-lead"] * config.damping_lead


def package_path(store: RobotStore) -> Path:
    """A folder with this package and nothing else, for an interpreter outside this environment."""
    folder = store.root / "pythonpath"
    link = folder / "makermods_station"
    source = Path(__file__).resolve().parent.parent
    if not link.is_symlink() or link.resolve() != source:
        folder.mkdir(parents=True, exist_ok=True)
        link.unlink(missing_ok=True)
        link.symlink_to(source, target_is_directory=True)
    return folder


def camera_command(config: RobotConfig, store: RobotStore) -> list[str]:
    command = [config.camera_python or sys.executable, "-m", "makermods_station.media", "--bind", config.address,
               "--port", str(config.camera_port), "--token-file", str(store.token_path)]
    for name, usb_path in config.cameras.items():
        command += ["--camera", f"{name}={usb_path}"]
    return command


def camera_environment(config: RobotConfig, store: RobotStore) -> dict[str, str]:
    if config.camera_python in (None, sys.executable):
        return {}
    return {"PYTHONPATH": str(package_path(store))}


def gstreamer_python() -> Optional[str]:
    """An interpreter that has GStreamer's Python bindings, which pip cannot install: this one, or the system's."""
    for python in dict.fromkeys([sys.executable, "/usr/bin/python3"]):
        try:
            if subprocess.run([python, "-c", GST_CHECK], capture_output=True, timeout=20).returncode == 0:
                return python
        except (OSError, subprocess.SubprocessError):
            continue
    return None


# ── systemd ──
def has_systemd() -> bool:
    if not sys.platform.startswith("linux") or shutil.which("systemctl") is None:
        return False
    try:
        return subprocess.run(["systemctl", "--user", "show-environment"], capture_output=True,
                              timeout=10).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def unit_dir() -> Path:
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "systemd" / "user"


def exec_line(command: list[str]) -> str:
    """A command as systemd reads it: % and $ mean something there."""
    return shlex.join(command).replace("%", "%%").replace("$", "$$")


def units(config: RobotConfig, store: RobotStore) -> dict[str, str]:
    """The unit files for this configuration, by file name."""
    mm = exec_line(mm_command())
    wants = unit_names(config)
    files = {
        TARGET: f"""[Unit]
Description=makermods-station remote teleoperation
Wants={' '.join(wants)}

[Install]
WantedBy=default.target
""",
        DOOR_UNIT: f"""[Unit]
Description=makermods-station teleoperation front door
PartOf={TARGET}
# The address it listens on may come up well after boot, so it never gives up restarting.
StartLimitIntervalSec=0

[Service]
ExecStart={mm} host door
Restart=always
RestartSec=2
TimeoutStopSec=10
""",
        ARM_TEMPLATE: f"""[Unit]
Description=makermods-station teleoperation host for arm %i
PartOf={TARGET}
StartLimitIntervalSec=0

[Service]
ExecStart={mm} host arm %i
# SIGTERM with torque on makes the host hold and stay: nothing kills it, and nothing starts it again after it
# held torque. Exit status {NOT_READY} means it never powered the arm (unpowered, or the address is not up yet).
KillSignal=SIGTERM
KillMode=process
SendSIGKILL=no
TimeoutStopSec=infinity
Restart=no
RestartForceExitStatus={NOT_READY}
RestartSec={RETRY_S}
""",
    }
    if config.cameras:
        environment = "".join(f"Environment={shlex.quote(f'{k}={v}')}\n"
                              for k, v in camera_environment(config, store).items())
        files[CAMERAS_UNIT] = f"""[Unit]
Description=makermods-station teleoperation cameras
PartOf={TARGET}
StartLimitIntervalSec=0

[Service]
{environment}ExecStart={exec_line(camera_command(config, store))}
Restart=always
RestartSec=1
# Exit status 2 is a wrong argument, which a restart cannot fix.
RestartPreventExitStatus=2
TimeoutStopSec=20
"""
    return files


def systemctl(*args: str, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(["systemctl", "--user", *args], capture_output=True, text=True, timeout=60, check=check)


def install(config: RobotConfig, store: RobotStore) -> None:
    """Write the units and start them, now and at every boot. The service must be stopped."""
    folder = unit_dir()
    folder.mkdir(parents=True, exist_ok=True)
    for name, text in units(config, store).items():
        (folder / name).write_text(text)
    if not config.cameras:
        (folder / CAMERAS_UNIT).unlink(missing_ok=True)
    systemctl("daemon-reload")
    systemctl("enable", TARGET)
    systemctl("start", TARGET)


def loaded_units() -> dict[str, str]:
    """Every unit of the service that systemd has loaded, also an arm of an earlier setup, with its state."""
    listed = systemctl("list-units", "--all", "--plain", "--no-legend", "makermods-teleop*", check=False)
    if listed.returncode != 0:
        raise StateError(f"systemd did not list the service's units: {listed.stderr.strip() or listed.returncode}")
    return {fields[0]: fields[2] for fields in map(str.split, listed.stdout.splitlines()) if len(fields) >= 3}


def stop() -> None:
    """Stop every unit, and say so if one is still there: a host that holds torque stays."""
    ask_again_to_stop()
    try:
        systemctl("stop", TARGET, arm_unit("*"), DOOR_UNIT, CAMERAS_UNIT, check=False)
    except subprocess.TimeoutExpired:
        pass
    left = sorted(unit for unit, state in loaded_units().items() if state not in ("inactive", "failed"))
    if left:
        raise StateError(f"still running: {', '.join(left)}. An arm's host stays while it holds torque: "
                         "see `mm host status`, park with `mm host park`, then try again")


def ask_again_to_stop() -> None:
    """A host told to stop while it held torque stayed, and no longer remembers being told. Telling it again is
    safe: it exits only with torque off."""
    prefix = ARM_TEMPLATE.partition("@")[0] + "@"
    for unit, state in loaded_units().items():
        if unit.startswith(prefix) and state == "deactivating":
            systemctl("kill", "--signal=SIGTERM", unit, check=False)


def disable() -> None:
    """Do not start at boot. Nothing to do on a computer where it was never installed."""
    if (unit_dir() / TARGET).exists():
        systemctl("disable", TARGET)


def enable_linger() -> bool:
    """Without it the user's services are stopped, in the end by force, when their last login session closes:
    that must never happen to a host that holds an arm."""
    if lingers():
        return True
    try:
        subprocess.run(["loginctl", "enable-linger"], capture_output=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return False
    return lingers()


def unit_states(config: RobotConfig) -> dict[str, str]:
    names = unit_names(config)
    states = systemctl("is-active", *names, check=False).stdout.split()
    return dict(zip(names, states + ["unknown"] * len(names)))


def unit_names(config: RobotConfig) -> list[str]:
    return [DOOR_UNIT] + [arm_unit(a.name) for a in config.arms] + [CAMERAS_UNIT] * bool(config.cameras)


def last_error(unit: str) -> Optional[str]:
    """The newest error a unit logged, for a status line."""
    try:
        lines = subprocess.run(["journalctl", "--user-unit", unit, "-n", "20", "--no-pager", "-o", "cat"],
                               capture_output=True, text=True, timeout=10).stdout.splitlines()
    except (OSError, subprocess.SubprocessError):
        return None
    errors = [line.partition(" ERROR ")[2] for line in lines if " ERROR " in line]
    return errors[-1] if errors else None


def lingers() -> bool:
    """Whether this user's services start at boot, before anyone logs in."""
    try:
        shown = subprocess.run(["loginctl", "show-user", str(os.getuid()), "-p", "Linger"], capture_output=True,
                               text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    return shown.strip() == "Linger=yes"


# ── asking the local programs ──
def is_this_computers(address: str) -> bool:
    """Only an address of this computer can be bound."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind((address, 0))
    except OSError:
        return False
    return True


class NotLocal(OSError):
    pass


def local_request(address: str, port: int, method: str, path: str, body: bytes = b"", token: Optional[str] = None,
                  timeout: float = 3.0) -> tuple[int, bytes]:
    """One request to a program on this computer. Made on a plain connection: no proxy from the environment takes
    part and no redirect is followed, and the local token is sent only to an address this computer still has."""
    if token is not None and not is_this_computers(address):
        raise NotLocal(f"{address} is no longer an address of this computer: run `mm host setup` again")
    connection = http.client.HTTPConnection(address, port, timeout=timeout)
    headers = {"Content-Type": "application/json", "Content-Length": str(len(body))}
    if token is not None:
        headers["Authorization"] = f"Bearer {token}"
    try:
        connection.request(method, path, body=body or None, headers=headers)
        response = connection.getresponse()
        return response.status, response.read()
    finally:
        connection.close()


def ask(config: RobotConfig, store: RobotStore, port: int, path: str, body: Optional[dict] = None,
        timeout: float = 3.0, method: Optional[str] = None, token: bool = True) -> dict:
    """A local program's answer. A failure comes back as ``{"error": ...}``, with ``"down": True`` when nothing
    listens there."""
    try:
        status, data = local_request(config.address, port, method or ("GET" if body is None else "POST"), path,
                                     b"" if body is None else json.dumps(body).encode(),
                                     store.local_token() if token else None, timeout)
        answer = json.loads(data)
    except ConnectionRefusedError as e:
        return {"error": str(e), "down": True}
    except (OSError, http.client.HTTPException, ValueError) as e:
        return {"error": str(e) or type(e).__name__}
    if status != 200 or not isinstance(answer, dict):
        detail = answer.get("detail") if isinstance(answer, dict) else None
        return {"error": detail or f"HTTP {status}"}
    return answer


def torque(config: RobotConfig, store: RobotStore) -> dict[str, str]:
    """Each arm's torque as its host tells it:

    ``on``           the host holds the arm
    ``off``          off, and every motor confirmed it
    ``unconfirmed``  the host is not holding it, but a motor has not confirmed torque off: the arm may be held where
                     it stands, by torque this host did not turn on or could not turn off
    ``down``         no program is running for the arm
    ``unknown``      its host does not answer
    """
    states = {}
    for arm in config.arms:
        status = ask(config, store, arm.port, "/v1/status")
        if status.get("down"):
            states[arm.name] = "down"
        elif status.get("torque") == "on":
            states[arm.name] = "on"
        elif status.get("torque") == "off":
            states[arm.name] = "unconfirmed" if status.get("unconfirmed_motors") else "off"
        else:
            states[arm.name] = "unknown"
    return states


def end_sessions(config: RobotConfig, store: RobotStore, who: set[str]) -> tuple[list[str], list[str]]:
    """End the sessions opened by the clients with these ids or names: their arms hold, with torque as it was.
    Returns a line for each arm whose session was ended, and one for each where that failed. A session that could
    not be ended stays remembered, so that this can be called again."""
    done, failed = [], []
    for arm, record in store.sessions(who).items():
        try:
            port = config.arm(arm).port
        except StateError:
            store.forget_session(arm, record["session"])       # of an earlier setup: its host is gone
            continue
        path = f"/v1/teleop/sessions/{record['session']}"
        answer = ask(config, store, port, path, method="DELETE")
        for _ in range(SESSION_END_TRIES):
            if "coming on" not in str(answer.get("error")):
                break
            time.sleep(0.5)      # torque was coming on for it: the session can be closed once it is on
            answer = ask(config, store, port, path, method="DELETE")
        if "error" not in answer:
            done.append(f"{arm}: its session is ended and the arm holds, torque {answer.get('torque')}")
        elif not answer.get("down") and answer["error"] != "no such session":
            failed.append(f"{arm}: its session could NOT be ended ({answer['error']})")
            continue
        store.forget_session(arm, record["session"])
    return done, failed


UNCONFIRMED = ("{arms}: not every motor has confirmed torque off, so the arm may be held where it stands by torque "
               "this service does not control. Do not cut its power unsupported. To bring it to rest: `mm host stop`, "
               "then `metal-arm rest --arm NAME`")


def refuse_unless_released(config: RobotConfig, store: RobotStore) -> None:
    """Stopping a host that holds torque would wait for ever: it stays until its arm is parked. A host that is
    not holding its arm leaves the motors as they are when it stops, so unconfirmed motors only get a warning."""
    states = torque(config, store)
    powered = [name for name, state in states.items() if state == "on"]
    unknown = [name for name, state in states.items() if state == "unknown"]
    unconfirmed = [name for name, state in states.items() if state == "unconfirmed"]
    if unconfirmed:
        print("mm: " + UNCONFIRMED.format(arms=", ".join(unconfirmed)), file=sys.stderr)
    if unknown and has_systemd():
        # An address that left this computer cannot be asked, but a unit that is not running holds no arm.
        units = loaded_units()
        unknown = [name for name in unknown if units.get(arm_unit(name), "inactive") not in ("inactive", "failed")]
    if powered:
        raise StateError(f"torque is ON for {', '.join(powered)}: park first with `mm host park` "
                         "(the arms move back to rest)")
    if unknown:
        raise StateError(f"torque is not known to be off for {', '.join(unknown)}: see `mm host status`")


def answering(config: RobotConfig, store: RobotStore) -> list[str]:
    """The programs of this configuration that something is listening for."""
    ports = {"front door": config.port, **{f"arm {a.name}": a.port for a in config.arms}}
    return [name for name, port in ports.items() if not ask(config, store, port, "/v1/status", token=False).get("down")]


# ── foreground ──
def run_in_foreground(config: RobotConfig, store: RobotStore) -> int:
    """Everything in this terminal, for a computer without systemd and for trying it out. Ctrl-C asks every program
    to stop and waits for the arms' hosts: one that holds torque stays until its arm is parked."""
    from .door import Door, make_server

    cameras = ("cameras", "")
    children: dict[tuple[str, str], subprocess.Popen] = {}
    retry_at: dict[tuple[str, str], float] = {}
    commands = {("arm", a.name): mm_command() + ["host", "arm", a.name] for a in config.arms}
    if config.cameras:
        commands[cameras] = camera_command(config, store)
    environment = {**os.environ, **camera_environment(config, store)}

    def start(child: tuple[str, str]) -> None:
        # Own session: Ctrl-C in the terminal reaches only this launcher, which then asks each child to stop.
        children[child] = subprocess.Popen(commands[child], start_new_session=True,
                                           env=environment if child == cameras else None)

    asked = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: asked.set())
    server = make_server(Door(config, store))
    threading.Thread(target=server.serve_forever, daemon=True, name="door").start()
    for child in commands:
        start(child)
    log.info("%s at http://%s:%d: pair an operator with `mm host pair`", config.name, config.address, config.port)
    while not asked.wait(0.5):
        for child, process in children.items():
            status = process.poll()
            if status is None:
                continue
            if child not in retry_at:
                again = child == cameras or status == NOT_READY
                log.warning("%s exited with status %d%s", " ".join(child).strip(), status,
                            f": again in {RETRY_S} s" if again else "")
                retry_at[child] = time.monotonic() + RETRY_S if again else float("inf")
            elif time.monotonic() >= retry_at[child]:
                del retry_at[child]
                start(child)
    asked.clear()
    told: set[tuple[str, str]] = set()
    while any(process.poll() is None for process in children.values()):
        # A host told to stop while it held torque stays, and forgets being told: it is told again once its arm
        # has been parked.
        released = {("arm", name) for name, state in torque(config, store).items() if state in ("off", "unconfirmed")}
        for child, process in children.items():
            if process.poll() is None and (child not in told or child in released):
                process.send_signal(signal.SIGTERM)
                told.add(child)
        if asked.wait(1.0):
            asked.clear()
            log.warning("waiting: an arm's host with torque on is never killed from here. Park it with `mm host park`")
    # The door stays for as long as an arm may hold, so that its operator can still park it.
    server.shutdown()
    server.server_close()
    return 0
