"""`mm host ...`: set up and look after the robot computer's teleoperation service."""

from __future__ import annotations

import argparse
import ipaddress
import json
import logging
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from typing import Callable, Optional

from ..media.options import USB_PATH
from . import service
from .state import (CODE_TTL_S, DEFAULT_PORT, HANDS, NAME, ArmEntry, Busy, RobotConfig, RobotStore, StateError,
                    locked, spoken_code)

PARK_TIMEOUT_S = 120.0


def tailnet_name() -> Optional[str]:
    """This computer's name on the tailnet, which is how operators know it."""
    try:
        shown = subprocess.run(["tailscale", "status", "--self", "--json"], capture_output=True, text=True, timeout=10)
        return json.loads(shown.stdout)["Self"]["HostName"] or None
    except (OSError, subprocess.SubprocessError, ValueError, KeyError, TypeError):
        return None


def tailnet_address() -> Optional[str]:
    tailscale = shutil.which("tailscale")
    if tailscale is None:
        return None
    try:
        lines = subprocess.run([tailscale, "ip", "-4"], capture_output=True, text=True, timeout=10).stdout.split()
    except (OSError, subprocess.SubprocessError):
        return None
    return lines[0] if lines else None


def propose_hands(arms: list[str]) -> dict[str, str]:
    """An arm named left or right gets that controller; the others take what is free, in order."""
    hands = {name: name for name in arms if name in HANDS}
    free = [h for h in HANDS if h not in hands.values()]
    for name in arms:
        if name not in hands and free:
            hands[name] = free.pop(0)
    return hands


def camera_name(name: str, hands: dict[str, str]) -> str:
    """The name the operator sees: a camera named after an arm goes to the side of the controller driving it,
    which is where the headset shows it."""
    return re.sub(r"[A-Za-z0-9]+", lambda word: hands.get(word.group(), word.group()), name)


def rig_arms_and_cameras() -> tuple[list[str], dict[str, str]]:
    """The arms in the SDK's rig file, and its USB cameras by USB port."""
    try:
        from metal_arm.rig import Rig, RigError
    except ImportError:
        raise StateError("the arm SDK is not installed: install makermods-station with its `robot` extra") from None
    try:
        rig = Rig.load()
    except RigError as e:
        raise StateError(str(e)) from None
    if not rig.arms:
        raise StateError(f"no arms in {rig.path}: describe the bench first with `metal-arm rig init --detect`, "
                         "then `metal-arm identify --assign`")
    from ..media.devices import usb_port_of
    cameras = {}
    for name, camera_id in rig.cameras.items():
        port = usb_port_of(f"/dev/v4l/by-path/{camera_id[4:]}-video-index0") if camera_id.startswith("usb:") else None
        if port is not None:
            cameras[port] = name
    return list(rig.arms), cameras


def build_config(a, ask: Callable[[str, str], str]) -> RobotConfig:
    """The configuration `mm host setup` writes. ``ask(question, default)`` returns the answer."""
    address = a.address or ("127.0.0.1" if a.sim else tailnet_address())
    if address is None:
        raise StateError("Tailscale is not running here: start it, or name this computer's address with --address")
    try:
        ipaddress.IPv4Address(address)
    except ValueError:
        raise StateError(f"--address takes this computer's IPv4 address, not {address!r}") from None
    if not service.is_this_computers(address):
        raise StateError(f"{address} is not an address of this computer")
    name = a.name or (None if a.address or a.sim else tailnet_name()) or socket.gethostname().split(".")[0]
    rig_arms, rig_cameras = (["left", "right"], {}) if a.sim else rig_arms_and_cameras()
    chosen: dict[str, Optional[str]] = {}
    for text in a.arm or rig_arms:
        arm, _, hand = text.partition(":")
        chosen[arm] = hand or None
    unknown = [arm for arm in chosen if arm not in rig_arms and not a.sim]
    if unknown:
        raise StateError(f"not in the rig file: {', '.join(unknown)} (arms there: {', '.join(rig_arms)})")
    if len(chosen) > len(HANDS):
        raise StateError(f"a headset drives two arms: choose them with --arm (arms: {', '.join(chosen)})")
    proposed = propose_hands(list(chosen))
    arms = []
    for index, (arm, hand) in enumerate(chosen.items()):
        hand = hand or ask(f"Which controller drives arm {arm!r}, left or right?", proposed[arm])
        arms.append(ArmEntry(arm, hand, a.port + 1 + index))
    hands = {arm.name: arm.hand for arm in arms}

    cameras: dict[str, str] = {}
    python = None

    def add_camera(camera: str, usb_path: str) -> None:
        if not NAME.match(camera):
            raise StateError(f"{camera!r} is not a usable camera name: letters, digits, - and _ only")
        if camera in cameras:
            raise StateError(f"two cameras are named {camera}")
        cameras[camera] = usb_path

    if a.camera:
        for text in a.camera:
            camera, _, usb_path = text.partition("=")
            if not USB_PATH.match(usb_path):
                raise StateError(f"--camera takes NAME=USB_PORT, such as top=1-2.3, not {text!r}")
            add_camera(camera, usb_path)
    elif not a.no_cameras and not a.sim:
        from ..media.devices import usb_cameras
        for usb_path, product in usb_cameras():
            known = camera_name(rig_cameras[usb_path], hands) if usb_path in rig_cameras else ""
            answer = ask(f"Camera on USB port {usb_path} ({product}): its name, such as top or left_wrist "
                         f"(the side the headset shows it on); empty to leave it out", known)
            if answer:
                add_camera(answer, usb_path)
    if cameras:
        python = service.gstreamer_python()
        if python is None:
            print("mm: no Python here has GStreamer's bindings (python3-gi, gstreamer1.0-plugins-*): "
                  "set up without cameras", file=sys.stderr)
            cameras = {}
    config = RobotConfig(name, address, a.port, arms, cameras, a.port + 10, python, not a.view_only,
                         a.max_velocity, a.max_acceleration, not a.no_damping_lead, a.sim)
    config.validate()
    return config


def describe(config: RobotConfig) -> str:
    lines = [f"{config.name} at http://{config.address}:{config.port}"
             + ("  (simulated arms)" if config.sim else "")]
    for arm in config.arms:
        lines.append(f"  arm {arm.name:<12} driven by the {arm.hand} controller")
    for camera, usb_path in config.cameras.items():
        lines.append(f"  camera {camera:<9} USB port {usb_path}")
    lines.append(f"  speed limit {config.max_velocity:g} rad/s, {config.max_acceleration:g} rad/s^2"
                 + ("" if config.allow_motion else "  (view only: operators cannot turn torque on)"))
    return "\n".join(lines)


def confirmed(question: str, word: str) -> bool:
    try:
        return input(f"{question} Type '{word}': ").strip() == word
    except EOFError:
        return False


FOREGROUND = "`mm host run` is running on this computer: park the arms and stop it in its terminal (Ctrl-C) first"


def stop_what_runs(store: RobotStore) -> None:
    """Stop the service as it was last set up, and be sure that it stopped. Its configuration is still the one on
    disk, so its arms can be asked and parked until then."""
    try:
        with locked(store.root / "foreground", wait=False):
            pass
    except Busy:
        raise StateError(FOREGROUND) from None
    systemd = service.has_systemd()
    try:
        running = store.load()
    except StateError as e:
        # No earlier setup, or one that cannot be read and so cannot be asked about its arms. systemd still
        # knows whether a unit of it is running, and `mm host run` would hold the lock above.
        running = None
        if store.config_path.exists():
            print(f"mm: the earlier configuration cannot be read and is replaced ({e})", file=sys.stderr)
    if systemd:
        if running is not None:
            service.refuse_unless_released(running, store)
        service.stop()
    if running is None or not service.is_this_computers(running.address):
        return
    if not systemd:
        service.refuse_unless_released(running, store)
    still = service.answering(running, store)
    if still:
        raise StateError(f"still running: {', '.join(still)}. Stop what runs them first")


def setup(store: RobotStore, a) -> int:
    interactive = sys.stdin.isatty() and not a.yes

    def ask(question: str, default: str) -> str:
        if not interactive:
            return default
        return input(f"{question} [{default}] ").strip() or default

    config = build_config(a, ask)
    systemd = service.has_systemd()
    if systemd and not a.no_start and config.allow_motion and not service.enable_linger():
        raise StateError("this user's services are stopped, in the end by force, when its last login session "
                         "closes, which must not happen to a program holding an arm. Allow them to keep running, "
                         f"then run setup again: sudo loginctl enable-linger {os.environ.get('USER', '$USER')}")
    with locked(store.root / "lifecycle"):
        stop_what_runs(store)
        store.save(config)
        store.robot_id()
        store.local_token()
        print(describe(config))
        if a.no_start:
            if systemd:
                service.disable()
            print("Saved, and not running. Start it with `mm host start`, or in this terminal with `mm host run`.")
        elif systemd:
            service.install(config, store)
            print("The service is running and starts by itself at boot.")
        else:
            print("This computer has no systemd user services: run it in a terminal with `mm host run`.")
    print("Next: `mm host pair` prints a code for the operator computer.")
    return 0


def pair(store: RobotStore, a) -> int:
    config = store.load()
    running = service.ask(config, store, config.port, "/.well-known/makermods/robot", token=False)
    code = store.open_pairing()
    where = config.address if config.port == DEFAULT_PORT else f"{config.address}:{config.port}"
    print(f"Pairing code: {spoken_code(code)}    (works once, for {CODE_TTL_S / 60:.0f} minutes)\n\n"
          f"On the operator computer:\n  mm pair {where} {spoken_code(code)}")
    if running.get("id") != store.robot_id():
        print("\nThe service is not answering here yet: start it with `mm host start` (or `mm host run`).",
              file=sys.stderr)
    return 0


def clients(store: RobotStore, a) -> int:
    listed = [{k: c[k] for k in ("id", "name", "paired", "address")} for c in store.clients()]
    if a.json:
        print(json.dumps(listed, indent=2))
        return 0
    if not listed:
        print("no computer is paired: `mm host pair`")
    for c in listed:
        print(f"{c['id']}  {c['name']:<24} paired {time.strftime('%Y-%m-%d %H:%M', time.localtime(c['paired']))} "
              f"from {c['address']}")
    return 0


def revoke(store: RobotStore, a) -> int:
    gone = store.revoke(a.name)
    who = {a.name} | {c["id"] for c in gone}
    if not gone and not store.sessions(who):
        print(f"mm: no paired computer has the id or name {a.name!r} (see `mm host clients`)", file=sys.stderr)
        return 1
    for c in gone:
        print(f"revoked {c['name']} ({c['id']}): it can no longer reach the arms")
    ended, failed = service.end_sessions(store.load(), store, who)
    print("\n".join(ended + failed) if ended or failed else "It had no session open.")
    if failed:
        print(f"Until its session is ended it can still move that arm: run `mm host revoke {a.name}` again, or "
              "`mm host park`.", file=sys.stderr)
        return 1
    print("A powered arm stays powered: `mm host status` shows it, `mm host park` brings it to rest. "
          "Video it was already watching stops when it stops watching.")
    return 0


def status(store: RobotStore, a) -> int:
    config = store.load()
    units = service.unit_states(config) if service.has_systemd() else {}
    door = service.ask(config, store, config.port, "/.well-known/makermods/robot", token=False)
    report = {"name": config.name, "address": config.address, "port": config.port, "id": store.robot_id(),
              "front_door": ("ok" if door.get("id") == store.robot_id() else "not running" if door.get("down")
                             else door.get("error", "another program answers")),
              "arms": {arm.name: service.ask(config, store, arm.port, "/v1/status") for arm in config.arms},
              "cameras": service.ask(config, store, config.camera_port, "/api/state") if config.cameras else None,
              "units": units, "paired": len(store.clients()),
              "starts_at_boot": service.lingers() if units else False}
    if a.json:
        print(json.dumps(report, indent=2))
        return 0
    print(f"{config.name}  http://{config.address}:{config.port}  id {report['id'][:8]}")
    print(f"  front door    {report['front_door']}")
    for arm in config.arms:
        s = report["arms"][arm.name]
        if "error" in s:
            line = arm_trouble(s, service.arm_unit(arm.name), units)
        else:
            line = (f"{s['state']}, torque {s['torque'].upper() if s['torque'] == 'on' else s['torque']}, "
                    f"{s['loop_hz']:.0f} Hz" + (f", FAULT {s['fault']}" if s.get("fault") else "")
                    + (f", motors {s['unconfirmed_motors']} did NOT confirm torque off" if s.get("unconfirmed_motors") else "")
                    + (f", {s['message']}" if s.get("message") else ""))
        print(f"  arm {arm.name:<9} {line}  ({arm.hand} controller)")
    if config.cameras:
        s = report["cameras"]
        print("  cameras       " + (f"not running ({s['error']})" if "error" in s else
                                    ", ".join(f"{c['name']} {c['status']}" for c in s["cameras"])))
    print(f"  paired        {report['paired']} computer(s)")
    if units:
        down = [name for name, state in units.items() if state != "active"]
        print("  service       " + ("running" if not down else "not active: " + ", ".join(down))
              + ("" if report["starts_at_boot"] else "; starts only after a login (sudo loginctl enable-linger $USER)"))
    return 0


def arm_trouble(answer: dict, unit: str, units: dict[str, str]) -> str:
    """Why an arm's host gave no status, from what systemd knows of its unit."""
    state = units.get(unit)
    if state == "activating":
        return ("waiting for the arm, trying again every few seconds: "
                + (service.last_error(unit) or answer["error"]))
    if not answer.get("down"):
        return f"not answering: {answer['error']}"
    if state == "failed":
        return f"ended: {service.last_error(unit) or 'see `mm host logs`'}"
    return "stopped" if state == "inactive" else "not running"


NOT_CONFIRMED = ("motors {motors} did NOT confirm torque off: the arm may still be held, and is not known to be at "
                 "rest. Have it supported before its motors' power is cut")


def park(store: RobotStore, a) -> int:
    config = store.load()
    states = service.torque(config, store)
    unconfirmed = [name for name, state in states.items() if state == "unconfirmed"]
    if unconfirmed:
        print(service.UNCONFIRMED.format(arms=", ".join(unconfirmed)), file=sys.stderr)
    for name in (name for name, state in states.items() if state == "down"):
        print(f"{name}: no program is running for it. If the arm holds, bring it to rest with "
              f"`metal-arm rest --arm {name}`", file=sys.stderr)
    powered = [name for name, state in states.items() if state in ("on", "unknown")]
    failed = len(unconfirmed)
    if not powered:
        if not unconfirmed:
            print("torque is off for every arm that has a program running")
    elif not confirmed(f"{', '.join(powered)} will move back to rest. Is the area clear?", "clear"):
        return 1
    with locked(store.root / "lifecycle"):
        where = lambda c: (c.address, [(arm.name, arm.port) for arm in c.arms])     # noqa: E731
        if powered and where(store.load()) != where(config):
            raise StateError("the robot was set up again while the question stood: run `mm host park` again")
        for name in powered:
            result = service.ask(config, store, config.arm(name).port, "/v1/stop", {"confirm_clear": True},
                                 PARK_TIMEOUT_S)
            motors = result.get("unconfirmed_motors")
            failed += "error" in result or bool(motors)
            print(f"{name}: " + (f"NOT parked: {result['error']}" if "error" in result else
                                 NOT_CONFIRMED.format(motors=motors) if motors else "at rest, torque off"))
        if service.has_systemd():
            service.ask_again_to_stop()
    return 1 if failed else 0


def stop(store: RobotStore, a) -> int:
    if not service.has_systemd():
        raise StateError("nothing runs as a service on this computer: stop `mm host run` with Ctrl-C in its terminal")
    with locked(store.root / "lifecycle"):
        service.refuse_unless_released(store.load(), store)
        service.stop()
        if a.disable:
            service.disable()
    print("stopped: other programs can use the arms now. "
          + ("It stays off until `mm host start`." if a.disable else "It starts again at boot, or with `mm host start`."))
    return 0


def start(store: RobotStore, a) -> int:
    if not service.has_systemd():
        raise StateError("this computer has no systemd user services: run `mm host run` in a terminal")
    with locked(store.root / "lifecycle"):
        config = store.load()
        if config.allow_motion and not service.enable_linger():
            raise StateError(f"first allow this user's services to keep running after it logs out: "
                             f"sudo loginctl enable-linger {os.environ.get('USER', '$USER')}")
        stop_what_runs(store)
        service.install(config, store)
    print("started")
    return 0


def uninstall(store: RobotStore, a) -> int:
    if not service.has_systemd():
        raise StateError("nothing is installed as a service on this computer")
    with locked(store.root / "lifecycle"):
        service.refuse_unless_released(store.load(), store)
        service.stop()
        service.disable()
        for name in (service.TARGET, service.DOOR_UNIT, service.ARM_TEMPLATE, service.CAMERAS_UNIT):
            (service.unit_dir() / name).unlink(missing_ok=True)
        service.systemctl("daemon-reload")
    print(f"the service is removed; the configuration and the paired computers stay in {store.root}")
    return 0


def logs(store: RobotStore, a) -> int:
    units = [part for unit in service.unit_names(store.load()) for part in ("--user-unit", unit)]
    os.execvp("journalctl", ["journalctl", *units, "-n", "100", "-f"])


def run(store: RobotStore, a) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        # Held for as long as this runs, so that setup cannot change the configuration under the programs started
        # here: each of them reads it when it starts.
        with locked(store.root / "foreground", wait=False):
            with locked(store.root / "lifecycle"):
                config = store.load()
                already = service.answering(config, store)
            if already:
                raise StateError(f"already running here: {', '.join(already)}. With the service installed, "
                                 "`mm host stop` first")
            return service.run_in_foreground(config, store)
    except Busy:
        raise StateError("`mm host run` is already running on this computer") from None


def door(store: RobotStore, a) -> int:
    from .door import Door, make_server
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    config = store.load()
    server = make_server(Door(config, store))
    logging.getLogger(__name__).info("%s at http://%s:%d", config.name, config.address, config.port)
    server.serve_forever()
    return 0


def arm(store: RobotStore, a) -> int:
    from ..teleop.host import main as host_main
    return host_main(service.arm_args(store.load(), store, a.name))


ACTIONS = {"setup": setup, "pair": pair, "clients": clients, "revoke": revoke, "status": status, "park": park,
           "stop": stop, "start": start, "uninstall": uninstall, "logs": logs, "run": run, "door": door, "arm": arm}


def add_parser(add) -> None:
    p = add("host", help="the robot computer: set up its teleoperation service, pair operators, park, stop")
    sub = p.add_subparsers(dest="action", required=True, metavar="ACTION")
    s = sub.add_parser("setup", help="choose the arms and cameras, then start the service (also at every boot)")
    s.add_argument("--name", help="what operators see (default: this computer's name)")
    s.add_argument("--address", help="this computer's address for operators (default: its Tailscale address)")
    s.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"first of the ports used (default {DEFAULT_PORT})")
    s.add_argument("--arm", action="append", metavar="NAME[:left|right]",
                   help="an arm of the SDK's rig file and the controller that drives it; repeat (default: all)")
    s.add_argument("--camera", action="append", metavar="NAME=USB_PORT", help="a camera, such as top=1-2.3; repeat")
    s.add_argument("--no-cameras", action="store_true")
    s.add_argument("--max-velocity", type=float, default=RobotConfig.max_velocity, help="rad/s (default 3)")
    s.add_argument("--max-acceleration", type=float, default=RobotConfig.max_acceleration, help="rad/s^2 (default 25)")
    s.add_argument("--no-damping-lead", action="store_true", help="do not command ahead of the target")
    s.add_argument("--view-only", action="store_true", help="operators can watch but never turn torque on")
    s.add_argument("--sim", action="store_true", help="simulated arms on this computer, to try it without a robot")
    s.add_argument("--no-start", action="store_true", help="save the configuration only")
    s.add_argument("--yes", action="store_true", help="take every default without asking")
    sub.add_parser("pair", help="print a one-time code for an operator computer")
    sub.add_parser("clients", help="the paired operator computers")
    s = sub.add_parser("revoke", help="unpair an operator computer")
    s.add_argument("name", help="its id or name from `mm host clients`")
    sub.add_parser("status", help="the service, each arm, the cameras")
    sub.add_parser("park", help="bring every powered arm back to rest, then torque off")
    s = sub.add_parser("stop", help="stop the service so other programs can use the arms")
    s.add_argument("--disable", action="store_true", help="and do not start it at boot")
    sub.add_parser("start", help="start the service, now and at every boot")
    sub.add_parser("uninstall", help="stop the service and remove its units")
    sub.add_parser("logs", help="follow the service's log")
    sub.add_parser("run", help="run everything in this terminal instead of as a service")
    sub.add_parser("door", help="the front door alone (what the service runs)")
    s = sub.add_parser("arm", help="one arm's host alone (what the service runs)")
    s.add_argument("name")
    for parser in sub.choices.values():
        parser.add_argument("--json", action="store_true", default=argparse.SUPPRESS,
                            help="machine-readable output where supported")
    p.set_defaults(fn=lambda client, a: command(a))


def command(a, store: Optional[RobotStore] = None) -> int:
    try:
        return ACTIONS[a.action](store or RobotStore(), a)
    except StateError as e:
        print(f"mm: {e}", file=sys.stderr)
        return 1
    except EOFError:
        print("\nmm: the input ended before every question was answered", file=sys.stderr)
        return 1
    except subprocess.CalledProcessError as e:
        print(f"mm: {' '.join(e.cmd)} failed: {(e.stderr or e.stdout or '').strip()}", file=sys.stderr)
        return 1
    except subprocess.TimeoutExpired as e:
        print(f"mm: {' '.join(e.cmd)} did not finish: see `mm host status`", file=sys.stderr)
        return 1
