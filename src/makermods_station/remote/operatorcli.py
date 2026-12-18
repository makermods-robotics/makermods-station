"""The operator computer's commands: pair with a robot, check the path to it, drive it with a headset, park it."""

from __future__ import annotations

import argparse
import http.client
import json
import shutil
import subprocess
import sys
import time
import urllib.request
from types import SimpleNamespace
from typing import Optional

from ..client import StationClient, StationError
from .door import SERVICE, WELL_KNOWN
from .state import DEFAULT_PORT, OperatorStore, PairedRobot, StateError, normal_code, this_computer

PARK_TIMEOUT_S = 120.0
LINK_SECONDS, LINK_HZ = 5.0, 50.0
STALL_MS = 30.0           # a round trip this much longer than usual reaches the arm as a jerk at headset speeds
SLOW_MS = 120.0           # a usual round trip above this is felt as the arm lagging behind the hand


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect)


class RobotClient(StationClient):
    """To a paired robot: never through a proxy named in the environment and never on to where a redirect points.
    Either would be handed this computer's token."""

    _open = staticmethod(DIRECT.open)


def reach(robot: PairedRobot) -> StationClient:
    """A client for the robot, once the computer at its address has shown this robot's id."""
    try:
        identity = RobotClient(robot.url, "", timeout=5.0)._get(WELL_KNOWN)
    except StationError as e:
        raise StateError(f"{robot.name} is not answering at {robot.address}:{robot.port} ({e.message}). Is its "
                         f"service running (`mm host status` there)? If its address changed: "
                         f"`mm robots {robot.name} --address NEW`") from None
    if not isinstance(identity, dict) or identity.get("id") != robot.id:
        raise StateError(f"the computer at {robot.address}:{robot.port} is not {robot.name}: if the robot moved, "
                         f"`mm robots {robot.name} --address NEW`")
    return RobotClient(robot.url, robot.token, timeout=10.0)


def split_address(text: str, port: Optional[int]) -> tuple[str, int]:
    host, _, given = text.removeprefix("http://").rstrip("/").partition(":")
    port = port or (int(given) if given.isdigit() else DEFAULT_PORT)
    if not host or not 0 < port <= 65535:
        raise StateError(f"{text!r} is not an address, or its port is not between 1 and 65535")
    return host, port


def pair(store: OperatorStore, a) -> int:
    address, port = split_address(a.address, a.port)
    client = RobotClient(f"http://{address}:{port}", "", timeout=10.0)
    try:
        identity = client._get(WELL_KNOWN)
    except StationError as e:
        raise StateError(f"no robot answers at {address}:{port} ({e.message})") from None
    if not isinstance(identity, dict) or identity.get("service") != SERVICE:
        raise StateError(f"{address}:{port} is not a robot's teleoperation service")
    try:
        paired = client._post("/v1/pair", {"code": normal_code(a.code), "name": this_computer()})
    except StationError as e:
        raise StateError(e.message) from None
    robot = PairedRobot(paired["id"], a.name or paired["name"], address, port, paired["token"])
    store.add(robot)
    print(f"paired with {robot.name}. Next: `mm check`, then `mm drive`.")
    return 0


def robots(store: OperatorStore, a) -> int:
    if a.address:
        if not a.name:
            raise StateError("name the robot whose address changed: `mm robots NAME --address NEW`")
        old = store.find(a.name)
        address, port = split_address(a.address, None)
        moved = PairedRobot(old.id, old.name, address, port if ":" in a.address else old.port, old.token)
        reach(moved)
        store.add(moved)
        print(f"{moved.name} is now at {moved.address}:{moved.port}")
        return 0
    listed = []
    for robot in store.robots():
        try:
            reach(robot)
            state = "reachable"
        except StateError as e:
            state = str(e)
        listed.append({"name": robot.name, "address": robot.address, "port": robot.port, "id": robot.id, "state": state})
    if a.json:
        print(json.dumps(listed, indent=2))
        return 0
    if not listed:
        print("no robot is paired: `mm pair <robot's address> <code>`")
    for r in listed:
        print(f"{r['name']:<20} {r['address']}:{r['port']}  {r['state']}")
    return 0


def unpair(store: OperatorStore, a) -> int:
    robot = store.find(a.name)
    try:
        not_ended = reach(robot)._request("DELETE", "/v1/pair").get("not_ended")
        told = "and told the robot to forget this computer"
        if not_ended:
            told += (". Its session there could NOT be ended (" + "; ".join(not_ended) + "): have "
                     f"`mm host revoke {this_computer()}` run on the robot computer")
    except (StateError, StationError):
        told = f"the robot did not answer: also run `mm host revoke {this_computer()}` there"
    store.remove(robot.name)
    print(f"unpaired from {robot.name}; {told}")
    return 0


def arm_clients(robot: PairedRobot, described: dict, only: Optional[list[str]] = None) -> dict[str, StationClient]:
    names = [arm["name"] for arm in described["arms"]]
    unknown = [name for name in only or [] if name not in names]
    if unknown:
        raise StateError(f"{robot.name} has no arm named {', '.join(unknown)} (arms: {', '.join(names)})")
    return {name: RobotClient(f"{robot.url}/arms/{name}", robot.token, timeout=PARK_TIMEOUT_S)
            for name in names if not only or name in only}


def torque_of(client: StationClient) -> str:
    """``off`` only when the arm's host says so and every motor confirmed it; else ``on`` or the reason it is not
    known."""
    try:
        status = client.status()
    except StationError as e:
        return f"unknown ({e.message})"
    unconfirmed = status.get("unconfirmed_motors")
    if status.get("torque") == "off" and unconfirmed:
        return f"unknown (motors {unconfirmed} did not confirm torque off)"
    return status.get("torque") or "unknown"


def not_off(arms: dict[str, StationClient]) -> dict[str, StationClient]:
    return {name: client for name, client in arms.items() if torque_of(client) != "off"}


def confirmed(question: str, word: str) -> bool:
    try:
        return input(f"{question} Type '{word}': ").strip() == word
    except EOFError:
        return False


def park_arms(arms: dict[str, StationClient]) -> int:
    """Park exactly these arms: the ones the operator was asked about."""
    failed = 0
    for name, client in arms.items():
        try:
            unconfirmed = client._post("/v1/stop", {"confirm_clear": True}).get("unconfirmed_motors")
        except StationError as e:
            failed += 1
            print(f"{name}: NOT parked: {e.message}", file=sys.stderr)
            continue
        if unconfirmed:
            failed += 1
            print(f"{name}: motors {unconfirmed} did NOT confirm torque off: the arm may still be held, and is not "
                  "known to be at rest. Have it supported on site before its motors' power is cut", file=sys.stderr)
        else:
            print(f"{name}: at rest, torque off")
    return 1 if failed else 0


def park(store: OperatorStore, a) -> int:
    robot = store.find(a.robot)
    powered = not_off(arm_clients(robot, reach(robot)._get("/v1/robot")))
    if not powered:
        print("torque is off for every arm")
        return 0
    if not confirmed(f"{', '.join(powered)} will move back to rest. Is the area clear on site?", "clear"):
        return 1
    return park_arms(powered)


def airdrop_is_on() -> bool:
    """macOS only: the AirDrop radio interface is up, which takes the Wi-Fi radio away about twice a second."""
    if sys.platform != "darwin":
        return False
    try:
        shown = subprocess.run(["ifconfig", "awdl0"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    return "<UP" in shown.partition("\n")[0] or ",UP," in shown.partition("\n")[0]


def drive(store: OperatorStore, a) -> int:
    from ..teleop import cockpit
    from ..teleop.operator import leader as open_leader

    robot = store.find(a.robot)
    described = reach(robot)._get("/v1/robot")
    if not described.get("allow_motion"):
        raise StateError(f"{robot.name} is set up as view only: its operators cannot turn torque on")
    arms = arm_clients(robot, described, a.arm)
    hands = {arm["name"]: arm["hand"] for arm in described["arms"]}
    link = SimpleNamespace(action="drive", quest_port=a.quest_port, quest_wifi=a.wifi, camera_token=robot.token,
                           open_in_headset=True, open_url=DIRECT.open,
                           cameras=f"{robot.url}/cameras" if described.get("cameras") and not a.no_cameras else None)
    try:
        specs = [cockpit.ArmSpec(name, client, open_leader(f"quest3s:{hands[name]}", link))
                 for name, client in arms.items()]
    except ValueError as e:
        raise StateError(str(e)) from None
    for name in arms:
        print(f"{hands[name]} controller -> arm {name}")
    if airdrop_is_on():
        print("note: AirDrop is on, which makes this computer's Wi-Fi stall and the arms jerk: see `mm check`")
    try:
        if not cockpit.confirm_clear():
            return 1
    except EOFError:
        return 1
    code = cockpit.control(specs, a.seconds)
    powered = not_off(arms)
    if not powered:
        return code
    if not confirmed(f"\n{', '.join(powered)}: torque is not off. Move back to rest and turn torque off? "
                     "Is the area clear on site?", "park"):
        print("Torque stays ON. Park later with `mm park`.", file=sys.stderr)
        return code or 1
    return park_arms(powered) or code


def measure_link(robot: PairedRobot, seconds: float = LINK_SECONDS, rate: float = LINK_HZ) -> list[float]:
    """Round trips to the robot in ms, one request at a time on a connection that stays open."""
    connection = http.client.HTTPConnection(robot.address, robot.port, timeout=3.0)
    times, start = [], time.monotonic()
    try:
        for i in range(max(1, int(seconds * rate))):
            time.sleep(max(0.0, start + i / rate - time.monotonic()))
            sent = time.monotonic()
            connection.request("GET", WELL_KNOWN)
            connection.getresponse().read()
            times.append((time.monotonic() - sent) * 1e3)
    finally:
        connection.close()
    return times


def percentile(values: list[float], p: float) -> float:
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(len(ordered) * p))]


def headset_state() -> tuple[str, str]:
    """ok, warn or fail, and what to tell the operator about the headset on USB."""
    adb = shutil.which("adb")
    if adb is None:
        return "fail", "adb is not installed: install Android platform-tools to use the headset over USB"
    try:
        lines = subprocess.run([adb, "devices"], capture_output=True, text=True, timeout=10).stdout.splitlines()[1:]
    except (OSError, subprocess.SubprocessError) as e:
        return "fail", f"adb did not run: {e}"
    states = [line.split()[1] for line in lines if len(line.split()) >= 2]
    if "device" in states:
        return "ok", "connected over USB"
    if "unauthorized" in states:
        return "warn", "plugged in, but USB debugging is not allowed yet: put the headset on and choose Allow"
    return "warn", "not seen on USB: plug it in, with Developer Mode on"


def check(store: OperatorStore, a) -> int:
    robot = store.find(a.robot)
    results: list[tuple[str, str, str]] = []

    def say(level: str, what: str, detail: str) -> None:
        results.append((level, what, detail))
        if not a.json:
            print(f"{ {'ok': ' ok ', 'warn': 'WARN', 'fail': 'FAIL'}[level] }  {what:<14} {detail}", flush=True)

    try:
        client = reach(robot)
        described = client._get("/v1/robot")
    except (StateError, StationError) as e:
        say("fail", "robot", str(getattr(e, "message", e)))
        described = None
    if described is not None:
        say("ok", "robot", f"{robot.name} at {robot.address}:{robot.port}, paired as {described['client']}")
        try:
            times = measure_link(robot, a.seconds)
        except (OSError, http.client.HTTPException) as e:
            times = []
            say("fail", "link", f"lost while it was measured: {e or type(e).__name__}")
        steady = True
        if times:
            p50, p99, worst = percentile(times, .5), percentile(times, .99), max(times)
            steady = p99 - p50 <= STALL_MS
            felt = (["it stalls, and the arms jerk at each stall"] * (not steady)
                    + ["the arms will lag behind the hands"] * (p50 > SLOW_MS))
            say("warn" if felt else "ok", "link",
                f"round trip {p50:.0f} ms usually, {p99:.0f} ms for the slowest 1%, {worst:.0f} ms longest"
                + "".join(f"; {note}" for note in felt))
        if not steady and airdrop_is_on():
            say("warn", "airdrop", "AirDrop is on, which takes this computer's Wi-Fi radio away about twice a second "
                                   "and may be the cause: see docs/troubleshooting.md")
        for name, arm in arm_clients(robot, described).items():
            try:
                s = arm.status()
                unconfirmed = s.get("unconfirmed_motors")
                bad = s.get("fault") or unconfirmed or s["state"] not in ("connected", "enabled")
                say("fail" if bad else "ok", f"arm {name}",
                    f"{s['state']}, torque {s['torque']}, loop {s['loop_hz']:.0f} Hz"
                    + (f", fault: {s['fault']}" if s.get("fault") else "")
                    + (f", motors {unconfirmed} did not confirm torque off" if unconfirmed else "")
                    + ("" if s.get("allow_motion") else ", view only"))
            except StationError as e:
                say("fail", f"arm {name}", e.message)
        if described.get("cameras"):
            try:
                for camera in RobotClient(f"{robot.url}/cameras", robot.token, timeout=10.0)._get("/api/state")["cameras"]:
                    live = camera["status"] == "live"
                    say("ok" if live else "warn", f"camera {camera['name']}", camera["status"])
            except StationError as e:
                say("warn", "cameras", e.message)
    level, detail = headset_state()
    say(level, "headset", detail)
    if a.json:
        print(json.dumps([{"level": level, "check": what, "detail": detail} for level, what, detail in results], indent=2))
    return 1 if any(level == "fail" for level, _, _ in results) else 0


def add_parsers(add) -> None:
    def command(action):
        def run(client, a) -> int:
            try:
                return action(OperatorStore(), a)
            except StateError as e:
                print(f"mm: {e}", file=sys.stderr)
                return 1
        return run

    p = add("pair", help="pair this computer with a robot, using the code from `mm host pair`")
    p.add_argument("address", help="the robot computer's address or Tailscale name")
    p.add_argument("code")
    p.add_argument("--name", help="what to call the robot here (default: the name it gives)")
    p.add_argument("--port", type=int, help=f"default {DEFAULT_PORT}")
    p.set_defaults(fn=command(pair))
    p = add("robots", help="the robots this computer is paired with")
    p.add_argument("name", nargs="?")
    p.add_argument("--address", help="the robot NAME is at a new address")
    p.set_defaults(fn=command(robots))
    p = add("unpair", help="forget a robot")
    p.add_argument("name")
    p.set_defaults(fn=command(unpair))
    p = add("check", help="test the path to the robot, its arms and cameras, and the headset")
    p.add_argument("robot", nargs="?", help="its name, when several are paired")
    p.add_argument("--seconds", type=float, default=LINK_SECONDS, help=argparse.SUPPRESS)
    p.set_defaults(fn=command(check))
    p = add("drive", help="drive the robot's arms with a Meta Quest 3S")
    p.add_argument("robot", nargs="?", help="its name, when several are paired")
    p.add_argument("--arm", action="append", metavar="NAME", help="drive only this arm; repeat")
    p.add_argument("--no-cameras", action="store_true", help="do not show the robot's cameras in the headset")
    p.add_argument("--wifi", metavar="ADDRESS",
                   help="serve the headset page over Wi-Fi with HTTPS at this computer's address (default: USB)")
    p.add_argument("--quest-port", type=int, default=8730, help="port of the headset page (default 8730)")
    p.add_argument("--seconds", type=float, help="end control after this long")
    p.set_defaults(fn=command(drive))
    p = add("park", help="bring the robot's powered arms back to rest, then torque off")
    p.add_argument("robot", nargs="?", help="its name, when several are paired")
    p.set_defaults(fn=command(park))
