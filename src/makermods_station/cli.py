"""mm: remote teleoperation (host, pair, check, drive, park) and the client of a makermods station."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Optional

from .client import StationClient, StationError

HOLD_WARNING = """\
!! TORQUE IS OFF while recording: the arm has no brakes and drops unless someone holds it.
!! Hold the arm before lifting it, guide it through the motion, and bring it back to rest
!! (folded against the base) before `mm record stop`."""


def _deg(v: Optional[float], width: int = 7, digits: int = 1) -> str:
    return f"{math.degrees(v):{width}.{digits}f}" if v is not None else " " * (width - 1) + "-"


def _num(v: Optional[float], width: int = 6, digits: int = 1) -> str:
    return f"{v:{width}.{digits}f}" if v is not None else " " * (width - 1) + "-"


def _print_json(obj) -> None:
    print(json.dumps(obj, indent=2))


def describe_status(st: dict) -> str:
    torque = st.get("torque")
    lines = [f"state     {st.get('state')}" + (f" ({st['phase']})" if st.get("phase") else "")
             + ({"on": "  torque ON", "off": "  torque off"}.get(torque, "  torque UNKNOWN") if torque else "")]
    if st.get("loop_hz") is not None:
        gap = st.get("loop_gap_max_ms") or 0
        lines.append(f"loop      {st['loop_hz']:.1f} Hz" + (f" (longest gap {gap:.1f} ms)" if gap else ""))
    if st.get("busy"):
        lines.append(f"busy      {st['busy']}")
    run = st.get("run")
    if run:
        loops = run["loops"] if run["loops"] is not None else "∞"
        lines.append(f"run       {run['id']}: {run['trajectory']} loop {run['loop']}/{loops} at speed "
                     f"{run['speed']:g} ({run['elapsed_s']:.0f} s)")
    rec = st.get("recording")
    if rec:
        lines.append(f"recording {rec['name']}: {rec['samples']} samples, {rec['elapsed_s']:.1f} s")
    if st.get("fault"):
        lines.append(f"{'recovery' if st.get('state') == 'recovery' else 'fault':<10}{st['fault']}")
    if st.get("message"):
        lines.append(f"message   {st['message']}")
    fb = st.get("feedback") or {}
    if fb.get("stale"):
        lines.append(f"stale     no recent feedback from {', '.join(fb['stale'])}")
    ctl = st.get("control") or {}
    if ctl.get("stalled"):
        lines.append(f"control   {ctl['stalled']}")
    wd = (st.get("robot") or {}).get("watchdog_ms")
    if wd and st.get("state") != "unavailable":
        lines.append("watchdog  " + ", ".join(f"{k} {v:g} ms" if v is not None else f"{k} ?" for k, v in wd.items()))
    last = st.get("last_run")
    if last and not run:
        lines.append(f"last run  {last['id']}: {last.get('trajectory')} {last.get('loops_completed')} loop(s), "
                     f"{last.get('stop_reason')} -> {last.get('result')}")
    return "\n".join(lines)


def joint_table(names: list[str], joints: dict, telemetry: dict) -> list[str]:
    q, dq, tau = joints.get("q") or [], joints.get("dq") or [], joints.get("tau") or []
    temp, faults = telemetry.get("temp") or [], telemetry.get("faults") or []
    out = [f"{'joint':<14}{'pos deg':>9}{'vel deg/s':>11}{'torque Nm':>11}{'temp C':>8}  fault"]
    for i, n in enumerate(names):
        g = lambda arr: arr[i] if i < len(arr) else None   # noqa: E731
        vel = g(dq)
        out.append(f"{n:<14}{_deg(g(q), 9)}{_deg(vel, 11) if vel is not None else '          -'}"
                   f"{_num(g(tau), 11, 2)}{_num(g(temp), 8)}  {g(faults) or ''}")
    return out


# ── commands ──
def cmd_status(c: StationClient, a) -> int:
    st = c.status()
    if a.json:
        _print_json(st)
    else:
        print(describe_status(st))
    return 0


def cmd_watch(c: StationClient, a) -> int:
    names = (c.status().get("robot") or {}).get("joints") or []
    status, joints, tel = {}, {}, {}
    last_draw = 0.0
    tty = sys.stdout.isatty()
    try:
        for msg in c.stream(rate=a.rate):
            kind = msg.get("type")
            if kind == "status":
                status = msg
                names = (msg.get("robot") or {}).get("joints") or names
            elif kind == "joints":
                joints = msg
            elif kind == "telemetry":
                tel = msg
            now = time.monotonic()
            if now - last_draw < 1.0 / a.rate and kind == "joints":
                continue
            last_draw = now
            screen = [describe_status({**status, **{k: tel.get(k) for k in ("loop_hz", "loop_gap_max_ms") if tel}}),
                      ""] + joint_table(names, joints, tel) + ["", "Ctrl-C to exit (the arm is not affected)"]
            if tty:
                sys.stdout.write("\x1b[H\x1b[J" + "\n".join(screen) + "\n")
            else:
                sys.stdout.write("\n".join(screen) + "\n\n")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    return 0


def cmd_stream(c: StationClient, a) -> int:
    try:
        for msg in c.stream(rate=a.rate):
            if a.joints_only and msg.get("type") != "joints":
                continue
            sys.stdout.write(json.dumps(msg, separators=(",", ":")) + "\n")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    return 0


def cmd_cameras(c: StationClient, a) -> int:
    cams = c.cameras()
    if a.json:
        _print_json(cams)
        return 0
    if not cams:
        print("no cameras configured")
    for cam in cams:
        state = f"streaming {cam['fps']:.1f} fps, {cam['kbit_s'] / 1000:.1f} Mbit/s to {cam['watchers']}" \
            if cam["active"] else "idle"
        missing = "" if cam["present"] else "  (device missing)"
        print(f"{cam['id']:<10}{cam['width']}x{cam['height']}@{cam['fps_target']}  {state}{missing}\n"
              f"          {cam['device']} -> {cam['resolved']}" + (f"\n          error: {cam['error']}" if cam["error"] else ""))
    return 0


def cmd_snapshot(c: StationClient, a) -> int:
    data = c.snapshot(a.camera)
    out = Path(a.output or f"{a.camera}.jpg")
    out.write_bytes(data)
    print(f"{out} ({len(data) / 1024:.0f} KB)")
    return 0


def _follow(c: StationClient, run_id: str) -> int:
    """Print progress until the run ends; Ctrl-C asks the station to stop it."""
    last = None
    try:
        while True:
            st = c.status()
            run = st.get("run")
            if run is None or run.get("id") != run_id:
                lr = st.get("last_run") or {}
                print(f"ended: {lr.get('stop_reason')} -> {lr.get('result')} ({lr.get('loops_completed')} loop(s))")
                if st.get("fault"):
                    print(f"fault: {st['fault']}")
                return 0 if lr.get("result") == "rest" else 1
            line = f"{st['state']}/{st.get('phase')} loop {run['loop']}/{run['loops'] or '∞'} {st.get('loop_hz', 0):.0f} Hz"
            if line != last:
                print(line)
                last = line
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nstopping (returning to rest)...")
        c.stop()
        return _follow(c, run_id)


def cmd_run(c: StationClient, a) -> int:
    try:
        res = c.run(a.trajectory, loops=a.loops, speed=a.speed)
    except StationError as e:
        if e.request_id is None:
            raise
        time.sleep(2.5)   # past the worker's deadline for it: the outcome is final now
        try:
            out = c.request_outcome(e.request_id)
        except StationError as e2:
            raise StationError(e.status, f"{e.message}; whether the run started is unknown ({e2.message}): "
                                         "check `mm status`") from None
        if not out.get("ok"):
            raise StationError(out.get("code", 0), f"not started: {out.get('error')}") from None
        res = out["data"]
    loops = res["loops"] if res["loops"] is not None else "until stopped"
    print(f"run {res['run_id']}: {res['trajectory']}, {loops} loop(s) of {res['loop_seconds']:.1f} s at speed "
          f"{res['speed']:g}. The arm is moving; `mm stop` returns it to rest.")
    if a.wait:
        return _follow(c, res["run_id"])
    return 0


def cmd_stop(c: StationClient, a) -> int:
    print(c.stop()["message"])
    return 0


def cmd_release(c: StationClient, a) -> int:
    if not a.yes:
        print("release turns torque off where the arm is: it DROPS unless supported. "
              "Support it, then run `mm release --yes`.", file=sys.stderr)
        return 2
    print("WARNING: turning torque off where the arm is. It DROPS unless someone is supporting it.",
          file=sys.stderr)
    print(c.release()["message"])
    return 0


def cmd_connect(c: StationClient, a) -> int:
    print(c.connect(clear_faults=a.clear_faults)["message"])
    return 0


def cmd_faults(c: StationClient, a) -> int:
    print(c.clear_faults()["message"])
    return 0


def cmd_record(c: StationClient, a) -> int:
    if a.action == "start":
        if not a.name:
            raise StationError(0, "mm record start NAME")
        c.record_start(a.name, overwrite=a.overwrite)
        print(HOLD_WARNING)
        print(f"recording {a.name!r}; `mm record stop` saves it")
        return 0
    res = c.record_stop()
    print(f"saved {res['name']}: {res['samples']} samples, {res['duration']:.1f} s ({res.get('rate_hz')} Hz)")
    return 0


def cmd_traj(c: StationClient, a) -> int:
    if a.action == "ls":
        items = c.trajectories()
        if a.json:
            _print_json(items)
            return 0
        for t in items:
            if "error" in t:
                print(f"{t['name']:<24} error: {t['error']}")
            else:
                print(f"{t['name']:<24}{t['duration']:8.1f} s {t['samples']:7d} samples  {t['source']:<9} {t['created']}")
        return 0
    if not a.name:
        raise StationError(0, f"mm traj {a.action} NAME")
    if a.action == "rm":
        c.delete_trajectory(a.name)
        print(f"deleted {a.name}")
        return 0
    t = c.trajectory(a.name)
    if a.json:
        _print_json(t)
        return 0
    print(f"{t['name']}: {t['duration']:.2f} s, {t['samples']} samples, {t['source']} {t['created']}")
    cols = list(zip(*t["q"]))
    for j, col in zip(t["joints"], cols):
        print(f"  {j:<14} {math.degrees(min(col)):+7.1f} .. {math.degrees(max(col)):+7.1f} deg")
    return 0


def cmd_runs(c: StationClient, a) -> int:
    if a.action == "ls":
        items = c.runs()
        if a.json:
            _print_json(items[: a.limit])
            return 0
        for r in items[: a.limit]:
            loops = r.get("loops") if r.get("loops") is not None else "∞"
            print(f"{r['id']:<18}{r.get('trajectory', ''):<16}{r.get('loops_completed', 0)}/{loops} loops "
                  f"x{r.get('speed', '')}  {r.get('duration_s') or '-':>6} s  {r.get('stop_reason') or 'running'}"
                  f" -> {r.get('result') or '-'}")
        return 0
    if not a.id:
        raise StationError(0, f"mm runs {a.action} ID")
    if a.action == "show":
        _print_json(c.run_summary(a.id))
        return 0
    data = c.run_csv(a.id)
    out = Path(a.output or f"{a.id}.csv")
    out.write_bytes(data)
    print(f"{out} ({len(data) / 1024:.0f} KB)")
    return 0


def cmd_teleop(c: StationClient, a) -> int:
    if a.action == "dashboard":
        from .teleop.dashboard import command
    else:
        from .teleop.operator import command
    return command(c, a)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="mm", description="Remote teleoperation of MakerMods arms (host, pair, check, drive, park), "
                                                        "and a station's status, runs, recordings and cameras.")
    ap.add_argument("--host", help="station host[:port] or URL (default: $MM_HOST, else localhost:8700)")
    ap.add_argument("--token", help="API token (default: $MM_TOKEN)")
    ap.add_argument("--json", action="store_true", help="machine-readable output where supported")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--json", action="store_true", default=argparse.SUPPRESS,
                        help="machine-readable output where supported")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def add(name: str, **kw) -> argparse.ArgumentParser:
        return sub.add_parser(name, parents=[common], **kw)

    add("status", help="station state, loop rate, run").set_defaults(fn=cmd_status)
    p = add("watch", help="live per-motor table")
    p.add_argument("--rate", type=float, default=10.0, help="refresh rate, Hz (default 10)")
    p.set_defaults(fn=cmd_watch)
    p = add("stream", help="live messages as JSON lines")
    p.add_argument("--rate", type=float, default=30.0, help="joint message rate, Hz (default 30, max 100)")
    p.add_argument("--joints-only", action="store_true")
    p.set_defaults(fn=cmd_stream)
    add("cameras", help="configured cameras").set_defaults(fn=cmd_cameras)
    p = add("snapshot", help="save one JPEG from a camera")
    p.add_argument("camera")
    p.add_argument("-o", "--output", help="file (default CAMERA.jpg)")
    p.set_defaults(fn=cmd_snapshot)
    p = add("run", help="run a trajectory (the arm moves)")
    p.add_argument("trajectory", nargs="?", default="default")
    p.add_argument("--loops", type=int, help="number of loops (default: until stopped)")
    p.add_argument("--speed", type=float, default=1.0, help="playback speed factor (default 1)")
    p.add_argument("--wait", action="store_true", help="follow the run until it ends; Ctrl-C stops it")
    p.set_defaults(fn=cmd_run)
    add("stop", help="stop the run: return to rest, then torque off").set_defaults(fn=cmd_stop)
    p = add("release", help="torque off where the arm is, in recovery (it drops)")
    p.add_argument("--yes", action="store_true", help="the arm is supported")
    p.set_defaults(fn=cmd_release)
    p = add("connect", help="retry connecting to the robot (read-only; never enables)")
    p.add_argument("--clear-faults", action="store_true", help="also clear motor faults that block connecting")
    p.set_defaults(fn=cmd_connect)
    p = add("faults", help="clear motor faults (torque must be off)")
    p.add_argument("action", choices=["clear"])
    p.set_defaults(fn=cmd_faults)
    p = add("record", help="record a hand-guided trajectory (torque off: hold the arm)")
    p.add_argument("action", choices=["start", "stop"])
    p.add_argument("name", nargs="?")
    p.add_argument("--overwrite", action="store_true")
    p.set_defaults(fn=cmd_record)
    p = add("traj", help="trajectories: ls, show NAME, rm NAME")
    p.add_argument("action", choices=["ls", "show", "rm"])
    p.add_argument("name", nargs="?")
    p.set_defaults(fn=cmd_traj)
    p = add("runs", help="run logs: ls, show ID, pull ID")
    p.add_argument("action", choices=["ls", "show", "pull"])
    p.add_argument("id", nargs="?")
    p.add_argument("-o", "--output", help="pull: file (default ID.csv)")
    p.add_argument("--limit", type=int, default=20)
    p.set_defaults(fn=cmd_runs)
    p = add("teleop", help="drive a remote arm with a leader arm: test the link, drive, park, dashboard")
    p.add_argument("action", choices=["test", "drive", "park", "dashboard"])
    p.add_argument("--leader", help="star:<serial port> or quest3s:<left|right>")
    p.add_argument("--seconds", type=float, help="stop after this long (default: until Ctrl-C)")
    p.add_argument("--arm", action="append", metavar="NAME=HOST[:PORT][,LEADER]",
                   help="dashboard, drive: one arm and the leader that drives it; repeat for a second arm")
    p.add_argument("--cameras", help="dashboard, quest3s: the camera sender's URL")
    p.add_argument("--camera-token-file", help="dashboard, quest3s: file with the camera sender's token")
    p.add_argument("--port", type=int, default=8720, help="dashboard: local port (default 8720)")
    p.add_argument("--quest-port", type=int, default=8730, help="quest3s: port of the headset page (default 8730)")
    p.add_argument("--quest-wifi", metavar="ADDRESS",
                   help="quest3s: serve the headset page over Wi-Fi with HTTPS at this computer's address (default: USB)")
    p.set_defaults(fn=cmd_teleop)
    from .remote import hostcli, operatorcli
    hostcli.add_parser(add)
    operatorcli.add_parsers(add)
    return ap


def main(argv: Optional[list[str]] = None) -> int:
    a = build_parser().parse_args(argv)
    c = StationClient(a.host, a.token)
    try:
        return a.fn(c, a)
    except StationError as e:
        print(f"mm: {e.message if e.status in (0, 409, 404, 422) else e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    except BrokenPipeError:   # output piped into head and the like
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        return 0


if __name__ == "__main__":
    sys.exit(main())
