"""mm-daemon: starts the arm worker and the API server as separate processes and keeps them up.

The API process is restarted if it exits; the worker (and the arm with it) is not disturbed. On
SIGTERM or Ctrl-C the worker brings any run to rest and confirms torque off before it exits. If the
arm cannot be brought to rest it keeps holding, and the daemon waits (with the API still up, so
`mm stop` can retry and `mm release --yes` can drop it) for as long as the worker is alive: it
never kills a working worker. Only a worker whose heartbeat stops (hung or suspended, so its
control loop has stopped too) is killed. A second SIGTERM / Ctrl-C makes the worker exit at once,
leaving a powered arm to its motor watchdogs.
"""

from __future__ import annotations

import argparse
import json
import logging
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional

from . import config as config_mod

log = logging.getLogger("makermods_station.daemon")

RESTART_DELAY_S = 1.0
HUNG_S = 10.0           # a worker heartbeat this old: the worker is hung (or suspended)
NOTE_S = 15.0           # how often a stop waiting on a holding arm says so
API_STOP_S = 5.0


class Child:
    def __init__(self, name: str, module: str, config_path: Optional[str]):
        self.name = name
        self.args = [sys.executable, "-m", module] + (["--config", config_path] if config_path else [])
        self.proc: Optional[subprocess.Popen] = None
        self.restarts = 0
        self.started = 0.0

    def start(self) -> None:
        # Own session: a Ctrl-C in the terminal reaches only the daemon, which stops the worker first.
        self.proc = subprocess.Popen(self.args, start_new_session=True)
        self.started = time.monotonic()
        log.info("%s started (pid %d)", self.name, self.proc.pid)

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def signal(self, sig: int) -> None:
        if self.alive():
            self.proc.send_signal(sig)

    def stop(self, timeout: float) -> None:
        if not self.alive():
            return
        self.proc.send_signal(signal.SIGTERM)
        try:
            self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            log.error("%s did not exit within %.0f s; killing it", self.name, timeout)
            self.proc.kill()
            self.proc.wait()


def read_heartbeat(path: Path) -> Optional[dict]:
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


class Heartbeat:
    """The worker's heartbeat file, as last seen. The worker removes it on its way out, so a
    missing file counts from the last heartbeat seen (from the worker's start before the first)."""

    def __init__(self, path: Path, worker: Child):
        self.path, self.worker = path, worker
        self.last: Optional[dict] = None
        self.seen = 0.0          # monotonic time of the newest heartbeat seen

    def poll(self) -> None:
        hb = read_heartbeat(self.path)
        if hb is None or self.worker.proc is None or hb.get("pid") != self.worker.proc.pid:
            return
        age = max(0.0, time.time() - float(hb.get("time", 0.0)))
        seen = time.monotonic() - age
        if seen > self.seen:
            self.last, self.seen = hb, seen

    def age(self) -> float:
        self.poll()
        return time.monotonic() - max(self.seen, self.worker.started)


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="mm-daemon", description="makermods-station daemon (arm worker + API server)")
    ap.add_argument("--config", help="station YAML file (default: simulated arm, loopback only, no cameras)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s daemon %(levelname)s %(message)s")
    try:
        cfg = config_mod.load(a.config)   # fail early on a bad file
    except config_mod.ConfigError as e:
        log.error("%s", e)
        return 2
    cfg.ensure_dirs()
    path = str(cfg.path) if cfg.path else None
    log.info("robot %s (%s via %s), API on %s:%d%s, data in %s", cfg.robot.type, cfg.robot.profile,
             cfg.robot.backend, cfg.host, cfg.port, " with a token" if cfg.token else "", cfg.data_dir)
    if cfg.robot.backend == "mock":
        log.info("simulated motors: pass --config with robot.backend set to drive hardware")
    worker = Child("worker", "makermods_station.worker", path)
    heartbeat = Heartbeat(cfg.run_dir / "worker.heartbeat", worker)
    api = Child("api", "makermods_station.api", path)
    signals = 0

    def on_signal(signum, _frame) -> None:
        nonlocal signals
        signals += 1

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    def keep_api() -> None:
        if not api.alive():
            log.error("api exited (status %s); restarting", api.proc.returncode)
            api.restarts += 1
            time.sleep(RESTART_DELAY_S)
            api.start()

    worker.start()
    api.start()
    next_hung_note = 0.0
    try:
        while not signals:
            time.sleep(0.2)
            if not worker.alive() and not signals:
                code = worker.proc.returncode
                log.error("worker exited (status %s)", code)
                worker.restarts += 1
                if worker.restarts > 5:
                    log.error("worker keeps exiting; giving up")
                    break
                time.sleep(3.0)
                worker.start()
            if worker.alive() and heartbeat.age() > HUNG_S and time.monotonic() >= next_hung_note:
                next_hung_note = time.monotonic() + NOTE_S
                log.critical("the worker has not written its heartbeat for %.0f s: it is hung or suspended",
                             heartbeat.age())
            if not signals:
                keep_api()
    finally:
        log.info("stopping: worker first (returns the arm to rest; the API stays up meanwhile)")
        worker.signal(signal.SIGTERM)
        forwarded = signals
        next_note = time.monotonic() + NOTE_S
        while worker.alive():
            time.sleep(0.2)
            if signals > forwarded:   # another Ctrl-C / SIGTERM: the worker exits at once
                forwarded = signals
                log.warning("second stop request: telling the worker to exit now")
                worker.signal(signal.SIGTERM)
            age = heartbeat.age()
            if age > HUNG_S:
                log.critical("the worker's heartbeat is %.0f s old (hung or suspended; its control loop has "
                             "stopped too): killing it", age)
                worker.proc.kill()
                break
            if time.monotonic() >= next_note:
                next_note = time.monotonic() + NOTE_S
                hb = heartbeat.last or {}
                if hb.get("holding"):
                    log.warning("waiting: the worker is %s with torque %s. `mm stop` retries the return to rest, "
                                "`mm release --yes` drops the arm (support it first); Ctrl-C again exits now",
                                hb.get("state"), hb.get("torque"))
                else:
                    log.info("waiting for the worker (%s)", hb.get("state"))
            keep_api()
        if worker.proc is not None:
            worker.proc.wait()
        api.stop(API_STOP_S)
    return 0


if __name__ == "__main__":
    sys.exit(main())
