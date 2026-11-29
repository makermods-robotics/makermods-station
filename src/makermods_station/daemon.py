"""mm-daemon: starts the arm worker and the API server as separate processes and keeps them up.

The API process is restarted if it exits; the worker (and the arm with it) is not disturbed. On
SIGTERM or Ctrl-C the worker brings any run to rest and confirms torque off before it exits. If the
arm cannot be brought to rest it keeps holding, and the daemon waits (with the API still up, so
`mm stop` can retry and `mm release --yes` can drop it) for as long as the worker is alive.

The worker reports over a pipe every 0.5 s that it is alive and whether killing it could drop the
arm (it holds, or may hold). The daemon never kills a worker that holds unless the operator forces
it: a second SIGTERM / Ctrl-C tells the worker to exit at once (a powered arm is left to its motor
watchdogs) and kills it if it has not exited FORCE_KILL_S later. Without that, only a worker that
has stopped reporting (hung or suspended) and was not holding is killed.

One daemon per station: it holds a lock for its port, refuses to start while another daemon or an
orphaned worker holds the station, and gives its two children a fresh instance id, which the API
must present to the worker before the worker takes any command or heartbeat from it.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import logging
import os
import secrets
import signal
import subprocess
import sys
import time
from typing import Optional

from . import config as config_mod
from . import ipc

log = logging.getLogger("makermods_station.daemon")

RESTART_DELAY_S = 1.0
HUNG_S = 10.0           # no liveness report for this long: the worker is hung (or suspended)
NOTE_S = 15.0           # how often a stop waiting on a holding arm says so
FORCE_KILL_S = 3.0      # after a forced stop request, a worker still running this long is killed
API_STOP_S = 5.0


class Child:
    def __init__(self, name: str, module: str, config_path: Optional[str], env: dict):
        self.name = name
        self.args = [sys.executable, "-m", module] + (["--config", config_path] if config_path else [])
        self.env = env
        self.proc: Optional[subprocess.Popen] = None
        self.restarts = 0
        self.started = 0.0

    def start(self, env: Optional[dict] = None, pass_fds: tuple = ()) -> None:
        # Own session: a Ctrl-C in the terminal reaches only the daemon, which stops the worker first.
        self.proc = subprocess.Popen(self.args, start_new_session=True, env={**self.env, **(env or {})},
                                     pass_fds=pass_fds)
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


class Liveness:
    """The worker's reports over its pipe: when the newest arrived (monotonic) and what it said."""

    def __init__(self):
        self.fd: Optional[int] = None
        self.buf = b""
        self.last: dict = {}
        self.seen = 0.0

    def start(self, worker: Child) -> None:
        """Start ``worker`` with the write end of a new pipe."""
        self.close()
        r, w = os.pipe()
        os.set_blocking(r, False)
        try:
            worker.start(env={ipc.ENV_LIVENESS_FD: str(w)}, pass_fds=(w,))
        finally:
            os.close(w)
        self.fd, self.buf, self.last, self.seen = r, b"", {}, time.monotonic()

    def close(self) -> None:
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def poll(self) -> None:
        while self.fd is not None:
            try:
                data = os.read(self.fd, 65536)
            except (BlockingIOError, InterruptedError):
                break
            if not data:   # the worker closed its end (it is exiting)
                break
            self.buf += data
        *lines, self.buf = self.buf.split(b"\n")
        for line in lines:
            try:
                self.last, self.seen = json.loads(line), time.monotonic()
            except ValueError:
                pass

    def age(self) -> float:
        self.poll()
        return time.monotonic() - self.seen

    @property
    def holding(self) -> bool:
        return bool(self.last.get("holding"))


def _lock(path) -> Optional[object]:
    f = open(path, "w")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        f.close()
        return None
    return f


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
    station_lock = _lock(cfg.lock_path)
    if station_lock is None:
        log.error("another daemon for this station (port %d) is running (%s)", cfg.port, cfg.lock_path)
        return 1
    orphan = _lock(cfg.worker_lock_path)
    if orphan is None:
        log.error("a worker for this station (port %d) is still running without its daemon (%s): it may be "
                  "holding the arm. Stop it first (it returns the arm to rest on SIGTERM)", cfg.port,
                  cfg.worker_lock_path)
        return 1
    orphan.close()   # the worker takes it next; this daemon's own lock keeps any other daemon out meanwhile
    path = str(cfg.path) if cfg.path else None
    log.info("robot %s (%s via %s), API on %s:%d%s, data in %s", cfg.robot.type, cfg.robot.profile,
             cfg.robot.backend, cfg.host, cfg.port, " with a token" if cfg.token else "", cfg.data_dir)
    if cfg.robot.backend == "mock":
        log.info("simulated motors: pass --config with robot.backend set to drive hardware")
    env = {**os.environ, ipc.ENV_INSTANCE: secrets.token_hex(16)}
    env.pop(ipc.ENV_LIVENESS_FD, None)
    worker = Child("worker", "makermods_station.worker", path, env)
    liveness = Liveness()
    api = Child("api", "makermods_station.api", path, env)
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

    liveness.start(worker)
    api.start()
    status = 0
    next_hung_note = 0.0
    try:
        while not signals:
            time.sleep(0.2)
            if not worker.alive() and not signals:
                code = worker.proc.returncode
                log.error("worker exited (status %s)", code)
                if code == ipc.EXIT_LOCKED:
                    log.error("another worker holds this station; giving up")
                    status = 1
                    break
                worker.restarts += 1
                if worker.restarts > 5:
                    log.error("worker keeps exiting; giving up")
                    status = 1
                    break
                time.sleep(3.0)
                liveness.start(worker)
            if worker.alive() and liveness.age() > HUNG_S and time.monotonic() >= next_hung_note:
                next_hung_note = time.monotonic() + NOTE_S
                log.critical("the worker has not reported for %.0f s: it is hung or suspended", liveness.age())
            if not signals:
                keep_api()
    finally:
        log.info("stopping: worker first (returns the arm to rest; the API stays up meanwhile)")
        worker.signal(signal.SIGTERM)
        handled = signals
        forced_at: Optional[float] = None
        next_note = time.monotonic() + NOTE_S
        silent_noted = False
        while worker.alive():
            time.sleep(0.2)
            now = time.monotonic()
            if signals > handled:   # another Ctrl-C / SIGTERM: the operator forces the exit
                handled = signals
                if forced_at is None:
                    forced_at = now
                    log.warning("second stop request: the worker exits now (a powered arm is left to its motor "
                                "watchdogs); killed if still running in %.0f s", FORCE_KILL_S)
                    worker.signal(signal.SIGUSR2)
            if forced_at is not None and now - forced_at > FORCE_KILL_S:
                log.critical("the worker did not exit after the forced stop: killing it")
                worker.proc.kill()
                break
            age = liveness.age()
            if age > HUNG_S and not liveness.holding:
                log.critical("the worker has not reported for %.0f s (hung or suspended) and was not holding the "
                             "arm: killing it", age)
                worker.proc.kill()
                break
            if now >= next_note or (age > HUNG_S and not silent_noted):
                next_note = now + NOTE_S
                silent_noted = age > HUNG_S
                st = liveness.last
                if age > HUNG_S:
                    log.critical("the worker has not reported for %.0f s and was %s with torque %s: not killing a "
                                 "worker that may hold the arm. Stop again (Ctrl-C, `systemctl kill`) to force it",
                                 age, st.get("state"), st.get("torque"))
                elif liveness.holding:
                    log.warning("waiting: the worker is %s with torque %s. `mm stop` retries the return to rest, "
                                "`mm release --yes` drops the arm (support it first); stop again to force an exit",
                                st.get("state"), st.get("torque"))
                else:
                    log.info("waiting for the worker (%s)", st.get("state"))
            keep_api()
        if worker.proc is not None:
            worker.proc.wait()
        liveness.close()
        api.stop(API_STOP_S)
        station_lock.close()
    return status


if __name__ == "__main__":
    sys.exit(main())
