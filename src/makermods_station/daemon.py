"""mm-daemon: starts the arm worker and the API server as separate processes and keeps them up.

The API process is restarted if it exits; the worker (and the arm with it) is not disturbed. On
SIGTERM or Ctrl-C the worker brings any run to rest and turns torque off before everything exits.
"""

from __future__ import annotations

import argparse
import logging
import signal
import subprocess
import sys
import time
from typing import Optional

from . import config as config_mod

log = logging.getLogger("makermods_station.daemon")

WORKER_STOP_S = 30.0    # a run returns to rest before the worker exits
RESTART_DELAY_S = 1.0


class Child:
    def __init__(self, name: str, module: str, config_path: Optional[str]):
        self.name = name
        self.args = [sys.executable, "-m", module] + (["--config", config_path] if config_path else [])
        self.proc: Optional[subprocess.Popen] = None
        self.restarts = 0

    def start(self) -> None:
        # Own session: a Ctrl-C in the terminal reaches only the daemon, which stops the worker first.
        self.proc = subprocess.Popen(self.args, start_new_session=True)
        log.info("%s started (pid %d)", self.name, self.proc.pid)

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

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


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="mm-daemon", description="makermods-station daemon (arm worker + API server)")
    ap.add_argument("--config", help="station YAML file (default: simulated arm, no cameras)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s daemon %(levelname)s %(message)s")
    cfg = config_mod.load(a.config)   # fail early on a bad file
    cfg.ensure_dirs()
    path = str(cfg.path) if cfg.path else None
    log.info("robot %s (%s via %s), API on %s:%d, data in %s", cfg.robot.type, cfg.robot.profile,
             cfg.robot.backend, cfg.host, cfg.port, cfg.data_dir)
    worker = Child("worker", "makermods_station.worker", path)
    api = Child("api", "makermods_station.api", path)
    stopping = False

    def on_signal(signum, _frame) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    worker.start()
    api.start()
    try:
        while not stopping:
            time.sleep(0.2)
            if not worker.alive() and not stopping:
                code = worker.proc.returncode
                log.error("worker exited (status %s)", code)
                worker.restarts += 1
                if worker.restarts > 5:
                    log.error("worker keeps exiting; giving up")
                    break
                time.sleep(3.0)
                worker.start()
            if not api.alive() and not stopping:
                log.error("api exited (status %s); restarting", api.proc.returncode)
                api.restarts += 1
                time.sleep(RESTART_DELAY_S)
                api.start()
    finally:
        log.info("stopping: worker first (returns the arm to rest)")
        worker.stop(WORKER_STOP_S)
        api.stop(5.0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
