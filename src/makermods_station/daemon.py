"""mm-daemon: a foreground launcher for development with simulated motors (robot.backend: mock).

It starts the arm worker and the API server as child processes. Ctrl-C (or SIGTERM) asks the worker
to stop, which brings a running arm to rest first, and waits for it to exit by itself: the worker is
never killed from here, however often you press Ctrl-C. The API is stopped once the worker is gone.
Real hardware runs under the systemd user units in systemd/ instead.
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


def _start(module: str, config_path: Optional[str]) -> subprocess.Popen:
    args = [sys.executable, "-m", module] + (["--config", config_path] if config_path else [])
    # Own session: a Ctrl-C in the terminal reaches only this launcher, which stops the worker first.
    proc = subprocess.Popen(args, start_new_session=True)
    log.info("%s started (pid %d)", module.rsplit(".", 1)[1], proc.pid)
    return proc


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="mm-daemon", description="makermods-station dev launcher (simulated motors only)")
    ap.add_argument("--config", help="station YAML file with robot.backend: mock (default: simulated arm, loopback)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s daemon %(levelname)s %(message)s")
    try:
        cfg = config_mod.load(a.config)
    except config_mod.ConfigError as e:
        log.error("%s", e)
        return 2
    if cfg.robot.backend != "mock":
        log.error("mm-daemon is for simulated motors only; run hardware with the systemd user units "
                  "(systemctl --user start makermods-station.target)")
        return 2
    signals = 0

    def on_signal(_signum, _frame) -> None:
        nonlocal signals
        signals += 1

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    path = str(cfg.path) if cfg.path else None
    worker = _start("makermods_station.worker", path)
    api = _start("makermods_station.api", path)
    try:
        while not signals and worker.poll() is None:
            time.sleep(0.2)
    finally:
        handled = 0
        if worker.poll() is None:
            log.info("stopping the worker (a running arm comes to rest first)")
            worker.send_signal(signal.SIGTERM)
            handled = signals
        while worker.poll() is None:
            time.sleep(0.2)
            if signals > handled:
                handled = signals
                log.warning("waiting for the worker to exit by itself; it is never killed from here. If it holds "
                            "the arm: `mm stop` retries the return to rest, `mm release --yes` drops it")
        log.info("worker exited (status %s)", worker.returncode)
        api.send_signal(signal.SIGTERM)
        try:
            api.wait(10)
        except subprocess.TimeoutExpired:
            api.kill()   # the API never drives the arm
            api.wait()
    return 0 if worker.returncode == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
