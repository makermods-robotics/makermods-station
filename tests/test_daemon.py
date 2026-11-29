import json
import os
import signal
import socket
import subprocess
import sys
import time

from makermods_station.client import StationClient
from makermods_station.daemon import HUNG_S


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _start(tmp_path):
    port = _free_port()
    cfg = tmp_path / "station.yaml"
    cfg.write_text(f"station: {{port: {port}, data_dir: data, runtime_dir: run}}\nrobot: {{backend: mock}}\n")
    log = open(tmp_path / "daemon.log", "w")
    proc = subprocess.Popen([sys.executable, "-m", "makermods_station.daemon", "--config", str(cfg)],
                            stdout=log, stderr=subprocess.STDOUT)
    client = StationClient(f"127.0.0.1:{port}", timeout=5)
    deadline = time.monotonic() + 60
    while True:
        try:
            if client.status().get("state") == "idle":
                return proc, client
        except Exception:
            pass
        assert proc.poll() is None and time.monotonic() < deadline, (tmp_path / "daemon.log").read_text()
        time.sleep(0.2)


def test_sigterm_during_a_run_returns_to_rest_before_exit(tmp_path):
    proc, client = _start(tmp_path)
    try:
        assert (tmp_path / "run" / "worker.heartbeat").exists()
        run_id = client.run("default", speed=0.5)["run_id"]
        deadline = time.monotonic() + 30
        while client.status().get("phase") != "playing":
            assert time.monotonic() < deadline
            time.sleep(0.2)
        time.sleep(HUNG_S)        # an uptime past the hung threshold: exiting must not look hung
        proc.send_signal(signal.SIGTERM)
        assert proc.wait(60) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
    summary = json.loads((tmp_path / "data" / "runs" / f"{run_id}.json").read_text())
    assert summary["stop_reason"] == "daemon shutdown" and summary["result"] == "rest"
    log = (tmp_path / "daemon.log").read_text()
    assert "killing it" not in log and "CRITICAL" not in log, log
    assert not (tmp_path / "run" / "worker.heartbeat").exists()


def test_a_suspended_worker_is_killed_on_stop(tmp_path):
    proc, client = _start(tmp_path)
    try:
        pid = json.loads((tmp_path / "run" / "worker.heartbeat").read_text())["pid"]
        os.kill(pid, signal.SIGSTOP)
        proc.send_signal(signal.SIGTERM)
        assert proc.wait(HUNG_S + 20) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
    assert "hung or suspended" in (tmp_path / "daemon.log").read_text()
