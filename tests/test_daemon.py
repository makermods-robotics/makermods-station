import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

from makermods_station.client import StationClient
from makermods_station.daemon import HUNG_S


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _spawn(tmp_path, port, name="daemon"):
    cfg = tmp_path / f"{name}.yaml"
    cfg.write_text(f"station: {{port: {port}, data_dir: data-{name}, runtime_dir: run}}\nrobot: {{backend: mock}}\n")
    log = open(tmp_path / f"{name}.log", "w")
    return subprocess.Popen([sys.executable, "-m", "makermods_station.daemon", "--config", str(cfg)],
                            stdout=log, stderr=subprocess.STDOUT)


def _start(tmp_path, name="daemon", port=None):
    port = port or _free_port()
    proc = _spawn(tmp_path, port, name)
    client = StationClient(f"127.0.0.1:{port}", timeout=5)
    deadline = time.monotonic() + 60
    while True:
        try:
            if client.status().get("state") == "idle":
                return proc, client
        except Exception:
            pass
        assert proc.poll() is None and time.monotonic() < deadline, (tmp_path / f"{name}.log").read_text()
        time.sleep(0.2)


def _worker_pid(daemon_pid: int) -> int:
    for d in Path("/proc").iterdir():
        try:
            if not d.name.isdigit():
                continue
            stat = (d / "stat").read_text()
            ppid = int(stat.rsplit(")", 1)[1].split()[1])
            if ppid == daemon_pid and b"makermods_station.worker" in (d / "cmdline").read_bytes():
                return int(d.name)
        except OSError:
            continue
    raise AssertionError("no worker process")


def test_sigterm_during_a_run_returns_to_rest_before_exit(tmp_path):
    proc, client = _start(tmp_path)
    try:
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
    summary = json.loads((tmp_path / "data-daemon" / "runs" / f"{run_id}.json").read_text())
    assert summary["stop_reason"] == "daemon shutdown" and summary["result"] == "rest"
    log = (tmp_path / "daemon.log").read_text()
    assert "killing it" not in log and "CRITICAL" not in log, log


def test_a_suspended_idle_worker_is_killed_on_stop(tmp_path):
    proc, client = _start(tmp_path)
    try:
        os.kill(_worker_pid(proc.pid), signal.SIGSTOP)
        proc.send_signal(signal.SIGTERM)
        assert proc.wait(HUNG_S + 20) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
    assert "was not holding the arm: killing it" in (tmp_path / "daemon.log").read_text()


def test_a_silent_holding_worker_is_killed_only_when_forced(tmp_path):
    """A worker that holds the arm and stops reporting is never killed on a stop request: only a
    second (forcing) request kills it."""
    proc, client = _start(tmp_path)
    pid = None
    try:
        client.run("default", speed=0.5)
        deadline = time.monotonic() + 30
        while client.status().get("phase") != "playing":
            assert time.monotonic() < deadline
            time.sleep(0.2)
        pid = _worker_pid(proc.pid)
        os.kill(pid, signal.SIGSTOP)       # hung while holding (its liveness reports stop)
        proc.send_signal(signal.SIGTERM)
        time.sleep(HUNG_S + 5)
        assert proc.poll() is None and os.path.exists(f"/proc/{pid}"), "a holding worker must not be killed"
        log = (tmp_path / "daemon.log").read_text()
        assert "not killing a worker that may hold the arm" in log, log
        proc.send_signal(signal.SIGTERM)   # the operator forces it
        assert proc.wait(20) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
        if pid is not None and os.path.exists(f"/proc/{pid}"):
            os.kill(pid, signal.SIGKILL)
    assert "did not exit after the forced stop: killing it" in (tmp_path / "daemon.log").read_text()


def test_overlapping_stations(tmp_path):
    """Two stations sharing a runtime dir each talk to their own worker; a second daemon for the
    same station refuses to start."""
    a, ca = _start(tmp_path, "a")
    b, cb = _start(tmp_path, "b")
    try:
        ca.run("default", speed=0.5)
        time.sleep(1.0)
        assert ca.status()["state"] == "running" and cb.status()["state"] == "idle"
        dup = _spawn(tmp_path, int(ca.url.rsplit(":", 1)[1]), "dup")
        assert dup.wait(30) == 1
        assert "another daemon for this station" in (tmp_path / "dup.log").read_text()
        assert ca.status()["state"] == "running"
        ca.stop()
    finally:
        for p in (a, b):
            p.send_signal(signal.SIGTERM)
        for p in (a, b):
            try:
                assert p.wait(60) == 0
            finally:
                if p.poll() is None:
                    p.kill()
