import json
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

from makermods_station.client import StationClient


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _config(tmp_path, port, name, backend="mock"):
    cfg = tmp_path / f"{name}.yaml"
    cfg.write_text(f"station: {{port: {port}, data_dir: data-{name}, runtime_dir: run}}\nrobot: {{backend: {backend}}}\n")
    return cfg


def _spawn(tmp_path, port, name="daemon", module="makermods_station.daemon"):
    log = open(tmp_path / f"{name}.log", "w")
    return subprocess.Popen([sys.executable, "-m", module, "--config", str(_config(tmp_path, port, name))],
                            stdout=log, stderr=subprocess.STDOUT)


def _start(tmp_path, name="daemon"):
    port = _free_port()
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


def _worker_pid(tmp_path) -> int:
    return next(json.loads(p.read_text())["pid"] for p in (tmp_path / "run").glob("worker-*.json"))


def _wait_playing(client):
    deadline = time.monotonic() + 30
    while client.status().get("phase") != "playing":
        assert time.monotonic() < deadline
        time.sleep(0.2)


def test_sigterm_during_a_run_returns_to_rest_before_exit(tmp_path):
    proc, client = _start(tmp_path)
    try:
        run_id = client.run("default", speed=0.5)["run_id"]
        _wait_playing(client)
        proc.send_signal(signal.SIGTERM)
        assert proc.wait(60) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
    summary = json.loads((tmp_path / "data-daemon" / "runs" / f"{run_id}.json").read_text())
    assert summary["stop_reason"] == "shutdown" and summary["result"] == "rest"
    assert not list((tmp_path / "run").glob("worker-*.json"))   # the identity goes with the worker


def test_the_launcher_never_kills_a_worker(tmp_path):
    """A worker that stops responding during a run: repeated stop requests only wait for it."""
    proc, client = _start(tmp_path)
    pid = _worker_pid(tmp_path)
    try:
        client.run("default", speed=0.5)
        _wait_playing(client)
        os.kill(pid, signal.SIGSTOP)
        for _ in range(3):
            proc.send_signal(signal.SIGINT)
            time.sleep(1.0)
        assert proc.poll() is None and Path(f"/proc/{pid}").exists()
        assert "never killed from here" in (tmp_path / "daemon.log").read_text()
        os.kill(pid, signal.SIGCONT)     # it resumes after a 3 s freeze: its motors faulted, so it holds
        deadline = time.monotonic() + 30
        while client.status().get("state") != "recovery":
            assert time.monotonic() < deadline and proc.poll() is None
            time.sleep(0.2)
        client.release()                 # the operator, through the API that stays up meanwhile
        assert proc.wait(60) == 0
    finally:
        if Path(f"/proc/{pid}").exists():
            os.kill(pid, signal.SIGCONT)
        if proc.poll() is None:
            proc.kill()


def test_the_launcher_refuses_hardware(tmp_path):
    cfg = _config(tmp_path, _free_port(), "hw", backend="gs_usb")
    out = subprocess.run([sys.executable, "-m", "makermods_station.daemon", "--config", str(cfg)],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 2 and "simulated motors only" in out.stderr
    assert not (tmp_path / "run").exists()


def test_overlapping_stations(tmp_path):
    """Two stations sharing a runtime dir each talk to their own worker; a second worker for the
    same station refuses to start."""
    a, ca = _start(tmp_path, "a")
    b, cb = _start(tmp_path, "b")
    try:
        ca.run("default", speed=0.5)
        time.sleep(1.0)
        assert ca.status()["state"] == "running" and cb.status()["state"] == "idle"
        dup = _spawn(tmp_path, int(ca.url.rsplit(":", 1)[1]), "dup", module="makermods_station.worker")
        assert dup.wait(30) == 3
        assert "another worker for this station" in (tmp_path / "dup.log").read_text()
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
