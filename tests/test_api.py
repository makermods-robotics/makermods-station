import threading
import time

import pytest
from fastapi.testclient import TestClient

from makermods_station.api import create_app
from makermods_station.client import StationClient, StationError
from makermods_station.video import LINGER_S, TEST_JPEG
from makermods_station.worker import serve


@pytest.fixture
def stack(cfg, robot, store):
    stop = threading.Event()
    t = threading.Thread(target=serve, args=(cfg, robot, stop), daemon=True)
    t.start()
    with TestClient(create_app(cfg)) as client:
        deadline = time.monotonic() + 10
        while client.get("/v1/status").json().get("state") != "idle":
            assert time.monotonic() < deadline, client.get("/v1/status").json()
            time.sleep(0.05)
        yield client
    stop.set()
    t.join(timeout=20)


def wait_state(client, state, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        st = client.get("/v1/status").json()
        if st["state"] == state:
            return st
        time.sleep(0.05)
    raise AssertionError(st)


def test_status_state_and_conflicts(stack):
    st = stack.get("/v1/status").json()
    assert st["state"] == "idle" and st["robot"]["joints"][2] == "elbow_flex" and st["api"]["worker_connected"]
    joints = stack.get("/v1/state").json()["joints"]
    assert [j["name"] for j in joints][-1] == "gripper" and joints[0]["temp"] == 30.0
    assert stack.post("/v1/stop").status_code == 409
    assert stack.post("/v1/record/stop").status_code == 409
    assert stack.post("/v1/run", json={"trajectory": "missing"}).status_code == 404
    assert stack.post("/v1/run", json={"speed": -1}).status_code == 422
    r = stack.post("/v1/run", json={"trajectory": "short", "loops": None, "speed": 1.0})
    assert r.status_code == 200, r.text
    again = stack.post("/v1/run", json={"trajectory": "short"})
    assert again.status_code == 409 and "running" in again.json()["detail"]
    assert stack.post("/v1/record/start", json={"name": "x"}).status_code == 409
    assert stack.post("/v1/stop").status_code == 200
    st = wait_state(stack, "idle")
    assert st["last_run"]["result"] in ("rest", "not started")   # a stop during enable cancels it
    runs = stack.get("/v1/runs").json()
    assert runs[0]["id"] == r.json()["run_id"] and runs[0]["stop_reason"] == "stopped by request"
    csv = stack.get(f"/v1/runs/{runs[0]['id']}.csv")
    assert csv.status_code == 200 and csv.text.startswith("t,wall_time,loop_index")
    assert stack.get("/v1/runs/../../etc/passwd.csv").status_code == 404


def test_stream_rates_and_status_push(stack):
    with stack.websocket_connect("/v1/stream?rate=20") as ws:
        first = ws.receive_json()
        assert first["type"] == "status" and first["state"] == "idle"
        counts, t0 = {}, time.monotonic()
        while time.monotonic() - t0 < 2.0:
            m = ws.receive_json()
            counts[m["type"]] = counts.get(m["type"], 0) + 1
            if m["type"] == "joints":
                assert len(m["q"]) == 7 and len(m["tau"]) == 7
        assert 30 <= counts["joints"] <= 44
        assert 1 <= counts["telemetry"] <= 3
        stack.post("/v1/record/start", json={"name": "streamed"})
        for _ in range(200):
            m = ws.receive_json()
            if m["type"] == "status" and m["state"] == "recording":
                break
        else:
            raise AssertionError("no status push for recording")
        stack.post("/v1/record/stop")


def test_stream_rejects_bad_rate(stack):
    from starlette.websockets import WebSocketDisconnect
    with pytest.raises(WebSocketDisconnect):
        with stack.websocket_connect("/v1/stream?rate=500") as ws:
            ws.receive_json()


def test_trajectories(stack):
    names = [t["name"] for t in stack.get("/v1/trajectories").json()]
    assert names == ["default", "short"]
    assert stack.get("/v1/trajectories/default").json()["duration"] == pytest.approx(8.0)
    assert stack.delete("/v1/trajectories/default").status_code == 409
    assert stack.delete("/v1/trajectories/short").status_code == 200
    assert stack.get("/v1/trajectories/short").status_code == 404


def test_cameras(stack):
    cams = stack.get("/v1/cameras").json()
    assert cams[0]["id"] == "test" and cams[0]["active"] is False
    snap = stack.get("/v1/cameras/test/snapshot.jpg")
    assert snap.status_code == 200 and snap.content[:2] == b"\xff\xd8"
    assert stack.get("/v1/cameras/nope/snapshot.jpg").status_code == 404


@pytest.fixture
def live(cfg, robot, store):
    """Worker plus the API on a real uvicorn server (the test client cannot read endless responses)."""
    import uvicorn
    stop = threading.Event()
    wt = threading.Thread(target=serve, args=(cfg, robot, stop), daemon=True)
    wt.start()
    server = uvicorn.Server(uvicorn.Config(create_app(cfg), host="127.0.0.1", port=0, log_level="warning",
                                          ws="websockets-sansio"))
    st = threading.Thread(target=server.run, daemon=True)
    st.start()
    while not server.started:
        time.sleep(0.02)
    port = server.servers[0].sockets[0].getsockname()[1]
    client = StationClient(f"127.0.0.1:{port}")
    deadline = time.monotonic() + 10
    while client.status().get("state") != "idle":
        assert time.monotonic() < deadline
        time.sleep(0.05)
    yield client
    server.should_exit = True
    st.join(timeout=10)
    stop.set()
    wt.join(timeout=20)


def test_mjpeg_forwards_frames_and_stops_the_camera(live):
    import urllib.request
    with urllib.request.urlopen(live.url + "/v1/cameras/test/mjpeg", timeout=5) as r:
        assert r.headers["Content-Type"].startswith("multipart/x-mixed-replace")
        buf = b""
        while buf.count(b"--frame") < 4:
            buf += r.read1(65536)
        assert live.cameras()[0]["active"] is True
    assert TEST_JPEG in buf
    time.sleep(LINGER_S + 1.0)
    assert live.cameras()[0]["active"] is False


def test_client_round_trip(live):
    assert live.status()["state"] == "idle"
    assert live.snapshot("test")[:2] == b"\xff\xd8"
    msgs = []
    for m in live.stream(rate=50):
        msgs.append(m)
        if sum(x["type"] == "joints" for x in msgs) >= 10:
            break
    assert msgs[0]["type"] == "status"
    live.record_start("viaclient")
    with pytest.raises(StationError) as e:
        live.run("short")
    assert e.value.status == 409
    time.sleep(0.2)
    assert live.record_stop()["name"] == "viaclient"
    assert any(t["name"] == "viaclient" for t in live.trajectories())


def test_urdf_and_meshes(stack):
    urdf = stack.get("/v1/robot/urdf").text
    assert 'filename="meshes/' in urdf and "../" not in urdf
    name = urdf.split('filename="meshes/')[1].split('"')[0]
    mesh = stack.get(f"/v1/robot/meshes/{name}")
    assert mesh.status_code == 200 and len(mesh.content) > 1000
    assert stack.get("/v1/robot/meshes/..%2F..%2Fsecret").status_code == 404


def test_token_header_and_tickets(cfg, robot, store):
    cfg.token = "s3cret"
    auth = {"Authorization": "Bearer s3cret"}
    with TestClient(create_app(cfg)) as client:
        assert client.get("/v1/status").status_code == 401
        assert client.get("/v1/status", headers=auth).status_code == 200
        assert client.get("/v1/status?token=s3cret").status_code == 401           # never in a URL
        assert client.post("/v1/tickets").status_code == 401
        ticket = client.post("/v1/tickets", headers=auth).json()["ticket"]
        assert client.get(f"/v1/cameras/test/snapshot.jpg?ticket={ticket}").status_code == 200
        assert client.get(f"/v1/status?ticket={ticket}").status_code == 401        # streams and cameras only
        assert client.get("/v1/cameras/test/snapshot.jpg?ticket=forged").status_code == 401


def test_config_defaults_are_simulated_and_loopback(tmp_path):
    from makermods_station import config as config_mod
    c = config_mod.load(None)
    assert c.robot.backend == "mock" and c.host == "127.0.0.1" and c.token is None
    f = tmp_path / "s.yaml"
    f.write_text("station: {host: 0.0.0.0}\n")
    with pytest.raises(config_mod.ConfigError, match="token"):
        config_mod.load(f)
    (tmp_path / "tok").write_text("abc123\n")
    f.write_text("station: {host: 0.0.0.0, token_file: tok}\n")
    assert config_mod.load(f).token == "abc123"
    for bad in ("limits: {max_temp_c: 80}", "limits: {max_temp_c: .nan}", "limits: {temp_exempt: [gripper]}"):
        f.write_text(bad + "\n")
        with pytest.raises(config_mod.ConfigError):
            config_mod.load(f)


def test_start_commands_carry_a_request_id(stack, cfg):
    cfg.api_grace_s = 1.0   # the API's heartbeats keep a run longer than this going
    r = stack.post("/v1/run", json={"trajectory": "short", "loops": 3, "request_id": "mine-1"})
    assert r.status_code == 200 and r.json()["request_id"] == "mine-1"
    out = stack.get("/v1/requests/mine-1").json()
    assert out["ok"] and out["data"]["run_id"] == r.json()["run_id"]
    assert stack.get("/v1/requests/unknown").status_code == 404
    assert stack.post("/v1/run", json={"request_id": "bad id!"}).status_code == 422
    st = wait_state(stack, "idle", timeout=20)
    assert st["last_run"]["stop_reason"] == "completed 3 loops"


def test_api_loss_stops_a_run(cfg, robot, store):
    """A run whose API process stops heartbeating returns to rest after station.api_grace_s."""
    import json
    import socket
    cfg.api_grace_s = 1.0
    stop = threading.Event()
    t = threading.Thread(target=serve, args=(cfg, robot, stop), daemon=True)
    t.start()
    try:
        deadline = time.monotonic() + 10
        while not cfg.identity_path.exists():
            assert time.monotonic() < deadline
            time.sleep(0.05)
        sock = socket.socket(socket.AF_UNIX)
        sock.connect(str(cfg.socket_path))
        f = sock.makefile("rwb")

        def status():
            while True:
                m = json.loads(f.readline())
                if m.get("type") == "status":
                    return m

        ident = json.loads(cfg.identity_path.read_text())
        hello = {"id": 0, "cmd": "hello", "args": {k: ident[k] for k in ("instance", "robot", "profile", "backend")}}
        f.write(json.dumps(hello).encode() + b"\n")
        f.flush()
        while status()["state"] != "idle":
            assert time.monotonic() < deadline
        f.write(b'{"cmd": "heartbeat"}\n{"id": 1, "cmd": "run", "args": {"trajectory": "short"}}\n')
        f.flush()
        started = time.monotonic()
        seen_running = False
        while True:                       # no more heartbeats from here on
            st = status()
            seen_running |= st["state"] == "running"
            if st["state"] == "idle" and seen_running:
                break
            assert time.monotonic() - started < 20, st
        assert st["last_run"]["stop_reason"].startswith("the API process was silent")
        assert st["last_run"]["result"] == "rest" and time.monotonic() - started >= 1.0
        sock.close()
    finally:
        stop.set()
        t.join(timeout=20)


def test_offline_clears_the_cached_sample():
    from makermods_station.api import Feed

    async def scenario():
        feed = Feed()
        feed.push({"type": "sample", "seq": 1, "t": time.time(), "q": [0.0]})
        feed.push({"type": "status", "state": "idle", "robot": {"connected": True}})
        assert feed.current_sample() is not None
        feed.push({"type": "status", "state": "offline", "robot": {"connected": False}})
        return feed.current_sample()

    import asyncio
    assert asyncio.run(scenario()) is None


def test_an_expired_ticket_cannot_reopen_the_stream(cfg, robot, store, monkeypatch):
    from starlette.websockets import WebSocketDisconnect
    from makermods_station import api as api_mod
    monkeypatch.setattr(api_mod, "TICKET_TTL_S", 0.5)
    cfg.token = "s3cret"
    stop = threading.Event()
    t = threading.Thread(target=serve, args=(cfg, robot, stop), daemon=True)
    t.start()
    try:
        with TestClient(create_app(cfg)) as client:
            ticket = client.post("/v1/tickets", headers={"Authorization": "Bearer s3cret"}).json()["ticket"]
            with client.websocket_connect(f"/v1/stream?ticket={ticket}") as ws:
                assert ws.receive_json()["type"] == "status"
            time.sleep(0.7)
            with pytest.raises(WebSocketDisconnect) as e:
                with client.websocket_connect(f"/v1/stream?ticket={ticket}") as ws:   # a reconnect
                    ws.receive_json()
            assert e.value.code == 4401
    finally:
        stop.set()
        t.join(timeout=20)


def test_a_mock_api_never_commands_a_hardware_worker(cfg, robot, store, monkeypatch):
    """The worker runs the hardware config; the API restarts with a config changed to simulated
    motors. It never uses that worker, and the worker refuses it even with the right instance."""
    import copy
    import json
    import socket
    from makermods_station.worker import Worker
    beats = []
    real = Worker.api_heartbeat
    monkeypatch.setattr(Worker, "api_heartbeat", lambda self: beats.append(1) or real(self))
    hw = copy.deepcopy(cfg)
    hw.robot.backend = "gs_usb"          # what the worker was started with (its motors simulated here)
    stop = threading.Event()
    t = threading.Thread(target=serve, args=(hw, robot, stop), daemon=True)
    t.start()
    try:
        deadline = time.monotonic() + 10
        while not cfg.identity_path.exists():
            assert time.monotonic() < deadline
            time.sleep(0.05)
        ident = json.loads(cfg.identity_path.read_text())
        assert ident["backend"] == "gs_usb" and ident["instance"]
        with TestClient(create_app(cfg)) as client:
            time.sleep(2.0)
            st = client.get("/v1/status").json()
            assert st["state"] == "unavailable" and st["api"]["worker_connected"] is False
            assert "another robot" in st["message"]
            r = client.post("/v1/run", json={"trajectory": "short"})
            assert r.status_code == 503
        sock = socket.socket(socket.AF_UNIX)
        sock.connect(ident["socket"])
        f = sock.makefile("rwb")
        forged = {"id": 0, "cmd": "hello", "args": {"instance": ident["instance"], "robot": "maker_arm",
                                                    "profile": ident["profile"], "backend": "mock"}}
        f.write(json.dumps(forged).encode() + b"\n" + b'{"cmd": "heartbeat"}\n{"id": 1, "cmd": "run", "args": {}}\n')
        f.flush()
        reply = json.loads(f.readline())
        assert reply["ok"] is False and reply["code"] == 403 and "backend" in reply["error"]
        assert f.readline() == b""       # dropped
        sock.close()
        assert beats == [] and not any(m.enabled for m in robot.sim.motors.values())
    finally:
        stop.set()
        t.join(timeout=20)


def test_an_empty_or_missing_identity_is_never_used(cfg, robot, store):
    from makermods_station import ipc
    with pytest.raises(ValueError):
        serve(cfg, robot, threading.Event(), instance="")
    cfg.identity_path.write_text('{"instance": "", "socket": "/nonexistent", "robot": "maker_arm", '
                                 '"profile": "maker_arm_pro", "backend": "mock"}')
    with pytest.raises(ValueError, match="instance"):
        ipc.read_identity(cfg.identity_path)
    with TestClient(create_app(cfg)) as client:
        time.sleep(1.5)
        st = client.get("/v1/status").json()
        assert st["state"] == "unavailable" and "without instance" in st["message"]


def test_an_api_that_cannot_bind_never_reaches_the_worker(cfg, robot, store, monkeypatch, tmp_path):
    """The HTTP port is bound before the API connects to the worker: an API that cannot serve
    never sends a heartbeat (which would keep a run alive)."""
    import socket
    import subprocess
    import sys
    from makermods_station.worker import Worker
    beats = []
    real = Worker.api_heartbeat
    monkeypatch.setattr(Worker, "api_heartbeat", lambda self: beats.append(1) or real(self))
    busy = socket.socket()
    busy.bind(("127.0.0.1", 0))
    busy.listen()
    port = cfg.port = busy.getsockname()[1]   # the worker's socket is named after the port
    stop = threading.Event()
    t = threading.Thread(target=serve, args=(cfg, robot, stop), daemon=True)
    t.start()
    try:
        deadline = time.monotonic() + 10
        while not cfg.identity_path.exists():
            assert time.monotonic() < deadline
            time.sleep(0.05)
        f = tmp_path / "api.yaml"
        f.write_text(f"station: {{port: {port}, data_dir: {cfg.data_dir}, runtime_dir: {cfg.run_dir}}}\n")
        out = subprocess.run([sys.executable, "-m", "makermods_station.api", "--config", str(f)],
                             capture_output=True, text=True, timeout=30)
        assert out.returncode != 0
        time.sleep(0.5)
        assert beats == [], out.stderr
    finally:
        busy.close()
        stop.set()
        t.join(timeout=20)


def test_dashboard_is_served(stack):
    page = stack.get("/")
    assert page.status_code == 200 and "text/html" in page.headers["content-type"]
    assert "/static/app.js" in page.text and "Start stress test" in page.text
    for name, kind in (("app.js", "javascript"), ("style.css", "css")):
        r = stack.get(f"/static/{name}")
        assert r.status_code == 200 and kind in r.headers["content-type"]
