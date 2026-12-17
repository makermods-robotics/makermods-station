import json
import socket
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from makermods_station.client import StationClient, StationError
from makermods_station.teleop.cockpit import ArmSpec, arm_spec, arm_specs
from makermods_station.teleop.dashboard import POLL_TIMEOUT_S, ArmFeed, make_dashboard


class FakeSite:
    timeout = 15.0

    def __copy__(self):
        return self

    down = False

    def status(self):
        if self.down:
            raise StationError(0, "gone")
        return {"torque": "off"}

    def state(self):
        return {"joints": ["a"], "q": [0.5]}


@pytest.fixture
def dashboard():
    seen = []

    class Cameras(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            seen.append((self.path, self.headers.get("Authorization")))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"cameras": []}')

    cameras = ThreadingHTTPServer(("127.0.0.1", 0), Cameras)
    site = FakeSite()
    server = make_dashboard([ArmSpec("left", site, None)], f"http://127.0.0.1:{cameras.server_port}", "camera-secret", 0)
    for s in (cameras, server):
        threading.Thread(target=s.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{server.server_port}", seen, site
    for s in (cameras, server):
        s.shutdown()
        s.server_close()


def get(url, **headers):
    with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=5) as r:
        return r.read()


def status_of(url, **headers):
    with pytest.raises(urllib.error.HTTPError) as e:
        get(url, **headers)
    return e.value.code


def test_the_page_carries_no_token_and_the_proxy_adds_it(dashboard):
    url, seen, _ = dashboard
    assert b"camera-secret" not in get(url + "/")
    assert json.loads(get(url + "/api/state", Authorization="Bearer ")) == {"cameras": []}
    assert seen == [("/api/state", "Bearer camera-secret")]


def test_other_sites_and_unknown_paths_are_refused(dashboard):
    url, seen, _ = dashboard
    assert status_of(url + "/", Host="evil.example") == 403
    assert status_of(url + "/api/state") == 403
    assert status_of(url + "/arm") == 403
    assert status_of(url + "/v1/stop", Authorization="x") == 404
    assert seen == []


def test_arm_readings_show_their_age_when_the_site_goes_away(dashboard):
    url, _, site = dashboard
    time.sleep(0.3)
    fresh = json.loads(get(url + "/arm", Authorization="x"))["arms"][0]
    assert fresh["state"]["q"] == [0.5] and fresh["age_ms"] < 300
    site.down = True
    time.sleep(0.6)
    old = json.loads(get(url + "/arm", Authorization="x"))["arms"][0]
    assert old["age_ms"] > 400 and old["error"] == "gone"


def test_without_a_leader_the_page_has_no_controls(dashboard):
    url, _, _ = dashboard
    assert json.loads(get(url + "/arm", Authorization="x"))["control"]["available"] is False


def test_arm_arguments():
    assert arm_spec("left=h:8700,star:/dev/x", "t").source is not None
    assert arm_spec("left=h", "t").source is None
    for bad in ("left", "=h", "left=h,foo:/dev/x", "left=h,star:"):
        with pytest.raises(ValueError):
            arm_spec(bad, "t")
    assert [s.name for s in arm_specs(["left=h,quest3s:left", "right=i,quest3s:right"], "t")] == ["left", "right"]
    for second in ("right=i,quest3s:left", "left=i,quest3s:right"):
        with pytest.raises(ValueError, match="two arms have the same"):
            arm_specs(["left=h,quest3s:left", second], "t")


def test_a_dead_connection_does_not_freeze_the_readings():
    listener, stalled, held = socket.create_server(("127.0.0.1", 0)), threading.Event(), []

    def serve():
        while True:
            try:
                c, _ = listener.accept()
            except OSError:
                return
            if stalled.is_set():
                held.append(c)
                continue
            c.recv(4096)
            c.sendall(b"HTTP/1.0 200 OK\r\nContent-Length: 2\r\n\r\n{}")
            c.close()

    threading.Thread(target=serve, daemon=True).start()
    feed = ArmFeed(StationClient(f"127.0.0.1:{listener.getsockname()[1]}", "t", timeout=120.0))
    try:
        time.sleep(0.6)
        stalled.set()
        time.sleep(0.6)
        assert held
        stalled.clear()
        time.sleep(POLL_TIMEOUT_S + 1.0)
        assert feed.snapshot()["age_ms"] < 800
    finally:
        feed.done.set()
        listener.close()


def test_the_page_can_write_to_the_log_but_not_break_it(dashboard, caplog):
    url, _, _ = dashboard
    caplog.set_level("INFO")
    body = b"x" * 5000 + b"\nforged line"
    request = urllib.request.Request(url + "/log", data=body, headers={"Authorization": "x"})
    with urllib.request.urlopen(request, timeout=5) as r:
        assert r.status == 200
    lines = [r.getMessage() for r in caplog.records if r.getMessage().startswith("page ")]
    assert len(lines) == 1 and "\n" not in lines[0] and len(lines[0]) < 2100
