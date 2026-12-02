import json
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from makermods_station.client import StationError
from makermods_station.teleop.cockpit import ArmSpec
from makermods_station.teleop.dashboard import arm_spec, make_dashboard


class FakeSite:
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
