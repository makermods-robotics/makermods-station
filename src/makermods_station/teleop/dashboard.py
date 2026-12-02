"""`mm teleop dashboard`: the cameras, the arms' live readings and, with leader arms, the controls, on one page.

Served on this computer only. It adds the tokens to the requests it passes on, so the page needs none; the video
itself goes straight from the site to the browser.
"""

from __future__ import annotations

import copy
import json
import logging
import math
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional

from ..client import StationClient, StationError
from .cockpit import ArmSpec, Cockpit

log = logging.getLogger("makermods_station.teleop.dashboard")

PAGE = Path(__file__).parent.parent / "media" / "page.html"
POLL_S = 0.2
POLL_TIMEOUT_S = 1.0       # a request on a dead connection must not freeze the page for longer than this
MAX_BODY = 256 * 1024
MAX_PAGE_LOG = 2000
CONTROL_PATHS = {"/control/start", "/control/stop", "/control/torque", "/control/park"}
CAMERA_PATHS = {("GET", "/api/clock"), ("GET", "/api/state"), ("POST", "/api/offer")}


class ArmFeed:
    """The newest reading of the site host, polled so an operator session is never taken. An arm with a leader takes
    its joints and torque from the operator's UDP stream instead (see ``joined``)."""

    def __init__(self, client: StationClient, joints: bool = True):
        self.client = copy.copy(client)
        self.client.timeout = POLL_TIMEOUT_S
        self.joints = joints
        self.latest = {"status": None, "state": None}
        self.times = {"status": 0.0, "state": 0.0}
        self.errors: dict[str, Optional[str]] = {"status": None, "state": None}
        self.done = threading.Event()
        for key in self.latest if joints else ("status",):
            threading.Thread(target=self._poll, args=(key,), daemon=True, name=f"arm-{key}").start()

    def _poll(self, key: str) -> None:
        while not self.done.is_set():
            try:
                self.latest[key], self.times[key], self.errors[key] = getattr(self.client, key)(), time.monotonic(), None
            except StationError as e:
                self.errors[key] = e.message
            self.done.wait(POLL_S)

    def joined(self, op) -> Optional[dict]:
        """This arm as the operator's newest UDP packet shows it; None without one."""
        s, arrived = (None, None) if op is None else (op.latest, op._arrived)
        if s is None or arrived is None:
            return None
        finite = lambda xs: [x if math.isfinite(x) else None for x in xs]   # noqa: E731
        status = {**(self.latest["status"] or {}), "torque": "off" if s.phase == "disarmed" else "on"}
        return {"status": status, "error": self.errors["status"], "age_ms": round((time.monotonic() - arrived) * 1e3),
                "state": {"joints": op.joints, "q": finite(s.q), "dq": finite(s.dq), "tau": finite(s.tau), "temp": finite(s.temp)}}

    def snapshot(self) -> dict:
        if not self.joints:
            return {"status": self.latest["status"], "state": None, "age_ms": None, "error": self.errors["status"]}
        age = time.monotonic() - min(self.times.values())
        return {**self.latest, "age_ms": round(age * 1e3) if all(self.times.values()) else None, "error": self.errors["status"] or self.errors["state"]}


def make_dashboard(arms: list[ArmSpec], cameras: str, camera_token: str, port: int) -> ThreadingHTTPServer:
    feeds = {a.name: ArmFeed(a.client, joints=a.source is None) for a in arms}
    cockpit = Cockpit(arms)
    drivers = {d.spec.name: d for d in cockpit.drivers}

    def arm(name: str, feed: ArmFeed) -> dict:
        driver = drivers.get(name)
        return {"name": name, **((feed.joined(driver.op) if driver else None) or feed.snapshot())}

    def snapshot() -> bytes:
        return json.dumps({"arms": [arm(n, f) for n, f in feeds.items()],
                           "control": cockpit.snapshot()}).encode()

    class Handler(BaseHTTPRequestHandler):
        timeout = 30

        def log_message(self, *args):
            pass

        def _reply(self, status: int, body: bytes, kind: str = "application/json") -> None:
            self.send_response(status)
            for name, value in (("Content-Type", kind), ("Content-Length", str(len(body))), ("Cache-Control", "no-store"),
                                ("X-Frame-Options", "DENY")):
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(body)

        def _error(self, status: int, message: str) -> None:
            self._reply(status, json.dumps({"error": message}).encode())

        def _handle(self, method: str) -> None:
            port = self.server.server_port
            # A website that points its own name at 127.0.0.1 must not reach the cameras.
            if self.headers.get("Host") not in (f"127.0.0.1:{port}", f"localhost:{port}"):
                return self._error(403, "open this page at 127.0.0.1")
            # Only a same-origin page can send this header without a CORS preflight, which is never granted.
            if self.path != "/" and "Authorization" not in self.headers:
                return self._error(403, "not from the dashboard page")
            if (method, self.path) == ("GET", "/"):
                return self._reply(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            if (method, self.path) == ("GET", "/arm"):
                cockpit.seen(self.headers.get("X-Page", ""))
                return self._reply(200, snapshot())
            if method == "POST" and self.path in CONTROL_PATHS:
                return self._control()
            if (method, self.path) == ("POST", "/log"):
                size = int(self.headers.get("Content-Length") or 0)
                log.info("page %s", json.dumps(self.rfile.read(min(max(size, 0), MAX_PAGE_LOG)).decode(errors="replace")))
                return self._reply(200, b"{}")
            if (method, self.path) not in CAMERA_PATHS:
                return self._error(404, "not found")
            size = int(self.headers.get("Content-Length") or 0)
            if not 0 <= size <= MAX_BODY:
                return self._error(413, "body too large")
            request = urllib.request.Request(cameras + self.path, data=self.rfile.read(size) if method == "POST" else None,
                                             method=method, headers={"Authorization": f"Bearer {camera_token}",
                                                                     "Content-Type": "application/json"})
            try:
                with urllib.request.urlopen(request, timeout=8) as response:
                    self._reply(response.status, response.read())
            except urllib.error.HTTPError as e:
                self._reply(e.code, e.read())
            except OSError as e:
                self._error(502, f"camera sender unreachable: {e}")

        def _control(self) -> None:
            try:
                size = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(min(size, 4096)) or b"{}")
                page, number, clear = str(body.get("page", "")), int(body.get("number", 0)), body.get("clear") is True
            except (ValueError, AttributeError, TypeError):
                return self._error(400, "bad request")
            if self.path == "/control/start":
                cockpit.start(page, number)
            elif self.path == "/control/stop":
                cockpit.stop(str(body.get("reason") or "stopped"), page, number)
            else:
                action = cockpit.torque_on if self.path == "/control/torque" else cockpit.park
                threading.Thread(target=action, args=(clear,), daemon=True).start()
            self._reply(200, snapshot())

        def do_GET(self):
            self._handle("GET")

        def do_POST(self):
            self._handle("POST")

    class Server(ThreadingHTTPServer):
        daemon_threads = True

        def server_close(self):
            cockpit.close()
            for feed in feeds.values():
                feed.done.set()
            super().server_close()

    server = Server(("127.0.0.1", port), Handler)
    server.cockpit = cockpit
    return server


def arm_spec(text: str, token: Optional[str]) -> ArmSpec:
    """NAME=HOST[:PORT][,star:SERIAL_PORT]"""
    name, _, rest = text.partition("=")
    host, _, leader = rest.partition(",")
    kind, _, port = leader.partition(":")
    if not name or not host or (leader and (kind != "star" or not port)):
        raise ValueError(f"--arm expects NAME=HOST[:PORT][,star:SERIAL_PORT], not {text!r}")

    def star(joints):
        from .operator import StarSource
        return StarSource(port, joints)

    return ArmSpec(name, StationClient(host, token, timeout=120.0), star if leader else None)


def command(client: StationClient, a) -> int:
    if not a.cameras or not a.camera_token_file:
        print("mm: the dashboard needs --cameras URL and --camera-token-file FILE")
        return 2
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        arms = [arm_spec(x, client.token) for x in a.arm or [f"arm={client.url}" + (f",{a.leader}" if a.leader else "")]]
    except ValueError as e:
        print(f"mm: {e}")
        return 2
    server = make_dashboard(arms, a.cameras.rstrip("/"), Path(a.camera_token_file).read_text().strip(), a.port)
    print(f"http://127.0.0.1:{server.server_port}/  (Ctrl-C closes the page: arms with torque on keep holding)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0
