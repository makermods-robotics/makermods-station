"""`mm teleop dashboard`: the camera page plus the arm's live readings, served on this computer only.

Read-only toward the arm. It adds the tokens to the requests it passes on, so the page needs none; the video
itself goes straight from the site to the browser.
"""

from __future__ import annotations

import json
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional

from ..client import StationClient, StationError

PAGE = Path(__file__).parent.parent / "media" / "page.html"
POLL_S = 0.05
MAX_BODY = 256 * 1024
CAMERA_PATHS = {("GET", "/api/clock"), ("GET", "/api/state"), ("POST", "/api/offer")}


class ArmFeed:
    """The newest reading of the site host, polled so an operator session is never taken."""

    def __init__(self, client: StationClient):
        self.client = client
        self.latest = {"status": None, "state": None}
        self.times = {"status": 0.0, "state": 0.0}
        self.error: Optional[str] = None
        self.done = threading.Event()
        for key in self.latest:
            threading.Thread(target=self._poll, args=(key,), daemon=True, name=f"arm-{key}").start()

    def _poll(self, key: str) -> None:
        while not self.done.is_set():
            try:
                self.latest[key], self.times[key], self.error = getattr(self.client, key)(), time.monotonic(), None
            except StationError as e:
                self.error = e.message
            self.done.wait(POLL_S)

    def snapshot(self) -> dict:
        age = time.monotonic() - min(self.times.values())
        return {**self.latest, "age_ms": round(age * 1e3) if all(self.times.values()) else None, "error": self.error}


def make_dashboard(client: StationClient, cameras: str, camera_token: str, port: int) -> ThreadingHTTPServer:
    feed = ArmFeed(client)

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
                return self._reply(200, json.dumps(feed.snapshot()).encode())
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

        def do_GET(self):
            self._handle("GET")

        def do_POST(self):
            self._handle("POST")

    class Server(ThreadingHTTPServer):
        daemon_threads = True

        def server_close(self):
            feed.done.set()
            super().server_close()

    return Server(("127.0.0.1", port), Handler)


def command(client: StationClient, a) -> int:
    if not a.cameras or not a.camera_token_file:
        print("mm: the dashboard needs --cameras URL and --camera-token-file FILE")
        return 2
    server = make_dashboard(client, a.cameras.rstrip("/"), Path(a.camera_token_file).read_text().strip(), a.port)
    print(f"http://127.0.0.1:{server.server_port}/  (Ctrl-C stops the page; the arm is not affected)", flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
    return 0
