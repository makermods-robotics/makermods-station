"""HTTP page and signalling, and the single viewer slot."""

from __future__ import annotations

import json
import logging
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .auth import is_authorized
from .bitrate import per_camera_limit
from .capture import Camera
from .devices import ExposureGuard
from .sdp import OfferError, parse_offer
from .session import ViewerSession

log = logging.getLogger(__name__)

PAGE = Path(__file__).with_name("page.html")
MAX_BODY = 256 * 1024


class Sender:
    def __init__(self, options):
        self._options = options
        self._bitrate = min(options.bitrate, per_camera_limit(options.max_total, len(options.cameras)))
        self._exposure = ExposureGuard() if options.full_rate else None
        self._session: ViewerSession | None = None
        self._session_lock = threading.Lock()
        count = len(options.cameras)
        self._cameras = [Camera(spec, index / count, self._bitrate, self._exposure, self._deliver)
                         for index, spec in enumerate(options.cameras)]

    def start(self) -> None:
        for camera in self._cameras:
            camera.start()

    def stop(self) -> None:
        # Before the teardown, which can hang inside a driver.
        if self._exposure is not None:
            self._exposure.restore()
        for camera in self._cameras:
            camera.stop()
        with self._session_lock:
            if self._session is not None:
                self._session.close()
                self._session = None
        for camera in self._cameras:
            if not camera.join(4):
                log.error("camera %s did not stop in time", camera.name)

    def connect(self, sdp: str, immediate: bool) -> dict:
        offer = parse_offer(sdp)
        if len(offer.mids) != len(self._cameras):
            raise OfferError(f"offer needs {len(self._cameras)} video sections")
        options = self._options
        with self._session_lock:
            if self._session is not None:
                self._session.close()
                self._session = None
            self._session = ViewerSession(offer, self._cameras, options.bind, options.media_port, self._bitrate,
                                          min(options.min_bitrate, self._bitrate), options.max_total, immediate)
            return {"session": self._session.id, "sdp": self._session.answer}

    def drop_silent_viewer(self) -> None:
        with self._session_lock:
            if self._session is not None and not self._session.active:
                self._session.close()
                self._session = None

    def state(self) -> dict:
        session = self._session
        cpu = os.times()
        return {"cameras": [camera.stats() for camera in self._cameras],
                "session": session.stats() if session is not None else None,
                "process_cpu_seconds": cpu.user + cpu.system, "load": os.getloadavg(),
                "monotonic": time.monotonic()}

    def _deliver(self, camera: Camera, frame: bytes, captured_at: int, keyframe: bool) -> None:
        session = self._session
        if session is not None:
            session.send(camera, frame, captured_at, keyframe)


def make_server(sender: Sender, host: str, port: int, token: str) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True
        timeout = 30

        def do_GET(self):
            if self.path == "/":
                self._reply(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif not self._authorized():
                return
            elif self.path == "/api/clock":
                self._json(200, {"monotonic_ms": time.monotonic_ns() / 1e6})
            elif self.path == "/api/state":
                self._json(200, sender.state())
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            # An unread body would be parsed as the next request on a kept-alive connection.
            self.close_connection = True
            if not self._authorized():
                return
            if self.path != "/api/offer":
                self._json(404, {"error": "not found"})
                return
            try:
                size = int(self.headers.get("Content-Length", ""))
                if not 0 < size <= MAX_BODY:
                    raise ValueError("bad body size")
                body = json.loads(self.rfile.read(size))
                if not isinstance(body, dict) or not isinstance(body.get("sdp"), str):
                    raise ValueError("body needs an sdp string")
                self._json(200, sender.connect(body["sdp"], body.get("immediate") is True))
            except ValueError as error:
                self._json(400, {"error": str(error)})
            except Exception:
                log.exception("offer failed")
                self._json(500, {"error": "could not start the session"})

        def _authorized(self) -> bool:
            if is_authorized(self.headers.get("Authorization"), token):
                return True
            self._json(401, {"error": "missing or wrong token"})
            return False

        def _json(self, status: int, value: dict) -> None:
            self._reply(status, json.dumps(value).encode(), "application/json")

        def _reply(self, status: int, body: bytes, content_type: str) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args):
            pass

    class Server(ThreadingHTTPServer):
        daemon_threads = True

    return Server((host, port), Handler)
