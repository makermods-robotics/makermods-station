"""The robot computer's front door: one address for pairing, every arm and the cameras.

An operator computer pairs once with a one-time code and gets a token of its own, which the robot can list and
revoke. Requests under ``/arms/<name>/`` go on to that arm's ``mm-teleop-host`` and those under ``/cameras/`` to the
camera sender, each with a token that never leaves this computer. Commands and encoder readings do not pass through
here: they travel by UDP between the operator and the arm's host, keyed by the session this door opened.
"""

from __future__ import annotations

import http.client
import json
import logging
import re
import socket
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .. import __version__
from . import service
from .state import RobotConfig, RobotStore

log = logging.getLogger("makermods_station.remote.door")

WELL_KNOWN = "/.well-known/makermods/robot"
SERVICE = "makermods-teleop"
ARM_BODY, CAMERA_BODY = 4096, 256 * 1024
ARM_TIMEOUT_S = 130.0        # a park waits for the arm to reach rest
CAMERA_TIMEOUT_S = 10.0
MAX_CONNECTIONS = 64
READ_S = 30.0                # a request, or the wait for the next one, may take this long to arrive
SESSIONS = "/v1/teleop/sessions"
LENGTH = re.compile(r"[0-9]{1,9}")
REVOKED = "this computer is not paired with the robot, or was revoked: pair again with `mm pair`"


class Refused(Exception):
    def __init__(self, status: int, detail: str):
        super().__init__(detail)
        self.status = status


class Door:
    def __init__(self, config: RobotConfig, store: RobotStore):
        self.config, self.store = config, store
        self.id = store.robot_id()
        self.local_token = store.local_token()

    def identity(self) -> dict:
        return {"service": SERVICE, "id": self.id, "name": self.config.name, "version": __version__}

    def describe(self, client: dict) -> dict:
        c = self.config
        return {**self.identity(), "client": client["name"], "allow_motion": c.allow_motion,
                "arms": [{"name": a.name, "hand": a.hand} for a in c.arms], "cameras": list(c.cameras),
                "limits": {"max_velocity": c.max_velocity, "max_acceleration": c.max_acceleration}}

    def pair(self, body, address: str) -> dict:
        code, name = (body.get("code"), body.get("name")) if isinstance(body, dict) else (None, None)
        if not isinstance(code, str) or not isinstance(name, str) or not name.strip():
            raise Refused(422, "pairing needs a code and this computer's name")
        token = self.store.redeem(code, name.strip(), address)
        if token is None:
            raise Refused(403, "that code is not open: run `mm host pair` on the robot computer for a new one")
        log.warning("paired with %s (%s)", name.strip()[:64], address)
        return {**self.identity(), "token": token}

    def unpair(self, client: dict) -> dict:
        self.store.revoke(client["id"])
        ended, failed = service.end_sessions(self.config, self.store, {client["id"]})
        log.warning("%s unpaired itself%s", client["name"], "".join(f"; {line}" for line in ended + failed))
        return {"unpaired": client["name"], "not_ended": failed}

    def route(self, path: str) -> tuple[str, int, str, int, float]:
        """Where a request goes on to: the arm it is for (or ""), the port and path there, the largest body it may
        carry and how long it may take."""
        c = self.config
        kind, _, rest = path.lstrip("/").partition("/")
        if kind == "arms":
            name, _, rest = rest.partition("/")
            if rest.startswith("v1/") and name in [a.name for a in c.arms]:
                return name, c.arm(name).port, f"/{rest}", ARM_BODY, ARM_TIMEOUT_S
        elif kind == "cameras" and rest.startswith("api/") and c.cameras:
            return "", c.camera_port, f"/{rest}", CAMERA_BODY, CAMERA_TIMEOUT_S
        raise Refused(404, "not found")

    def forward(self, client: dict, method: str, path: str, body: bytes) -> tuple[int, bytes]:
        arm, port, onward, _, timeout = self.route(path)
        try:
            status, answer = service.local_request(self.config.address, port, method, onward, body, self.local_token,
                                                   timeout)
        except (OSError, http.client.HTTPException) as e:
            raise Refused(502, f"its program on the robot computer is not answering ({e or type(e).__name__}): "
                               "see `mm host status` there") from None
        if (method, onward, status) == ("POST", SESSIONS, 200):
            try:
                self.store.remember_session(client, arm, json.loads(answer)["session"])
            except (ValueError, KeyError, TypeError):
                log.error("a session was opened on %s that revoking %s will not end", arm, client["name"])
            if not self.store.is_paired(client["id"]):
                # Revoked while its session was being opened. Whichever of the two looked last ends it: this
                # check comes after the session is remembered, and a revocation reads the sessions after the
                # client is removed.
                service.end_sessions(self.config, self.store, {client["id"]})
                raise Refused(401, REVOKED)
        elif method == "DELETE" and onward.startswith(f"{SESSIONS}/") and status == 200:
            self.store.forget_session(arm, onward.rpartition("/")[2])
        return status, answer


def make_server(door: Door) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True
        timeout = 30

        def log_message(self, *args):
            pass

        def _reply(self, status: int, body) -> None:
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            if self.close_connection:
                self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(data)

        def handle_one_request(self):
            # Every connection holds one of the slots, so a request has to arrive within READ_S however slowly
            # it is sent. The socket's own timeout only limits the pause between two of its bytes.
            self._late = threading.Timer(READ_S, self._drop)
            self._late.daemon = True
            self._late.start()
            try:
                super().handle_one_request()
            finally:
                self._late.cancel()

        def _drop(self):
            try:
                self.connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

        def _body(self, limit: int) -> bytes:
            """The request's body, read in full so that the connection can carry another request."""
            if self.headers.get("Transfer-Encoding") is not None:
                raise Refused(411, "send the body with a Content-Length")
            lengths = self.headers.get_all("Content-Length") or ["0"]
            if len(lengths) != 1 or not LENGTH.fullmatch(lengths[0].strip(" \t")):
                raise Refused(400, "bad Content-Length")
            size = int(lengths[0])
            if size > limit:
                raise Refused(413, "body too large")
            body = self.rfile.read(size)
            if len(body) != size:
                raise Refused(400, "the body ended early")
            self._late.cancel()
            return body

        def _client(self):
            scheme, _, token = self.headers.get("Authorization", "").partition(" ")
            return door.store.client_of(token.strip()) if scheme.lower() == "bearer" and token.strip() else None

        def _answer(self, method: str) -> tuple[int, object]:
            path = self.path.partition("?")[0]
            if (method, path) == ("GET", WELL_KNOWN):
                self._body(0)
                return 200, door.identity()
            if (method, path) == ("POST", "/v1/pair"):
                try:
                    body = json.loads(self._body(ARM_BODY) or b"{}")
                except ValueError:
                    raise Refused(422, "the body must be JSON") from None
                return 200, door.pair(body, self.client_address[0])
            if self._client() is None:
                raise Refused(401, REVOKED)
            own = {("GET", "/v1/robot"): door.describe, ("DELETE", "/v1/pair"): door.unpair}.get((method, path))
            body = self._body(0 if own else door.route(path)[3])
            client = self._client()         # again: it may have been revoked while its request was arriving
            if client is None:
                raise Refused(401, REVOKED)
            return (200, own(client)) if own else door.forward(client, method, path, body)

        def _handle(self, method: str) -> None:
            try:
                self._reply(*self._answer(method))
            except Refused as e:
                # What was refused may have left its body unread, which would be taken for the next request.
                self.close_connection = True
                self._reply(e.status, {"detail": str(e)})
            except Exception as e:
                log.exception("%s %s failed", method, self.path)
                self.close_connection = True
                self._reply(500, {"detail": f"{type(e).__name__}: {e}"})

        def do_GET(self):
            self._handle("GET")

        def do_POST(self):
            self._handle("POST")

        def do_DELETE(self):
            self._handle("DELETE")

    class Server(ThreadingHTTPServer):
        daemon_threads = True
        slots = threading.BoundedSemaphore(MAX_CONNECTIONS)

        def process_request(self, request, client_address):
            # Every connection takes a thread before it has shown a token: more than this many at once are dropped.
            if not self.slots.acquire(blocking=False):
                self.shutdown_request(request)
                return
            super().process_request(request, client_address)

        def process_request_thread(self, request, client_address):
            try:
                super().process_request_thread(request, client_address)
            finally:
                self.slots.release()

    return Server((door.config.address, door.config.port), Handler)
