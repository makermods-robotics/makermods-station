"""StationClient: a small synchronous client for the station API (standard library + websockets).

    from makermods_station.client import StationClient
    st = StationClient("makermods-desktop.local")
    st.status()["state"]
    st.run("default", loops=3, speed=0.5)
    for msg in st.stream(rate=30):
        if msg["type"] == "joints":
            print(msg["q"])
"""

from __future__ import annotations

import http.client
import json
import os
import urllib.error
import uuid
import urllib.parse
import urllib.request
from typing import Any, Iterator, Optional

DEFAULT_PORT = 8700


class StationError(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(f"{status}: {message}" if status else message)
        self.status = status
        self.message = message
        self.request_id: Optional[str] = None   # set on a start command whose outcome is unknown


def base_url(host: Optional[str] = None) -> str:
    """``host``, ``$MM_HOST`` or localhost, as an http(s) URL with the default port when none is given."""
    host = host or os.environ.get("MM_HOST") or "localhost"
    if "://" not in host:
        host = "http://" + host
    u = urllib.parse.urlsplit(host)
    netloc = u.netloc if u.port else f"{u.hostname}:{DEFAULT_PORT}"
    return urllib.parse.urlunsplit((u.scheme, netloc, u.path.rstrip("/"), "", ""))


class StationClient:
    _open = staticmethod(urllib.request.urlopen)

    def __init__(self, host: Optional[str] = None, token: Optional[str] = None, timeout: float = 15.0):
        self.url = base_url(host)
        self.token = token if token is not None else os.environ.get("MM_TOKEN")
        self.timeout = timeout

    # ── plumbing ──
    def _request(self, method: str, path: str, body: Optional[dict] = None, raw: bool = False) -> Any:
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, method=method)
        if data is not None:
            req.add_header("Content-Type", "application/json")
        if self.token:
            req.add_header("Authorization", f"Bearer {self.token}")
        try:
            with self._open(req, timeout=self.timeout) as resp:
                payload = resp.read()
        except urllib.error.HTTPError as e:
            text = e.read().decode(errors="replace")
            try:
                detail = json.loads(text).get("detail", text)
            except (json.JSONDecodeError, AttributeError):
                detail = text
            raise StationError(e.code, detail if isinstance(detail, str) else json.dumps(detail)) from None
        except urllib.error.URLError as e:
            raise StationError(0, f"cannot reach {self.url}: {e.reason}") from None
        except (OSError, http.client.HTTPException) as e:   # timeouts, resets, an answer cut short
            raise StationError(0, f"cannot reach {self.url}: {e or type(e).__name__}") from None
        return payload if raw else json.loads(payload)

    def _get(self, path: str, raw: bool = False) -> Any:
        return self._request("GET", path, raw=raw)

    def _post(self, path: str, body: Optional[dict] = None) -> Any:
        return self._request("POST", path, body or {})

    # ── state ──
    def status(self) -> dict:
        return self._get("/v1/status")

    def state(self) -> dict:
        return self._get("/v1/state")

    def stream(self, rate: float = 30.0) -> Iterator[dict]:
        """Messages from the live WebSocket: ``joints`` at ``rate`` Hz, ``telemetry`` at 1 Hz,
        ``status`` on every change. Runs until the connection closes or the caller stops iterating."""
        from websockets.sync.client import connect

        u = urllib.parse.urlsplit(self.url)
        scheme = "wss" if u.scheme == "https" else "ws"
        query = urllib.parse.urlencode({"rate": rate})
        headers = {"Authorization": f"Bearer {self.token}"} if self.token else None
        with connect(f"{scheme}://{u.netloc}{u.path}/v1/stream?{query}", additional_headers=headers,
                     open_timeout=self.timeout, max_size=2 ** 20) as ws:
            for text in ws:
                yield json.loads(text)

    # ── runs ──
    def run(self, trajectory: str = "default", loops: Optional[int] = None, speed: float = 1.0,
            request_id: Optional[str] = None) -> dict:
        """Start a run. If the reply is lost (StationError with status 0, 503 or 504), its
        ``request_id`` tells, through request_outcome(), whether the run started."""
        rid = request_id or uuid.uuid4().hex
        try:
            return self._post("/v1/run", {"trajectory": trajectory, "loops": loops, "speed": speed,
                                          "request_id": rid})
        except StationError as e:
            if e.status in (0, 503, 504):
                e.request_id = rid
            raise

    def request_outcome(self, request_id: str) -> dict:
        """What became of a start command: ``{"ok": true, "data": ...}`` or ``{"ok": false, "code", "error"}``."""
        return self._get(f"/v1/requests/{urllib.parse.quote(request_id)}")

    def ticket(self) -> dict:
        """A short-lived ``?ticket=`` credential for stream, MJPEG and snapshot URLs (browsers)."""
        return self._post("/v1/tickets")

    def stop(self) -> dict:
        return self._post("/v1/stop")

    def release(self) -> dict:
        """Torque off where the arm is, after a return to rest that could not be verified. It drops."""
        return self._post("/v1/release", {"confirm": True})

    def connect(self, clear_faults: bool = False) -> dict:
        return self._post("/v1/connect", {"clear_faults": clear_faults})

    def clear_faults(self) -> dict:
        return self._post("/v1/faults/clear")

    def runs(self) -> list:
        return self._get("/v1/runs")

    def run_summary(self, run_id: str) -> dict:
        return self._get(f"/v1/runs/{urllib.parse.quote(run_id)}")

    def run_csv(self, run_id: str) -> bytes:
        return self._get(f"/v1/runs/{urllib.parse.quote(run_id)}.csv", raw=True)

    # ── recording and trajectories ──
    def record_start(self, name: str, overwrite: bool = False) -> dict:
        return self._post("/v1/record/start", {"name": name, "overwrite": overwrite})

    def record_stop(self) -> dict:
        return self._post("/v1/record/stop")

    def trajectories(self) -> list:
        return self._get("/v1/trajectories")

    def trajectory(self, name: str) -> dict:
        return self._get(f"/v1/trajectories/{urllib.parse.quote(name)}")

    def delete_trajectory(self, name: str) -> dict:
        return self._request("DELETE", f"/v1/trajectories/{urllib.parse.quote(name)}")

    # ── cameras and model ──
    def cameras(self) -> list:
        return self._get("/v1/cameras")

    def snapshot(self, camera: str) -> bytes:
        return self._get(f"/v1/cameras/{urllib.parse.quote(camera)}/snapshot.jpg", raw=True)

    def urdf(self) -> str:
        return self._get("/v1/robot/urdf", raw=True).decode()
