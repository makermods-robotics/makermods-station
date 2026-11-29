"""HTTP + WebSocket API (FastAPI). Stateless toward the robot: every command goes to the arm
worker, every reading comes from it. Also serves the cameras, trajectories, run logs and URDF.

With a token, requests carry ``Authorization: Bearer <token>``. Where a browser cannot send headers
(a WebSocket, an ``<img>``), POST /v1/tickets gives a short-lived ``?ticket=`` for the stream,
MJPEG and snapshot URLs, so the token itself never goes into a URL."""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import hmac
import json
import logging
import os
import re
import secrets
import sys
import time
import uuid
from pathlib import Path
from typing import Optional

from fastapi import Depends, FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response, StreamingResponse
from pydantic import BaseModel, Field

from . import __version__
from . import config as config_mod
from .ipc import ENV_INSTANCE, AsyncClient, CommandError
from .robots import urdf_path
from .runlog import RUN_ID_RE, list_runs
from .trajectory import DEFAULT_NAME, TrajectoryError, TrajectoryStore, check_name
from .video import CameraHub

log = logging.getLogger("makermods_station.api")

MAX_STREAM_HZ = 100
TELEMETRY_PERIOD = 1.0
BOUNDARY = "frame"
START_TIMEOUT_S = 10.0     # how long a start command may wait for the worker
DEADLINE_MARGIN_S = 2.0    # the worker rejects a start this long before the API gives up on it
WORKER_SILENT_S = 2.5      # no push from the worker for this long: its data is not current
SAMPLE_STALE_S = 1.0       # a joint sample older than this is not served as current
TICKET_TTL_S = 60.0
REQUEST_ID = r"^[A-Za-z0-9_-]{1,64}$"


class RunBody(BaseModel):
    trajectory: str = DEFAULT_NAME
    loops: Optional[int] = Field(None, ge=1, description="null: loop until stopped")
    speed: float = Field(1.0, gt=0)
    request_id: Optional[str] = Field(None, pattern=REQUEST_ID,
                                      description="your id for this request; GET /v1/requests/{id} gives its outcome")


class RecordBody(BaseModel):
    name: str
    overwrite: bool = False
    request_id: Optional[str] = Field(None, pattern=REQUEST_ID)


class ReleaseBody(BaseModel):
    confirm: bool = False


class ConnectBody(BaseModel):
    clear_faults: bool = Field(False, description="also clear motor faults (they block connecting)")


class Feed:
    """Latest worker sample and status, with change notification for streams."""

    def __init__(self):
        self.sample: Optional[dict] = None
        self.status: Optional[dict] = None
        self.status_version = 0
        self.last_push = 0.0
        self._status_event = asyncio.Event()

    def clear(self) -> None:
        """The worker connection is gone: nothing cached is current any more."""
        self.sample = None
        self.push({"type": "status", "state": "unavailable", "torque": "unknown",
                   "message": "the arm worker is not running"})

    @property
    def silent_s(self) -> float:
        return time.monotonic() - self.last_push

    def current_sample(self) -> Optional[dict]:
        s = self.sample
        if s is None:
            return None
        if self.silent_s > WORKER_SILENT_S or time.time() - s["t"] > SAMPLE_STALE_S:
            self.sample = None   # stale once, never served again
            return None
        return s

    def push(self, msg: dict) -> None:
        self.last_push = time.monotonic()
        kind = msg.get("type")
        if kind == "sample":
            self.sample = msg
        elif kind == "status":
            if msg.get("state") == "offline" or not (msg.get("robot") or {}).get("connected", False):
                self.sample = None   # no reading is current without a connection
            old = self.status
            self.status = msg
            if old is None or _status_key(old) != _status_key(msg):
                self.status_version += 1
                event, self._status_event = self._status_event, asyncio.Event()
                event.set()

    async def status_changed(self) -> None:
        await self._status_event.wait()


def _status_key(st: dict) -> str:
    """A status without its continuously changing numbers: a change in it is a state change."""
    key = {k: v for k, v in st.items() if k not in ("loop_hz", "loop_gap_max_ms", "worker_hz")}
    for part in ("run", "recording"):
        if isinstance(key.get(part), dict):
            key[part] = {k: v for k, v in key[part].items() if k not in ("elapsed_s", "samples")}
    return json.dumps(key, sort_keys=True)


def create_app(cfg: config_mod.StationConfig, instance: Optional[str] = None) -> FastAPI:
    """``instance`` (default: $MM_STATION_INSTANCE, set by the daemon): the worker must name it."""
    feed = Feed()
    instance = os.environ.get(ENV_INSTANCE, "") if instance is None else instance
    worker = AsyncClient(cfg.socket_path, instance, feed.push, on_disconnect=feed.clear)
    cameras = CameraHub(cfg.cameras)
    tickets: dict[str, float] = {}

    @contextlib.asynccontextmanager
    async def lifespan(_app: FastAPI):
        cameras.start(asyncio.get_running_loop())
        worker.start()
        yield
        await worker.close()
        cameras.shutdown()

    app = FastAPI(title="makermods-station", version=__version__, lifespan=lifespan,
                  description="Station daemon for a robot arm: state, cameras, trajectory runs and recordings.")
    store = TrajectoryStore(cfg.trajectories_dir)
    started = time.monotonic()
    counters = {"streams": 0, "mjpeg": 0}
    app.state.feed, app.state.worker, app.state.cameras = feed, worker, cameras

    def bearer_ok(header: Optional[str]) -> bool:
        if not cfg.token:
            return True
        given = header[7:].strip() if header and header.lower().startswith("bearer ") else ""
        return hmac.compare_digest(given.encode(), cfg.token.encode())

    def ticket_ok(ticket: Optional[str]) -> bool:
        now = time.monotonic()
        for t, expires in list(tickets.items()):
            if expires < now:
                del tickets[t]
        return bool(ticket) and ticket in tickets

    def check_token(request: Request) -> None:
        if not bearer_ok(request.headers.get("authorization")):
            raise HTTPException(401, "missing or wrong token", headers={"WWW-Authenticate": "Bearer"})

    def check_token_or_ticket(request: Request) -> None:
        if not bearer_ok(request.headers.get("authorization")) and not ticket_ok(request.query_params.get("ticket")):
            raise HTTPException(401, "missing or wrong token (or expired ticket)",
                                headers={"WWW-Authenticate": "Bearer"})

    auth = [Depends(check_token)]
    stream_auth = [Depends(check_token_or_ticket)]

    async def command(cmd: str, args: Optional[dict] = None, timeout: float = 10.0):
        try:
            return await worker.request(cmd, args, timeout)
        except CommandError as e:
            raise HTTPException(e.code, e.message) from None

    async def start_command(cmd: str, body: dict) -> dict:
        """A command that starts something: it carries a request id and a deadline after which the
        worker refuses it, so a request the API gave up on (504) never starts later."""
        rid = body.pop("request_id", None) or uuid.uuid4().hex
        args = {**body, "request_id": rid, "deadline": time.monotonic() + START_TIMEOUT_S - DEADLINE_MARGIN_S}
        try:
            data = await worker.request(cmd, args, START_TIMEOUT_S)
        except CommandError as e:
            detail = e.message
            if e.code in (503, 504):
                detail += f" (request {rid}: GET /v1/requests/{rid} says whether it started)"
            raise HTTPException(e.code, detail, headers={"X-Request-Id": rid}) from None
        return {**data, "request_id": rid}

    def joint_names() -> list[str]:
        st = feed.status or {}
        return (st.get("robot") or {}).get("joints") or []

    # ── pages ──
    @app.get("/", response_class=HTMLResponse, include_in_schema=False)
    async def index() -> str:
        cams = "".join(f'<figure><img data-src="/v1/cameras/{c.id}/mjpeg" width="320"><figcaption>{c.id}</figcaption>'
                       f"</figure>" for c in cfg.cameras)
        return _INDEX.replace("{cams}", cams).replace("{version}", __version__)

    # ── robot state ──
    @app.get("/v1/status", dependencies=auth)
    async def status() -> dict:
        st = dict(feed.status or {}) if worker.connected else {}
        st.pop("type", None)
        if not worker.connected:
            st = {"state": "unavailable", "torque": "unknown", "message": "the arm worker is not running"}
        elif feed.silent_s > WORKER_SILENT_S:
            st = {"state": "unavailable", "torque": "unknown",
                  "message": f"the arm worker has not reported for {feed.silent_s:.1f} s (stalled?)"}
        st["api"] = {"version": __version__, "uptime_s": round(time.monotonic() - started, 1),
                     "stream_clients": counters["streams"], "mjpeg_clients": counters["mjpeg"],
                     "worker_connected": worker.connected}
        return st

    @app.get("/v1/state", dependencies=auth)
    async def state() -> dict:
        s = feed.current_sample() if worker.connected else None
        if s is None:
            raise HTTPException(503, "no current reading from the arm worker")
        names = joint_names()
        age = s.get("age") or [None] * len(names)
        return {"t": s["t"], "seq": s["seq"], "stale": s.get("stale", False), "joints": [
            {"name": n, "q": s["q"][i], "dq": s["dq"][i], "tau": s["tau"][i], "temp": s["temp"][i],
             "cmd": s["cmd"][i], "fault": s["faults"][i], "feedback_age_s": age[i]} for i, n in enumerate(names)]}

    # ── commands ──
    @app.post("/v1/tickets", dependencies=auth)
    async def ticket() -> dict:
        """A short-lived credential for ?ticket= on the stream, MJPEG and snapshot URLs."""
        t = secrets.token_urlsafe(24)
        tickets[t] = time.monotonic() + TICKET_TTL_S
        return {"ticket": t, "expires_in": TICKET_TTL_S}

    @app.post("/v1/run", dependencies=auth)
    async def run(body: RunBody) -> dict:
        return await start_command("run", body.model_dump())

    @app.get("/v1/requests/{request_id}", dependencies=auth)
    async def request_outcome(request_id: str) -> dict:
        if not re.match(REQUEST_ID, request_id):
            raise HTTPException(422, "bad request id")
        return await command("request", {"id": request_id})

    @app.post("/v1/stop", dependencies=auth)
    async def stop() -> dict:
        return await command("stop")

    @app.post("/v1/release", dependencies=auth)
    async def release(body: ReleaseBody) -> dict:
        return await command("release", body.model_dump())

    @app.post("/v1/connect", dependencies=auth)
    async def connect(body: Optional[ConnectBody] = None) -> dict:
        return await command("connect", (body or ConnectBody()).model_dump())

    @app.post("/v1/record/start", dependencies=auth)
    async def record_start(body: RecordBody) -> dict:
        return await start_command("record_start", body.model_dump())

    @app.post("/v1/record/stop", dependencies=auth)
    async def record_stop() -> dict:
        return await command("record_stop")

    @app.post("/v1/faults/clear", dependencies=auth)
    async def faults_clear() -> dict:
        return await command("faults_clear")

    # ── trajectories ──
    @app.get("/v1/trajectories", dependencies=auth)
    async def trajectories() -> list:
        return store.summaries()

    def load_traj(name: str):
        try:
            return store.load(name)
        except KeyError:
            raise HTTPException(404, f"no trajectory {name!r}") from None
        except TrajectoryError as e:
            raise HTTPException(422, str(e)) from None

    @app.get("/v1/trajectories/{name}", dependencies=auth)
    async def trajectory(name: str) -> dict:
        return load_traj(name).to_dict()

    @app.delete("/v1/trajectories/{name}", dependencies=auth)
    async def delete_trajectory(name: str) -> dict:
        if name == DEFAULT_NAME:
            raise HTTPException(409, f"{DEFAULT_NAME!r} is built in and cannot be deleted")
        rec = (feed.status or {}).get("recording") or {}
        if rec.get("name") == name:
            raise HTTPException(409, f"{name!r} is being recorded")
        try:
            check_name(name)
            store.delete(name)
        except KeyError:
            raise HTTPException(404, f"no trajectory {name!r}") from None
        except TrajectoryError as e:
            raise HTTPException(422, str(e)) from None
        return {"deleted": name}

    # ── runs ──
    @app.get("/v1/runs", dependencies=auth)
    async def runs() -> list:
        return list_runs(cfg.runs_dir)

    def run_file(run_id: str, suffix: str) -> Path:
        if not RUN_ID_RE.match(run_id):
            raise HTTPException(404, f"no run {run_id!r}")
        p = cfg.runs_dir / f"{run_id}{suffix}"
        if not p.is_file():
            raise HTTPException(404, f"no run {run_id!r}")
        return p

    @app.get("/v1/runs/{run_id}.csv", dependencies=auth)
    async def run_csv(run_id: str) -> FileResponse:
        return FileResponse(run_file(run_id, ".csv"), media_type="text/csv", filename=f"{run_id}.csv")

    @app.get("/v1/runs/{run_id}", dependencies=auth)
    async def run_summary(run_id: str) -> dict:
        return json.loads(run_file(run_id, ".json").read_text())

    # ── robot model ──
    urdf_file = urdf_path(cfg.robot)
    meshes: dict[str, Path] = {}

    def urdf_text() -> str:
        text = urdf_file.read_text()

        def swap(m: re.Match) -> str:
            ref = m.group(1)
            if ref.startswith("package://"):
                return m.group(0)
            p = (urdf_file.parent / ref).resolve()
            meshes[p.name] = p
            return f'filename="meshes/{p.name}"'
        return re.sub(r'filename="([^"]+)"', swap, text)

    @app.get("/v1/robot/urdf", dependencies=auth)
    async def robot_urdf() -> Response:
        return Response(urdf_text(), media_type="application/xml")

    @app.get("/v1/robot/meshes/{name}", dependencies=auth)
    async def robot_mesh(name: str) -> FileResponse:
        if not meshes:
            urdf_text()
        p = meshes.get(name)
        if p is None or not p.is_file():
            raise HTTPException(404, f"no mesh {name!r}")
        return FileResponse(p, media_type="model/stl")

    # ── cameras ──
    @app.get("/v1/cameras", dependencies=auth)
    async def camera_list() -> list:
        return cameras.info()

    def camera(cam_id: str):
        cam = cameras.get(cam_id)
        if cam is None:
            raise HTTPException(404, f"no camera {cam_id!r} (configured: {[c.id for c in cfg.cameras]})")
        return cam

    @app.get("/v1/cameras/{cam_id}/snapshot.jpg", dependencies=stream_auth)
    async def snapshot(cam_id: str) -> Response:
        cam = camera(cam_id)
        cam.watch()
        try:
            after = cam.latest.seq if cam.latest is not None and time.time() - cam.latest.stamp > 0.2 else -1
            frame = await cam.next_frame(after, timeout=5.0)
        finally:
            cam.unwatch()
        if frame is None:
            raise HTTPException(503, f"camera {cam_id!r} gave no frame" + (f": {cam.error}" if cam.error else ""))
        return Response(frame.data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/v1/cameras/{cam_id}/mjpeg", dependencies=stream_auth)
    async def mjpeg(cam_id: str, request: Request,
                    fps: Optional[float] = Query(None, gt=0, description="send at most this many frames/s")
                    ) -> StreamingResponse:
        cam = camera(cam_id)
        min_dt = 1.0 / fps if fps else 0.0

        async def frames():
            cam.watch()
            counters["mjpeg"] += 1
            last, sent_at = -1, 0.0
            try:
                while not await request.is_disconnected():
                    if min_dt:
                        await asyncio.sleep(max(0.0, sent_at + min_dt - time.monotonic()))
                    frame = await cam.next_frame(last, timeout=5.0)
                    if frame is None:
                        continue
                    last, sent_at = frame.seq, time.monotonic()
                    yield (f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame.data)}\r\n"
                           f"X-Timestamp: {frame.stamp:.3f}\r\n\r\n").encode() + frame.data + b"\r\n"
            finally:
                counters["mjpeg"] -= 1
                cam.unwatch()

        return StreamingResponse(frames(), media_type=f"multipart/x-mixed-replace; boundary={BOUNDARY}",
                                 headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})

    # ── live stream ──
    @app.websocket("/v1/stream")
    async def stream(ws: WebSocket, rate: float = Query(30.0)) -> None:
        if not bearer_ok(ws.headers.get("authorization")) and not ticket_ok(ws.query_params.get("ticket")):
            await ws.close(code=4401, reason="missing or wrong token (or expired ticket)")
            return
        if not 0 < rate <= MAX_STREAM_HZ:
            await ws.close(code=4400, reason=f"rate must be in (0, {MAX_STREAM_HZ}]")
            return
        await ws.accept()
        counters["streams"] += 1
        loop = asyncio.get_running_loop()
        period = 1.0 / rate
        receiver = asyncio.create_task(_drain(ws))
        status_wait = asyncio.create_task(feed.status_changed())
        try:
            await ws.send_text(json.dumps(_status_msg(feed)))
            next_t = loop.time()
            next_tel = next_t
            last_seq = None
            silent_sent = False
            while True:
                now = loop.time()
                if feed.silent_s > WORKER_SILENT_S and not silent_sent:
                    silent_sent = True
                    await ws.send_text(json.dumps({"type": "status", "state": "unavailable", "torque": "unknown",
                                                   "message": "the arm worker stopped reporting"}))
                elif feed.silent_s <= WORKER_SILENT_S and silent_sent:
                    silent_sent = False
                    await ws.send_text(json.dumps(_status_msg(feed)))
                if status_wait.done():
                    status_wait = asyncio.create_task(feed.status_changed())
                    await ws.send_text(json.dumps(_status_msg(feed)))
                if now >= next_t:
                    s = feed.current_sample() if worker.connected else None
                    if s is not None and s["seq"] != last_seq:
                        last_seq = s["seq"]
                        await ws.send_text(json.dumps({"type": "joints", "t": s["t"], "seq": s["seq"], "q": s["q"],
                                                       "dq": s["dq"], "tau": s["tau"], "stale": s.get("stale", False)}))
                    next_t += period
                    if next_t < loop.time():
                        next_t = loop.time() + period
                if now >= next_tel:
                    next_tel = now + TELEMETRY_PERIOD
                    s, st = (feed.current_sample() if worker.connected else None) or {}, feed.status or {}
                    await ws.send_text(json.dumps({"type": "telemetry", "t": s.get("t"), "temp": s.get("temp"),
                                                   "faults": s.get("faults"), "age": s.get("age"),
                                                   "loop_hz": st.get("loop_hz"),
                                                   "loop_gap_max_ms": st.get("loop_gap_max_ms"),
                                                   "worker_hz": st.get("worker_hz")}))
                timeout = max(0.0, min(next_t, next_tel) - loop.time())
                done, _ = await asyncio.wait({receiver, status_wait}, timeout=timeout,
                                             return_when=asyncio.FIRST_COMPLETED)
                if receiver in done:
                    break
        except (WebSocketDisconnect, RuntimeError, ConnectionError):
            pass
        finally:
            counters["streams"] -= 1
            receiver.cancel()
            status_wait.cancel()

    @app.exception_handler(TrajectoryError)
    async def _traj_error(request: Request, exc: TrajectoryError) -> JSONResponse:
        return JSONResponse({"detail": str(exc)}, status_code=422)

    return app


def _status_msg(feed: Feed) -> dict:
    st = dict(feed.status or {"state": "unavailable"})
    st["type"] = "status"
    return st


async def _drain(ws: WebSocket) -> None:
    """Read (and ignore) client messages until it disconnects."""
    try:
        while True:
            msg = await ws.receive()
            if msg.get("type") == "websocket.disconnect":
                return
    except (WebSocketDisconnect, RuntimeError):
        return


_INDEX = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>makermods-station</title>
<style>body{font:15px system-ui,sans-serif;margin:16px;background:#fafafa;color:#222}
figure{display:inline-block;margin:0 12px 12px 0}img{background:#ddd;max-width:100%}
pre{background:#fff;border:1px solid #ddd;padding:8px;overflow:auto}
@media (prefers-color-scheme: dark){body{background:#151515;color:#ddd}pre{background:#222;border-color:#333}}</style>
</head><body>
<h1>makermods-station <small>{version}</small></h1>
<p>The dashboard is not built yet. Use the CLI (<code>mm</code>), the API (<a href="/docs">/docs</a>)
or <a href="/v1/status">/v1/status</a>.</p>
{cams}
<pre id="s">connecting…</pre>
<script>
// With a station token, open this page as /#token=<token>: the fragment never leaves the browser;
// the page trades it for a short-lived ticket for the stream and camera URLs.
(async () => {
  const token = new URLSearchParams(location.hash.slice(1)).get("token");
  let q = "";
  if (token) {
    const r = await fetch("/v1/tickets", {method: "POST", headers: {Authorization: `Bearer ${token}`}});
    if (!r.ok) { document.getElementById("s").textContent = `token refused (${r.status})`; return; }
    q = `ticket=${encodeURIComponent((await r.json()).ticket)}`;
  }
  document.querySelectorAll("img[data-src]").forEach(img => { img.src = img.dataset.src + (q ? `?${q}` : ""); });
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/v1/stream?rate=10${q ? `&${q}` : ""}`);
  let status = {}, joints = {};
  ws.onmessage = (e) => { const m = JSON.parse(e.data);
    if (m.type === "status") status = m; else if (m.type === "joints") joints = m;
    document.getElementById("s").textContent = JSON.stringify({state: status.state, phase: status.phase,
      torque: status.torque, loop_hz: status.loop_hz, fault: status.fault, run: status.run,
      q_deg: (joints.q || []).map(v => v === null ? null : +(v * 57.2958).toFixed(1))}, null, 1); };
})();
</script></body></html>
"""


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog="mm-api", description="makermods-station API server (started by mm-daemon)")
    ap.add_argument("--config", help="station YAML file")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s api %(levelname)s %(message)s")
    cfg = config_mod.load(a.config)
    cfg.ensure_dirs()
    try:
        os.nice(5)   # the arm worker comes first
    except OSError:
        pass
    import signal
    import threading
    import uvicorn

    ppid = os.getppid()

    def watch_parent() -> None:   # exit with the daemon that started this process
        while True:
            time.sleep(2.0)
            if ppid != 1 and os.getppid() != ppid:
                os.kill(os.getpid(), signal.SIGTERM)
                return

    threading.Thread(target=watch_parent, daemon=True).start()
    config = uvicorn.Config(create_app(cfg), host=cfg.host, port=cfg.port, log_level="warning",
                            ws="websockets-sansio", timeout_graceful_shutdown=2)
    # Bind first: the app connects to the worker (and starts its heartbeats) only once the port is
    # ours, so an API that cannot serve never keeps a run alive. bind_socket() exits on failure.
    sock = config.bind_socket()
    uvicorn.Server(config).run(sockets=[sock])
    return 0


if __name__ == "__main__":
    sys.exit(main())
