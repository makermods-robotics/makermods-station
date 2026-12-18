"""quest3s: a Meta Quest 3S's controllers as a leader, through a WebXR page in the headset's own browser.

The page and its WebSocket share one port on this computer. Over USB, ``adb reverse`` makes it
``http://localhost:<port>``, which the browser treats as a secure context; over Wi-Fi the page needs HTTPS with a
certificate made on this computer (``--quest-cert``). Nothing is installed on the headset.

The page shows the site's cameras when ``--cameras`` names their sender: it connects to the sender itself, and only
the offer and answer pass through here, since an HTTPS page may not call the sender's HTTP address.

Over USB frames travel on the WebSocket, through the cable. Over Wi-Fi they take the direct path of ``rtc.py`` when the
page and this computer can open one, and the WebSocket otherwise.

Controls, per hand: hold the grip to move the tool with the hand (a clutch: let go, move the hand back, grip again);
the trigger closes the gripper; hold A or X to drive the joints to the ready pose; B or Y ends control.
"""

from __future__ import annotations

import json
import logging
import math
import secrets
import shutil
import subprocess
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import replace
from pathlib import Path
from typing import Optional

from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response
from websockets.sync.server import ServerConnection, serve

from .hand import HandReading, angle, conjugate, from_xr, heading, multiply, slerp
from .rtc import Direct, Peer
from .skeleton import links
from .wire import LIMITED, State

log = logging.getLogger("makermods_station.teleop.quest")

PAGE = Path(__file__).parent.parent / "media" / "quest.html"
MODELS = PAGE.parent / "models"    # <model>/model.json and the meshes it names, for the page to draw the arm
DEFAULT_PORT = 8730
STALE_S = 0.2              # no frame for this long releases the clutch
GRIP_ON, GRIP_OFF = 0.6, 0.4
SMOOTH_S = 0.03            # time constant of the pose filter
JUMP_M, JUMP_RAD = 0.10, 0.8   # a larger change between two frames is a tracking glitch, or too much to make up
PULSE_EVERY_S = 0.1
DRAW_EVERY_S = 0.02        # how often the page is sent the arm to draw
OLD_ENCODERS_S = 1.0       # joints read longer ago than this are not drawn
MODEL_FILES = {f"/models/{f.relative_to(MODELS).as_posix()}": f for f in MODELS.glob("*/*")}
MAX_MESSAGE = 32768        # an offer for three cameras is about 12 kB
CAMERAS_TIMEOUT_S = 8.0
REPLACED = 4001            # close code for a page whose link another page took: it does not retry


class CameraSender:
    """The signalling of the site's camera sender (``makermods_station.media``)."""

    def __init__(self, url: str, token: str, open_url=urllib.request.urlopen):
        self.url, self.token, self.open_url = url.rstrip("/"), token, open_url

    def _call(self, path: str, body: Optional[dict] = None) -> dict:
        request = urllib.request.Request(self.url + path, data=None if body is None else json.dumps(body).encode(),
                                         headers={"Authorization": f"Bearer {self.token}",
                                                  "Content-Type": "application/json"})
        with self.open_url(request, timeout=CAMERAS_TIMEOUT_S) as response:
            return json.loads(response.read())

    def names(self) -> list[str]:
        return [camera["name"] for camera in self._call("/api/state")["cameras"]]

    def connect(self, sdp: str) -> str:
        return self._call("/api/offer", {"sdp": sdp})["sdp"]


class QuestLink:
    """The headset page's link: the newest frame it sent, and a way to send it haptic pulses and the arm to draw.
    One headset at a time: the page that sends frames holds the link, and a page that only sits open (a second
    tab) cannot take it."""

    def __init__(self, bind: str = "127.0.0.1", port: int = DEFAULT_PORT, ssl_context=None,
                 token: Optional[str] = None, clock=time.monotonic, direct: bool = True,
                 cameras: Optional[CameraSender] = None):
        self.cameras = cameras
        self._camera_turn = threading.Lock()                # one request to the sender at a time
        self._camera_request: Optional[tuple] = None        # (page, id) of the newest
        self.token = token or secrets.token_urlsafe(18)
        self.clock = clock
        self.opened = clock()
        self.lock = threading.Lock()
        self.frame: Optional[dict] = None
        self.frame_at = -math.inf
        self.frames = 0
        self.stops = 0              # presses of B or Y on either controller
        self._page_stops: dict[str, int] = {}       # by page, the presses it has counted
        self.connections = 0
        self.connection: Optional[ServerConnection] = None
        self.path: Optional[str] = None             # "direct" or "socket": how the newest frame came
        self.direct = _direct() if direct else None
        self.peers: dict[ServerConnection, Peer] = {}
        self.offers: dict[ServerConnection, object] = {}    # by page, the id of its newest offer
        self.retired: set[ServerConnection] = set()         # pages whose link another took, until they close
        self.sent = 0
        self.outbox: dict[str, dict] = {}
        self.waiting = threading.Condition()
        self.closed = False
        self.server = serve(self._handle, bind, port, ssl=ssl_context, process_request=self._http,
                            max_size=MAX_MESSAGE, compression=None)
        self.port = self.server.socket.getsockname()[1]
        self.scheme = "https" if ssl_context is not None else "http"
        threading.Thread(target=self.server.serve_forever, daemon=True, name="quest-link").start()
        threading.Thread(target=self._deliver, daemon=True, name="quest-send").start()

    def url(self, host: str = "localhost") -> str:
        return f"{self.scheme}://{host}:{self.port}/#token={self.token}"

    def _allowed(self, request) -> bool:
        query = urllib.parse.parse_qs(urllib.parse.urlsplit(request.path).query)
        token = (query.get("token") or [""])[0]
        if not secrets.compare_digest(token.encode(), self.token.encode()):
            return False
        # Only the page served here may open the socket, not a website in some other browser tab.
        origin, host = request.headers.get("Origin"), request.headers.get("Host")
        return origin is not None and host is not None and urllib.parse.urlsplit(origin).netloc == host

    def _http(self, connection: ServerConnection, request) -> Optional[Response]:
        path = urllib.parse.urlsplit(request.path).path
        if path == "/ws":
            return None if self._allowed(request) else connection.respond(403, "forbidden\n")
        if path == "/":
            body, kind = PAGE.read_bytes(), "text/html; charset=utf-8"
        elif path in MODEL_FILES:
            body, kind = MODEL_FILES[path].read_bytes(), "application/octet-stream"
        else:
            return connection.respond(404, "not found\n")
        headers = Headers([("Content-Type", kind), ("Content-Length", str(len(body))),
                           ("Cache-Control", "no-store"), ("X-Frame-Options", "DENY"),
                           ("Content-Security-Policy", "default-src 'self'; img-src data:; connect-src 'self' ws: wss:; "
                                                       "style-src 'unsafe-inline'; script-src 'unsafe-inline'")])
        return Response(200, "OK", headers, body)

    def _handle(self, ws: ServerConnection) -> None:
        log.info("headset page connected from %s", ws.remote_address)
        try:
            for message in ws:
                self._take(ws, message, "socket")
        except ConnectionClosed:
            pass
        finally:
            with self.lock:
                if self.connection is ws:
                    self.connection, self.frame, self.path = None, None, None
                peer = self.peers.pop(ws, None)
                self.offers.pop(ws, None)
                self.retired.discard(ws)
                if self._camera_request is not None and self._camera_request[0] is ws:
                    self._camera_request = None
            if peer is not None:
                peer.close()
            log.info("headset page disconnected")

    def _take(self, ws: ServerConnection, message, path: str) -> None:
        """A message from the page of ``ws``, on its socket or on its direct path."""
        try:
            frame = json.loads(message)
        except ValueError:
            return
        if not isinstance(frame, dict):
            return
        offer = frame.get("offer")
        if isinstance(offer, dict):
            if path == "socket":
                with self.lock:
                    if ws in self.retired:
                        return
                    self.offers[ws] = offer.get("id")
                # Answering takes a moment, and the page's frames must not wait behind it.
                threading.Thread(target=self._answer, args=(ws, offer.get("id"), offer.get("sdp")), daemon=True).start()
            return
        view = frame.get("cameras")
        if isinstance(view, dict):
            if path == "socket":
                with self.lock:
                    if ws in self.retired:
                        return
                    self._camera_request = (ws, view.get("id"))
                threading.Thread(target=self._view, args=(ws, view.get("id"), view.get("sdp")), daemon=True).start()
            return
        t, page, stops = frame.get("t"), frame.get("page"), frame.get("stops")
        if not isinstance(t, (int, float)) or not math.isfinite(t):
            return
        if not isinstance(page, str) or not isinstance(stops, int):
            return
        replaced = peer = None
        with self.lock:
            # A page's direct path outlives its socket by a moment, and a replaced page may still be sending.
            if ws in self.retired or (path == "direct" and ws not in self.peers):
                return
            if self.connection is not ws:
                replaced, self.connection = self.connection, ws
                self.connections += 1
                if replaced is not None:
                    self.retired.add(replaced)
                    if self._camera_request is not None and self._camera_request[0] is replaced:
                        self._camera_request = None
                    self.offers.pop(replaced, None)
                    peer = self.peers.pop(replaced, None)
            elif self.frame is not None and t <= self.frame["t"]:
                return      # the direct path keeps no order
            if path != self.path:
                log.info("headset frames arrive on the %s path", path)
            # The page counts them, so a press made in lost frames or while it was not linked still arrives.
            # One made before this link opened belongs to an earlier session of a page left open.
            pressed = frame.get("stopped")
            old = isinstance(pressed, (int, float)) and (t - pressed) / 1e3 > self.clock() - self.opened
            self.stops += max(0, stops - self._page_stops.get(page, stops if old else 0))
            self._page_stops[page] = stops
            self.frame, self.frame_at, self.path = frame, self.clock(), path
            self.frames += 1
        if peer is not None:
            peer.close()
        if replaced is not None:
            # Closing waits for the other page's answer; frames from this one must not wait with it.
            threading.Thread(target=replaced.close, args=(REPLACED, "another page took the link"),
                             daemon=True).start()

    def _answer(self, ws: ServerConnection, offer_id, offer) -> None:
        answer = peer = None
        if self.direct is not None and isinstance(offer, str):
            try:
                answer, peer = self.direct.answer(offer, ws.remote_address[0],
                                                  lambda message: self._take(ws, message, "direct"))
            except Exception as e:
                log.warning("no direct path to the headset page, its frames stay on the socket: %r", e)
        with self.lock:
            # Only the page's newest offer counts, and none once the page has left or lost the link.
            wanted = ws in self.offers and self.offers[ws] == offer_id
            old = self.peers.pop(ws, None) if wanted else peer
            if wanted and peer is not None:
                self.peers[ws] = peer
        if old is not None:
            old.close()
        if not wanted:
            return
        try:
            ws.send(json.dumps({"answer": {"id": offer_id, "sdp": answer}}))
        except (ConnectionClosed, OSError):
            pass

    def _view(self, ws: ServerConnection, request_id, sdp) -> None:
        """The page first asks which cameras there are, then sends an offer with one video section for each."""
        answer = {"id": request_id, "names": [], "sdp": None}
        if self.cameras is not None:
            try:
                with self._camera_turn:
                    # Every offer takes the sender from its viewer, so one that is no longer wanted must not go.
                    if self._camera_request != (ws, request_id):
                        return
                    if isinstance(sdp, str):
                        answer["sdp"] = self.cameras.connect(sdp)
                    else:
                        answer["names"] = self.cameras.names()
            except (OSError, ValueError, KeyError, TypeError) as e:
                log.warning("the camera sender did not answer the headset page: %r", e)
                answer["error"] = True
        try:
            ws.send(json.dumps({"cameras": answer}))
        except (ConnectionClosed, OSError):
            pass

    def newest(self) -> tuple[Optional[dict], float, int, int]:
        """The newest frame, when it arrived, how many frames there have been and how many pages have held the
        link."""
        with self.lock:
            return self.frame, self.frame_at, self.frames, self.connections

    def send(self, kind: str, body: dict) -> None:
        """Queue the newest message of its kind for the page. Never waits: the caller is a control loop, and a
        slow Wi-Fi link must not hold it up."""
        with self.waiting:
            self.outbox[kind] = body
            self.waiting.notify()

    def _deliver(self) -> None:
        while True:
            with self.waiting:
                while not self.outbox and not self.closed:
                    self.waiting.wait()
                if self.closed:
                    return
                messages, self.outbox = self.outbox, {}
            with self.lock:
                ws, frame, at = self.connection, self.frame, self.frame_at
                # The page hears on the path it speaks on: it knows first when its direct path has gone.
                peer = self.peers.get(ws) if self.path == "direct" else None
            if ws is None:
                continue
            if frame is not None and isinstance(frame.get("n"), (int, float)):
                # The page's own send time and how long it waited here: the page works out the round trip.
                messages["echo"] = [frame["n"], round((self.clock() - at) * 1e3, 1)]
            self.sent += 1
            messages["k"] = self.sent       # the page drops a message that arrives after a newer one
            text = json.dumps(messages, separators=(",", ":"))
            if peer is not None and peer.open:
                peer.send(text)
                continue
            try:
                ws.send(text)
            except (ConnectionClosed, OSError):
                pass

    def close(self) -> None:
        with self.waiting:
            self.closed = True
            self.waiting.notify()
        self.server.shutdown()
        if self.direct is not None:
            self.direct.close()


def _direct() -> Optional[Direct]:
    try:
        return Direct()
    except ImportError:
        log.warning("aiortc is not installed (pip install 'makermods-station[vr]'): "
                    "the headset's frames will use the socket, not the direct path")
        return None


def _since(when, t: Optional[float]) -> bool:
    """Whether the page saw something happen (at ``when`` on its clock) after the frame of time ``t``."""
    return t is not None and isinstance(when, (int, float)) and when > t


def _vector(v, n: int) -> Optional[tuple[float, ...]]:
    if not isinstance(v, list) or len(v) != n:
        return None
    try:
        out = tuple(float(x) for x in v)
    except (TypeError, ValueError):
        return None
    return out if all(math.isfinite(x) for x in out) else None


class Quest3sSource:
    """One controller of the headset on ``link`` ("left" or "right") as a leader that drives the tool."""

    hands = True

    def __init__(self, link: QuestLink, hand: str):
        if hand not in ("left", "right"):
            raise ValueError(f"quest3s needs left or right, not {hand!r}")
        self.link, self.hand = link, hand
        self.clutch = 0
        self.gripping = False
        self._seen = 0
        self._connection = 0
        self._frame_t: Optional[float] = None     # the page's time (ms) of the frame read last
        self._filtered: Optional[tuple] = None    # position, orientation, frame time (s)
        self._raw: Optional[tuple] = None
        self._reading: Optional[HandReading] = None
        self._pulsed = self._drawn = -math.inf
        self._skeleton: Optional[dict] = None
        self._state_seq = 0
        self._rate = (0, link.clock())

    def read(self) -> Optional[HandReading]:
        frame, at, count, connection = self.link.newest()
        if frame is None or self.link.clock() - at > STALE_S:
            return self._lost()
        if connection != self._connection:
            # A page that connected again may have lost frames in between: it starts over as a new press.
            self._connection, self._raw, self._frame_t = connection, None, None
            self._lost()
        if count == self._seen:
            return self._reading
        self._seen = count
        hand = (frame.get("hands") or {}).get(self.hand)
        head = frame.get("head") or {}
        p, q = _vector((hand or {}).get("p"), 3), _vector((hand or {}).get("q"), 4)
        head_q = _vector(head.get("q"), 4)
        t = frame.get("t")
        if p is None or q is None or head_q is None or not isinstance(t, (int, float)) or not (hand or {}).get("tracked"):
            return self._lost()
        before, self._frame_t = self._frame_t, float(t)
        position, orientation = from_xr(p, q)
        t = float(t) / 1000.0
        if self._glitch(position, orientation, t):
            self._lost()
            self._raw = (position, orientation, t)
            return None
        self._raw = (position, orientation, t)
        squeeze, trigger = float(hand.get("grip") or 0.0), float(hand.get("trigger") or 0.0)
        if self.gripping and _since(hand.get("released"), before):
            self.gripping = False       # let go and gripped again in frames that never arrived: a new press
        gripping = squeeze > (GRIP_OFF if self.gripping else GRIP_ON)
        if gripping and not self.gripping:
            self.clutch += 1
        self.gripping = gripping
        if self._reading is not None and self._reading.mode == "ready" and _since(hand.get("a_released"), before):
            self.clutch += 1
        position, orientation = self._smooth(position, orientation, t)
        mode = "pose" if gripping else ("ready" if hand.get("a") else None)
        stopping = any(h.get("b") for h in frame["hands"].values() if isinstance(h, dict))
        self._reading = HandReading(None if stopping else mode, self.clutch, position, orientation,
                                    heading(from_xr((0, 0, 0), head_q)[1]), min(1.0, max(0.0, 1.0 - trigger)),
                                    at, stopping or mode is not None)
        return self._reading

    def unfiltered(self) -> HandReading:
        """The newest reading with the filter started again at the pose itself, for a press to begin with: the filter
        lags, and what the hand did before the press must not follow it into the press."""
        self._filtered = self._raw
        self._reading = replace(self._reading, position=self._raw[0], orientation=self._raw[1])
        return self._reading

    @property
    def stops(self) -> int:
        """How often the operator has asked for control to end, on any page since the link was opened."""
        return self.link.stops

    def _lost(self) -> None:
        """No usable frame: the clutch lets go, and gripping again starts a new press."""
        if self.gripping:
            self.clutch += 1
        self.gripping, self._reading, self._filtered, self._raw = False, None, None, None
        return None

    def _glitch(self, position, orientation, t: float) -> bool:
        if self._raw is None:
            return False
        p0, q0, t0 = self._raw
        moved = math.dist(position, p0)
        turned = angle(multiply(orientation, conjugate(q0)))
        if moved > JUMP_M or turned > JUMP_RAD:
            log.warning("%s controller jumped %.0f mm / %.0f deg in %.0f ms: holding", self.hand, moved * 1e3,
                        math.degrees(turned), (t - t0) * 1e3)
            return True
        return False

    def _smooth(self, position, orientation, t: float):
        if self._filtered is None:
            self._filtered = (position, orientation, t)
            return position, orientation
        p0, q0, t0 = self._filtered
        a = 1.0 - math.exp(-max(0.0, t - t0) / SMOOTH_S)
        p = tuple(x + a * (y - x) for x, y in zip(p0, position))
        q = slerp(q0, orientation, a)
        self._filtered = (p, q, t)
        return p, q

    def attach(self, info: dict) -> None:
        """The session's answer: it carries the arm's layout when the site can be drawn."""
        self._skeleton = info.get("skeleton")
        if self._skeleton is None:
            log.warning("the site sent no arm layout, so the headset cannot draw the arm: "
                        "is its mm-teleop-host older than this computer's?")

    def feedback(self, state: Optional[State], pressed: bool) -> None:
        """Buzz the controller while the site holds the target back, and send the page the arm as it stands."""
        if state is None:
            return
        now = self.link.clock()
        limited = pressed and bool(state.flags & LIMITED)
        if limited and now - self._pulsed >= PULSE_EVERY_S:
            self._pulsed = now
            self.link.send("pulse", {"hand": self.hand, "strength": 0.5, "ms": 40})
        if self._skeleton is None or now - self._drawn < DRAW_EVERY_S or state.seq == self._state_seq:
            return      # a state drawn before must not look like news from the site
        if max(state.age_ms) > OLD_ENCODERS_S * 1e3:
            return
        self._drawn, self._state_seq = now, state.seq
        layout = self._skeleton
        if not all(math.isfinite(v) for v in state.q):
            return
        poses, tool = links(layout, state.q)
        flat = lambda pose: [round(v, 4) for row in pose[:3] for v in row]   # noqa: E731
        grip = 0.0
        if layout.get("gripper") is not None and layout.get("gripper_open"):
            grip = min(1.0, max(0.0, state.q[layout["gripper"]] / layout["gripper_open"]))
        self.link.send(f"arm:{self.hand}", {
            "model": layout.get("model"), "links": [flat(pose) for pose in poses], "tool": flat(tool),
            "age": max(state.age_ms), "grip": round(grip, 3), "phase": state.phase, "limited": limited, "pressed": pressed})

    def status(self) -> str:
        """One line for the operator's terminal: what the headset is sending for this hand."""
        frame, at, count, _ = self.link.newest()
        seen, since = self._rate
        now = self.link.clock()
        self._rate = (count, now)
        if frame is None or now - at > STALE_S:
            return "headset: no frames"
        hand = (frame.get("hands") or {}).get(self.hand)
        rate = (count - seen) / max(now - since, 1e-3)
        trip = frame.get("rtt")
        link = (self.link.path or "") + (f" {trip:.0f} ms" if isinstance(trip, (int, float)) else "")
        if not hand:
            return f"headset {rate:.0f} Hz {link}, no {self.hand} controller"
        return (f"headset {rate:.0f} Hz {link}  grip {float(hand.get('grip') or 0):.2f}  trigger {float(hand.get('trigger') or 0):.2f}"
                f"  A {'down' if hand.get('a') else 'up'}  B {'down' if hand.get('b') else 'up'}"
                f"{'' if hand.get('tracked') else '  NOT TRACKED'}")

    def close(self) -> None:
        pass


_links: dict[tuple, QuestLink] = {}
_links_lock = threading.Lock()


def shared_link(bind: str = "127.0.0.1", port: int = DEFAULT_PORT, cert: Optional[Path] = None,
                key: Optional[Path] = None, cameras: Optional[CameraSender] = None, open_page: bool = False) -> QuestLink:
    """One page and socket for both hands of the headset. ``open_page``: over USB, also open it in the headset."""
    with _links_lock:
        if (bind, port) not in _links:
            context = None
            if cert is not None:
                import ssl
                context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
                context.load_cert_chain(cert, key)
            # adb forwards TCP only: a direct path would leave the cable for the Wi-Fi.
            link = _links[(bind, port)] = QuestLink(bind, port, context, saved_token(), direct=context is not None,
                                                    cameras=cameras)
            url = link.url("localhost" if context is None else bind)
            if context is None and reverse_over_usb(link.port) and open_page and open_in_headset(url):
                print("The page is open in the headset's browser: put the headset on.", flush=True)
            else:
                print(f"Open in the headset's browser: {url}", flush=True)
        return _links[(bind, port)]


def saved_token() -> str:
    """Kept between runs, so a bookmark in the headset's browser keeps working: typing there is slow."""
    path = Path.home() / ".config" / "makermods-station" / "quest" / "token"
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(secrets.token_urlsafe(9))
        path.chmod(0o600)
    return path.read_text().strip()


def link_for(a) -> QuestLink:
    """The link the command line asks for: over USB (default), or over Wi-Fi at ``--quest-wifi ADDRESS`` with a
    certificate kept in this user's configuration, made on first use."""
    port = getattr(a, "quest_port", None) or DEFAULT_PORT
    address = getattr(a, "quest_wifi", None)
    cameras = None
    # The sender has one viewer at a time, and with the dashboard that is the dashboard's page.
    token, token_file = getattr(a, "camera_token", None), getattr(a, "camera_token_file", None)
    if getattr(a, "cameras", None) and (token or token_file) and a.action != "dashboard":
        cameras = CameraSender(a.cameras, token or Path(token_file).read_text().strip(),
                               getattr(a, "open_url", None) or urllib.request.urlopen)
    if not address:
        return shared_link("127.0.0.1", port, cameras=cameras, open_page=getattr(a, "open_in_headset", False))
    folder = Path.home() / ".config" / "makermods-station" / "quest"
    cert, key = folder / f"{address}.crt", folder / f"{address}.key"
    if not (cert.exists() and key.exists()):
        make_certificate(cert, key, address)
    return shared_link(address, port, cert, key, cameras)


def reverse_over_usb(port: int) -> bool:
    """Make localhost:<port> in the headset reach this computer, when adb sees a headset."""
    adb = shutil.which("adb")
    if adb is None:
        log.info("adb not found: run `adb reverse tcp:%d tcp:%d` once the headset is on USB", port, port)
        return False
    done = subprocess.run([adb, "reverse", f"tcp:{port}", f"tcp:{port}"], capture_output=True, text=True, timeout=10)
    if done.returncode != 0:
        log.warning("adb reverse failed: %s", (done.stderr or done.stdout).strip())
        return False
    return True


def open_in_headset(url: str) -> bool:
    """Open the page in the headset's own browser over adb: typing an address with a controller is slow."""
    adb = shutil.which("adb")
    if adb is None:
        return False
    try:
        done = subprocess.run([adb, "shell", "am", "start", "-a", "android.intent.action.VIEW", "-d", f"'{url}'",
                               "com.oculus.browser"], capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return False
    return done.returncode == 0 and "Error" not in done.stdout + done.stderr


def make_certificate(cert: Path, key: Path, address: str) -> None:
    """A self-signed certificate for the page over Wi-Fi, made with openssl. Keep it out of every repository."""
    openssl = shutil.which("openssl")
    if openssl is None:
        raise RuntimeError("openssl is needed to make a certificate; or pass one with --quest-cert and --quest-key")
    cert.parent.mkdir(parents=True, exist_ok=True)
    kind = "IP" if address.replace(".", "").isdigit() else "DNS"
    subprocess.run([openssl, "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "825", "-keyout", str(key),
                    "-out", str(cert), "-subj", f"/CN={address}", "-addext", f"subjectAltName={kind}:{address}"],
                   check=True, capture_output=True, timeout=60)
    key.chmod(0o600)
