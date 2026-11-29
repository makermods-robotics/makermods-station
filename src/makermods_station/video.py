"""Cameras: sources that produce encoded frames, and a hub that runs a source only while someone
watches and hands every watcher the newest frame.

A ``VideoSource`` yields complete JPEG frames as the camera encoded them. The HTTP layer streams
them as multipart MJPEG; another transport (WebRTC, LiveKit) can subscribe to the same hub.
"""

from __future__ import annotations

import asyncio
import logging
import os
import threading
import time
from dataclasses import dataclass
from typing import Optional, Protocol

from .config import CameraConfig

log = logging.getLogger(__name__)

LINGER_S = 2.0          # keep a camera open this long after its last watcher leaves
REOPEN_S = 2.0          # wait between attempts when a camera fails


@dataclass(frozen=True)
class Frame:
    seq: int
    stamp: float        # time.time() when captured
    data: bytes         # JPEG


class VideoSource(Protocol):
    def open(self) -> None: ...
    def read(self, timeout: float) -> Optional[bytes]: ...
    def close(self) -> None: ...


class V4l2Source:
    def __init__(self, cfg: CameraConfig):
        self.cfg = cfg
        self._cap = None

    def open(self) -> None:
        from .v4l2 import MjpegCapture
        self._cap = MjpegCapture(self.cfg.device, self.cfg.width, self.cfg.height, self.cfg.fps)

    def read(self, timeout: float) -> Optional[bytes]:
        data = self._cap.read(timeout)
        if data is None:
            return None
        end = data.rfind(b"\xff\xd9")   # UVC buffers can carry padding after the image
        return data[:end + 2] if end > 0 else data

    def close(self) -> None:
        if self._cap is not None:
            self._cap.close()
            self._cap = None


# A 16x16 grey JPEG, for the "test" camera.
TEST_JPEG = bytes.fromhex(
    "ffd8ffe000104a46494600010100000100010000ffdb004300080606070605080707070909080a0c140d0c0b0b0c1912130f141d1a"
    "1f1e1d1a1c1c20242e2720222c231c1c2837292c30313434341f27393d38323c2e333432ffc0000b080010001001011100ffc4001f"
    "0000010501010101010100000000000000000102030405060708090a0bffc400b5100002010303020403050504040000017d0102"
    "0300041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718191a25262728292a3435363738"
    "393a434445464748494a535455565758595a636465666768696a737475767778797a838485868788898a92939495969798999aa2a3"
    "a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9"
    "faffda0008010100003f00f9fe8a28a00fffd9")


class TestSource:
    """Synthetic camera: the same small JPEG at the configured rate."""

    def __init__(self, cfg: CameraConfig):
        self.cfg = cfg
        self._next = 0.0

    def open(self) -> None:
        self._next = time.monotonic()

    def read(self, timeout: float) -> Optional[bytes]:
        self._next += 1.0 / self.cfg.fps
        delay = self._next - time.monotonic()
        if delay > timeout:
            time.sleep(timeout)
            return None
        if delay > 0:
            time.sleep(delay)
        else:
            self._next = time.monotonic()
        return TEST_JPEG

    def close(self) -> None:
        pass


def make_source(cfg: CameraConfig) -> VideoSource:
    if cfg.device == "test":
        return TestSource(cfg)
    return V4l2Source(cfg)


class Camera:
    """One configured camera: a capture thread that runs while there are watchers, and the newest
    frame for asyncio consumers."""

    def __init__(self, cfg: CameraConfig, loop: asyncio.AbstractEventLoop):
        self.cfg = cfg
        self.loop = loop
        self.watchers = 0
        self.latest: Optional[Frame] = None
        self.error: Optional[str] = None
        self._seq = 0
        self._new = asyncio.Event()
        self._thread: Optional[threading.Thread] = None
        # Owned by the event loop: True from starting a capture thread until its exit is handed back
        # here (not thread.is_alive(), which can still be true when that hand-back runs).
        self._capturing = False
        self._stop = threading.Event()
        self._closed = False
        self._linger: Optional[asyncio.TimerHandle] = None
        # The capture thread leaves only the newest frame here and schedules at most one hand-over,
        # so a busy event loop never builds a queue of frames.
        self._slot_lock = threading.Lock()
        self._slot: Optional[Frame] = None
        self._handover_pending = False
        self._fps_count = 0
        self._bytes_count = 0
        self._rate_t = time.monotonic()
        self.fps = 0.0
        self.kbps = 0.0

    @property
    def active(self) -> bool:
        return self._capturing

    def info(self) -> dict:
        dev = self.cfg.device
        resolved = os.path.realpath(dev) if dev.startswith("/") else dev
        flowing = self.active and time.monotonic() - self._rate_t < 2.0
        return {"id": self.cfg.id, "name": self.cfg.name or self.cfg.id, "device": dev, "resolved": resolved,
                "present": dev == "test" or os.path.exists(dev), "width": self.cfg.width, "height": self.cfg.height,
                "fps_target": self.cfg.fps, "active": self.active, "watchers": self.watchers,
                "fps": round(self.fps, 1) if flowing else 0.0,
                "kbit_s": round(self.kbps, 0) if flowing else 0.0, "error": self.error}

    # ── watchers ──
    def watch(self) -> None:
        self.watchers += 1
        if self._linger is not None:
            self._linger.cancel()
            self._linger = None
        self._stop.clear()   # a capture thread told to stop that has not yet exited keeps going
        self._ensure_capture()

    def _ensure_capture(self) -> None:
        if not self._capturing and not self._closed:
            self._capturing = True
            self._stop.clear()
            self._thread = threading.Thread(target=self._capture, name=f"camera-{self.cfg.id}", daemon=True)
            self._thread.start()

    def _capture_exited(self, thread: threading.Thread) -> None:   # on the event loop
        """The capture thread is done with the camera: ownership comes back here, and a watcher
        that arrived after the stop signal gets a new thread."""
        if self._thread is not thread:
            return
        self._capturing = False
        if self.watchers > 0:
            self._ensure_capture()

    def unwatch(self) -> None:
        self.watchers = max(0, self.watchers - 1)
        if self.watchers == 0 and self._linger is None:
            self._linger = self.loop.call_later(LINGER_S, self._idle_stop)

    def _idle_stop(self) -> None:
        self._linger = None
        if self.watchers == 0:
            self._stop.set()

    def shutdown(self) -> None:
        self._closed = True
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    async def next_frame(self, after: int, timeout: float = 5.0) -> Optional[Frame]:
        """The newest frame with seq > ``after`` (waits for one), or None on timeout."""
        deadline = self.loop.time() + timeout
        while self.latest is None or self.latest.seq <= after:
            remaining = deadline - self.loop.time()
            if remaining <= 0:
                return None
            event = self._new
            try:
                await asyncio.wait_for(event.wait(), remaining)
            except asyncio.TimeoutError:
                return None
        return self.latest

    # ── capture thread ──
    def _publish(self, frame: Frame) -> None:   # on the event loop
        self.latest = frame
        event, self._new = self._new, asyncio.Event()
        event.set()

    def _handover(self) -> None:   # on the event loop
        with self._slot_lock:
            frame, self._slot = self._slot, None
            self._handover_pending = False
        if frame is not None:
            self._publish(frame)

    def _offer(self, frame: Frame) -> None:   # on the capture thread
        with self._slot_lock:
            self._slot = frame
            schedule = not self._handover_pending
            self._handover_pending = True
        if schedule:
            try:
                self.loop.call_soon_threadsafe(self._handover)
            except RuntimeError:   # the event loop is closed
                with self._slot_lock:
                    self._handover_pending = False

    def _capture(self) -> None:
        try:
            self._capture_loop()
        finally:
            try:
                self.loop.call_soon_threadsafe(self._capture_exited, threading.current_thread())
            except RuntimeError:   # the event loop is closed
                pass

    def _capture_loop(self) -> None:
        log.info("camera %s: starting", self.cfg.id)
        self.latest = None
        while not self._stop.is_set():
            src = make_source(self.cfg)
            try:
                src.open()
                self.error = None
                self._rate_t, self._fps_count, self._bytes_count = time.monotonic(), 0, 0
                while not self._stop.is_set():
                    data = src.read(0.5)
                    if data is None:
                        continue
                    self._seq += 1
                    self._count(len(data))
                    self._offer(Frame(self._seq, time.time(), data))
            except Exception as e:
                self.error = str(e)
                log.warning("camera %s: %s", self.cfg.id, e)
            finally:
                src.close()
            if not self._stop.wait(REOPEN_S if self.error else 0):
                continue
        self.fps = self.kbps = 0.0
        log.info("camera %s: stopped", self.cfg.id)

    def _count(self, nbytes: int) -> None:
        self._fps_count += 1
        self._bytes_count += nbytes
        now = time.monotonic()
        dt = now - self._rate_t
        if dt >= 1.0:
            self.fps = self._fps_count / dt
            self.kbps = self._bytes_count * 8 / 1000 / dt
            self._rate_t, self._fps_count, self._bytes_count = now, 0, 0


class CameraHub:
    def __init__(self, configs: list[CameraConfig]):
        self.configs = configs
        self.cameras: dict[str, Camera] = {}

    def start(self, loop: asyncio.AbstractEventLoop) -> None:
        self.cameras = {c.id: Camera(c, loop) for c in self.configs}

    def get(self, cam_id: str) -> Optional[Camera]:
        return self.cameras.get(cam_id)

    def info(self) -> list[dict]:
        return [c.info() for c in self.cameras.values()]

    def shutdown(self) -> None:
        for c in self.cameras.values():
            c.shutdown()
