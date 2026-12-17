"""One USB camera as H.264, encoded in hardware where there is an encoder, restarted whenever it fails or returns."""

from __future__ import annotations

import logging
import threading
import time
from collections import deque
from typing import Callable

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstVideo", "1.0")
from gi.repository import Gst, GstVideo  # noqa: E402

from .devices import ExposureGuard, capture_node  # noqa: E402
from .options import CameraSpec  # noqa: E402

log = logging.getLogger(__name__)

LEAKY_QUEUE = "queue leaky=downstream max-size-buffers=1 max-size-bytes=0 max-size-time=0"
# Keyframes come from the staggered timer in _watch, so the encoders' own intervals are out of the way.
JETSON = f"""
nvv4l2decoder mjpeg=1 ! nvvidconv ! video/x-raw(memory:NVMM),format=NV12
! {LEAKY_QUEUE} ! nvv4l2h264enc name=encoder bitrate={{bitrate}} control-rate=1 profile=0 preset-level=1
    num-B-Frames=0 num-Ref-Frames=1 insert-sps-pps=true iframeinterval=100000 idrinterval=100000
    maxperf-enable=true vbv-size={{vbv}}
"""
# Some Jetson modules, such as the Orin Nano, have no H.264 encoder. About 30% of a core per camera there.
SOFTWARE = f"""
jpegdec ! videoconvert ! video/x-raw,format=I420
! {LEAKY_QUEUE} ! x264enc name=encoder bitrate={{kilobits}} tune=zerolatency speed-preset=ultrafast threads=1
    bframes=0 key-int-max=100000 vbv-buf-capacity={{vbv_ms}}
! video/x-h264,profile=constrained-baseline
"""
PIPELINE = f"""
v4l2src name=source device={{node}} ! image/jpeg,width=640,height=480,framerate=30/1
! {LEAKY_QUEUE} ! {{coder}}
! h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au
! appsink name=frames sync=false async=false emit-signals=true max-buffers=4
"""
KEYFRAME_PERIOD = 1.0
KEYFRAME_MIN_GAP = 0.25
START_TIMEOUT = 8.0
FRAME_TIMEOUT = 2.0
RETRY_PERIOD = 1.0
VBV_SECONDS = 0.25


class RateMeter:
    def __init__(self, window: float = 5.0):
        self._window = window
        self._times: deque[float] = deque()
        self.total = 0

    def mark(self, now: float) -> None:
        self._times.append(now)
        self.total += 1
        while now - self._times[0] > self._window:
            self._times.popleft()

    def rate(self, now: float) -> float:
        return sum(1 for at in list(self._times) if now - at <= self._window) / self._window


class Camera:
    """Delivers (camera, H.264 access unit, CLOCK_MONOTONIC capture time in ns, is keyframe)."""

    def __init__(self, spec: CameraSpec, slot: float, bitrate: int, exposure: ExposureGuard | None,
                 deliver: Callable[["Camera", bytes, int, bool], None]):
        self.name, self._spec, self._slot = spec.name, spec, slot
        self._bitrate, self._exposure, self._deliver = bitrate, exposure, deliver
        self._stop = threading.Event()
        self._keyframe_wanted = threading.Event()
        self._last_keyframe = 0.0
        self._thread = threading.Thread(target=self._run, name=f"camera-{spec.name}", daemon=True)
        self._captured, self._encoded = RateMeter(), RateMeter()
        self._encode_ages: deque[float] = deque(maxlen=150)
        self._capture_ages: deque[float] = deque(maxlen=150)
        self._last_frame = 0.0
        self._last_sequence: int | None = None
        self._sensor_drops = 0
        self._restarts = 0
        self._status = "starting"

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def join(self, timeout: float) -> bool:
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def request_keyframe(self) -> None:
        self._keyframe_wanted.set()

    def set_bitrate(self, bitrate: int) -> None:
        self._bitrate = bitrate

    def stats(self) -> dict:
        now = time.monotonic()
        return {"name": self.name, "status": self._status, "bitrate": self._bitrate, "restarts": self._restarts,
                "captured": self._captured.total, "encoded": self._encoded.total,
                "captured_fps": self._captured.rate(now), "encoded_fps": self._encoded.rate(now),
                "sensor_drops": self._sensor_drops,
                "first_packet_to_captured_ms": _median(self._capture_ages),
                "first_packet_to_encoded_ms": _median(self._encode_ages)}

    def _run(self) -> None:
        failure = None
        while not self._stop.is_set():
            node = capture_node(self._spec.usb_path)
            if node is None:
                self._status = "unplugged"
            else:
                try:
                    self._stream(node)
                except Exception as error:
                    if str(error) != failure:
                        log.warning("camera %s: %s", self.name, error)
                    failure = str(error)
                    self._status = f"failed: {error}"
                    self._restarts += 1
            self._stop.wait(RETRY_PERIOD)
        self._status = "stopped"

    def _stream(self, node: str) -> None:
        if self._exposure is not None:
            self._exposure.force_full_rate(self._spec.usb_path, node)
        bitrate = self._bitrate
        hardware = Gst.ElementFactory.find("nvv4l2h264enc") is not None
        coder = (JETSON if hardware else SOFTWARE).format(
            bitrate=bitrate, vbv=int(bitrate * VBV_SECONDS), kilobits=bitrate // 1000, vbv_ms=int(VBV_SECONDS * 1000))
        pipeline = Gst.parse_launch(PIPELINE.format(node=node, coder=coder))
        pipeline.use_clock(Gst.SystemClock.obtain())
        self._last_sequence = None
        self._status = "starting"
        pipeline.get_by_name("source").get_static_pad("src").add_probe(
            Gst.PadProbeType.BUFFER, self._on_captured, pipeline)
        pipeline.get_by_name("frames").connect("new-sample", self._on_encoded, pipeline)
        try:
            if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError(_error_text(pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)))
            self._watch(pipeline, hardware, bitrate)
        finally:
            pipeline.set_state(Gst.State.NULL)

    def _watch(self, pipeline, hardware: bool, bitrate: int) -> None:
        bus, encoder = pipeline.get_bus(), pipeline.get_by_name("encoder")
        started = time.monotonic()
        next_keyframe = _next_slot(started, self._slot)
        while not self._stop.is_set():
            message = bus.timed_pop_filtered(20 * Gst.MSECOND, Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if message is not None:
                raise RuntimeError(_error_text(message))
            now = time.monotonic()
            # The Jetson encoder segfaults when it is controlled before its first frame has opened the hardware.
            if self._last_frame <= started:
                if now - started > START_TIMEOUT:
                    raise RuntimeError("no first frame")
                continue
            if now - self._last_frame > FRAME_TIMEOUT:
                raise RuntimeError("frames stopped")
            if self._bitrate != bitrate:
                bitrate = self._bitrate
                encoder.set_property("bitrate", bitrate if hardware else bitrate // 1000)
            wanted = self._keyframe_wanted.is_set() and now - self._last_keyframe >= KEYFRAME_MIN_GAP
            if now >= next_keyframe or wanted:
                self._keyframe_wanted.clear()
                self._last_keyframe = now
                next_keyframe = _next_slot(now, self._slot)
                if hardware:
                    encoder.emit("force-IDR")
                else:
                    encoder.get_static_pad("src").send_event(
                        GstVideo.video_event_new_upstream_force_key_unit(Gst.CLOCK_TIME_NONE, True, 0))

    def _on_captured(self, _pad, info, pipeline):
        buffer = info.get_buffer()
        now = time.monotonic()
        self._captured.mark(now)
        self._capture_ages.append(now * 1000 - (pipeline.get_base_time() + buffer.pts) / 1e6)
        if self._last_sequence is not None and buffer.offset > self._last_sequence + 1:
            self._sensor_drops += buffer.offset - self._last_sequence - 1
        self._last_sequence = buffer.offset
        return Gst.PadProbeReturn.OK

    def _on_encoded(self, sink, pipeline):
        sample = sink.emit("pull-sample")
        buffer = sample.get_buffer()
        now = time.monotonic()
        # x264enc starts its timestamps at 1000 hours and says so in the segment.
        captured_at = pipeline.get_base_time() + sample.get_segment().to_running_time(Gst.Format.TIME, buffer.pts)
        self._last_frame = now
        self._status = "live"
        self._encoded.mark(now)
        self._encode_ages.append(now * 1000 - captured_at / 1e6)
        # A byte copy: retransmission history would otherwise pin the encoder's few output buffers.
        self._deliver(self, buffer.extract_dup(0, buffer.get_size()), captured_at,
                      not buffer.has_flags(Gst.BufferFlags.DELTA_UNIT))
        return Gst.FlowReturn.OK


def _next_slot(now: float, slot: float) -> float:
    return (now - slot) // KEYFRAME_PERIOD * KEYFRAME_PERIOD + KEYFRAME_PERIOD + slot


def _median(values) -> float | None:
    ordered = sorted(list(values))
    return round(ordered[len(ordered) // 2], 1) if ordered else None


def _error_text(message) -> str:
    if message is None:
        return "pipeline did not start"
    if message.type == Gst.MessageType.EOS:
        return "stream ended"
    return message.parse_error()[0].message
