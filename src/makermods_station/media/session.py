"""One WebRTC viewer: ICE-lite and DTLS-SRTP on a single UDP socket bound to one address.

GStreamer's webrtcbin needs libnice's elements, which the site machine lacks, and libnice would also
gather candidates on every interface. This uses the same RTP and DTLS elements without either.
"""

from __future__ import annotations

import hashlib
import logging
import os
import secrets
import select
import socket
import ssl
import threading
import time
from dataclasses import dataclass

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gio, Gst  # noqa: E402

from . import rtcp, stun  # noqa: E402
from .bitrate import BitrateController, SendBudget  # noqa: E402
from .capture import Camera  # noqa: E402
from .rtp import with_zero_playout_delay  # noqa: E402
from .sdp import Offer, Track, Transport, build_answer  # noqa: E402

log = logging.getLogger(__name__)

RTP_MTU = 1100
RTX_HISTORY_MS = 500
CONSENT_TIMEOUT = 10.0
MAX_QUEUED_FRAMES = 3
PIPELINE = """
rtpsession name=rtp rtp-profile=avpf
rtpfunnel name=mux ! rtp.send_rtp_sink
dtlssrtpenc name=encrypt connection-id={id} is-client=false rtp-sync=false ! multiudpsink name=network
    sync=false async=false close-socket=false auto-multicast=false
rtp.send_rtp_src ! encrypt.rtp_sink_0
rtp.send_rtcp_src ! valve name=rtcp_gate drop=true ! encrypt.rtcp_sink_0
socketsrc name=incoming ! dtlssrtpdec name=decrypt connection-id={id}
decrypt.rtcp_src ! rtp.recv_rtcp_sink
decrypt.rtp_src ! fakesink sync=false async=false
"""
TRACK = """
appsrc name=frames_{i} is-live=true format=time
    caps=video/x-h264,stream-format=byte-stream,alignment=au
! rtph264pay name=pay_{i} pt={pt} ssrc={ssrc} mtu={mtu} timestamp-offset=0 aggregate-mode=zero-latency
! {link}
! rtprtxsend name=rtx_{i} max-size-time={history} max-size-packets=0 ! mux.
"""
EXTEND = """appsink name=plain_{i} buffer-list=true emit-signals=true sync=false async=false
appsrc name=extended_{i} is-live=true format=time"""


@dataclass
class Lane:
    camera: Camera
    track: Track
    source: object = None
    rtx: object = None
    needs_keyframe: bool = True
    sent_frames: int = 0
    held_frames: int = 0
    sent_bytes: int = 0
    loss: float = 0.0
    keyframe_requests: int = 0


def certificate_fingerprint(pem: str) -> str:
    end = pem.index("-----END CERTIFICATE-----") + len("-----END CERTIFICATE-----")
    der = ssl.PEM_cert_to_DER_cert(pem[pem.index("-----BEGIN CERTIFICATE-----"):end])
    return ":".join(f"{byte:02X}" for byte in hashlib.sha256(der).digest())


class ViewerSession:
    def __init__(self, offer: Offer, cameras: list[Camera], host: str, port: int,
                 bitrate: int, min_bitrate: int, max_total: int, immediate: bool):
        self.id = secrets.token_hex(8)
        self._offer = offer
        self._ufrag, self._password = secrets.token_hex(4), secrets.token_hex(16)
        self._budget = SendBudget(max_total)
        self._controller = BitrateController(bitrate, min_bitrate)
        self._cameras = cameras
        self._immediate = immediate and offer.playout_delay_id is not None
        self._peer: tuple[str, int] | None = None
        self._last_consent = time.monotonic()
        self._ready = False
        self._closed = threading.Event()
        self._rtt: float | None = None
        self._reports: list[rtcp.ReceiverReport] = []
        self._nacks = 0
        self._refused_retransmissions = 0
        self._lanes = {camera.name: Lane(camera, Track(camera.name, *self._new_ssrcs())) for camera in cameras}

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind((host, port))
        except OSError:
            self._socket.close()
            raise
        self._gio_socket = Gio.Socket.new_from_fd(os.dup(self._socket.fileno()))
        # Feeding dtlssrtpdec from Python with appsrc.push-buffer corrupted buffers inside GStreamer 1.20.3's
        # srtpdec, probably because Python still held a reference. A socket pair lets GStreamer allocate them.
        self._to_decrypt, decrypt_end = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self._to_decrypt.setblocking(False)
        self._decrypt_socket = Gio.Socket.new_from_fd(decrypt_end.detach())
        self._pipeline = self._build_pipeline()
        self._network = self._pipeline.get_by_name("network")
        self._decrypt = self._pipeline.get_by_name("decrypt")
        self._pipeline.set_state(Gst.State.PLAYING)
        fingerprint = certificate_fingerprint(self._decrypt.get_property("pem"))
        self.answer = build_answer(offer, Transport(host, port, self._ufrag, self._password, fingerprint),
                                   [lane.track for lane in self._lanes.values()], self._immediate)
        self._thread = threading.Thread(target=self._receive, name="viewer", daemon=True)
        self._thread.start()

    @staticmethod
    def _new_ssrcs() -> tuple[int, int]:
        return 1 + secrets.randbelow(0x7FFFFFFF), 0x80000000 + secrets.randbelow(0x7FFFFFFF)

    @property
    def active(self) -> bool:
        return not self._closed.is_set()

    def _build_pipeline(self):
        tracks = (TRACK.format(i=i, pt=self._offer.h264_pt, ssrc=lane.track.ssrc, mtu=RTP_MTU,
                               history=RTX_HISTORY_MS,
                               link=EXTEND.format(i=i) if self._immediate else "identity silent=true") for i, lane in enumerate(self._lanes.values()))
        pipeline = Gst.parse_launch(PIPELINE.format(id=f"viewer-{self.id}") + "".join(tracks))
        for i, lane in enumerate(self._lanes.values()):
            lane.source = pipeline.get_by_name(f"frames_{i}")
            lane.rtx = pipeline.get_by_name(f"rtx_{i}")
            lane.rtx.set_property("payload-type-map", _uint_map(self._offer.h264_pt, self._offer.rtx_pt))
            lane.rtx.set_property("ssrc-map", _uint_map(lane.track.ssrc, lane.track.rtx_ssrc))
            lane.rtx.get_static_pad("src").add_probe(Gst.PadProbeType.EVENT_UPSTREAM, self._on_upstream_event)
            if self._immediate:
                pipeline.get_by_name(f"plain_{i}").connect(
                    "new-sample", self._on_packets, pipeline.get_by_name(f"extended_{i}"))
        pipeline.get_by_name("network").set_property("socket", self._gio_socket)
        pipeline.get_by_name("incoming").set_property("socket", self._decrypt_socket)
        pipeline.get_by_name("encrypt").connect("on-key-set", self._on_key_set)
        pipeline.get_by_name("decrypt").get_static_pad("rtcp_src").add_probe(
            Gst.PadProbeType.BUFFER, self._on_rtcp)
        # With base time 0 running time is CLOCK_MONOTONIC, so every RTP timestamp states its capture time.
        pipeline.use_clock(Gst.SystemClock.obtain())
        pipeline.set_start_time(Gst.CLOCK_TIME_NONE)
        pipeline.set_base_time(0)
        return pipeline

    def send(self, camera: Camera, frame: bytes, captured_at: int, keyframe: bool) -> None:
        if not self._ready or self._closed.is_set():
            return
        lane = self._lanes[camera.name]
        if lane.needs_keyframe and not keyframe:
            lane.held_frames += 1
            return
        congested = lane.source.get_property("current-level-buffers") >= MAX_QUEUED_FRAMES
        if congested or not self._budget.admit_frame(len(frame), time.monotonic()):
            lane.held_frames += 1
            lane.needs_keyframe = True
            camera.request_keyframe()
            return
        lane.needs_keyframe = False
        buffer = Gst.Buffer.new_wrapped(frame)
        buffer.pts = buffer.dts = captured_at
        lane.source.emit("push-buffer", buffer)
        lane.sent_frames += 1
        lane.sent_bytes += len(frame)

    def _on_packets(self, sink, source):
        sample = sink.emit("pull-sample")
        batch = sample.get_buffer_list()
        plain = [batch.get(i) for i in range(batch.length())] if batch else [sample.get_buffer()]
        if source.get_property("caps") is None:
            source.set_property("caps", sample.get_caps())
        extended = Gst.BufferList.new()
        for packet in plain:
            data = packet.extract_dup(0, packet.get_size())
            buffer = Gst.Buffer.new_wrapped(with_zero_playout_delay(data, self._offer.playout_delay_id))
            buffer.pts, buffer.dts = packet.pts, packet.dts
            extended.insert(-1, buffer)
        source.emit("push-buffer-list", extended)
        return Gst.FlowReturn.OK

    def stats(self) -> dict:
        return {"id": self.id, "connected": self._ready and self.active, "rtt_ms": _milliseconds(self._rtt),
                "bitrate": self._controller.bitrate, "nacks": self._nacks,
                "refused_retransmissions": self._refused_retransmissions,
                "wire_bytes": self._network.get_property("bytes-served") if self.active else None,
                "cameras": {name: {"sent_frames": lane.sent_frames, "held_frames": lane.held_frames,
                                   "sent_bytes": lane.sent_bytes, "reported_loss": lane.loss,
                                   "keyframe_requests": lane.keyframe_requests,
                                   "rtx_requests": lane.rtx.get_property("num-rtx-requests"),
                                   "rtx_packets": lane.rtx.get_property("num-rtx-packets")}
                            for name, lane in self._lanes.items()}}

    def close(self) -> None:
        self._closed.set()
        self._ready = False
        if threading.current_thread() is not self._thread:
            self._thread.join(3)
        self._pipeline.set_state(Gst.State.NULL)
        self._gio_socket.close()
        self._decrypt_socket.close()
        self._to_decrypt.close()
        self._socket.close()

    def _receive(self) -> None:
        next_tick = time.monotonic() + 1
        while not self._closed.is_set():
            readable, _, _ = select.select([self._socket], [], [], 0.2)
            if readable:
                try:
                    packet, address = self._socket.recvfrom(2048)
                except OSError:
                    continue
                self._on_packet(packet, address)
            now = time.monotonic()
            if now - self._last_consent > CONSENT_TIMEOUT:
                log.info("viewer %s went silent", self.id)
                self._ready = False
                self._closed.set()
            elif now >= next_tick:
                next_tick = now + 1
                self._adapt()

    def _on_packet(self, packet: bytes, address: tuple[str, int]) -> None:
        if stun.is_stun(packet):
            request = stun.parse_binding_request(packet, f"{self._ufrag}:{self._offer.ufrag}", self._password)
            if request is None:
                return
            self._last_consent = time.monotonic()
            try:
                self._socket.sendto(stun.binding_success(request, address, self._password), address)
            except OSError as error:
                log.warning("STUN reply failed: %s", error)
            if self._peer is None or (request.nominated and address != self._peer):
                self._peer = address
                self._network.set_property("clients", f"{address[0]}:{address[1]}")
        elif packet and address == self._peer:
            try:
                self._to_decrypt.send(packet)
            except OSError as error:
                log.warning("incoming packet dropped: %s", error)

    def _on_key_set(self, _encrypt) -> None:
        peer_pem = self._decrypt.get_property("peer-pem")
        if not peer_pem or certificate_fingerprint(peer_pem) != self._offer.fingerprint:
            log.error("viewer certificate does not match its offer")
            self._closed.set()
            return
        self._pipeline.get_by_name("rtcp_gate").set_property("drop", False)
        self._ready = True
        for camera in self._cameras:
            camera.request_keyframe()

    def _on_upstream_event(self, _pad, info):
        structure = info.get_event().get_structure()
        if structure is not None and structure.get_name() == "GstRTPRetransmissionRequest" \
                and not self._budget.admit_retransmission(time.monotonic()):
            self._refused_retransmissions += 1
            return Gst.PadProbeReturn.DROP
        return Gst.PadProbeReturn.OK

    def _on_rtcp(self, _pad, info):
        buffer = info.get_buffer()
        feedback = rtcp.parse_feedback(buffer.extract_dup(0, buffer.get_size()), time.time())
        self._nacks += feedback.nacks
        self._reports += feedback.reports
        for lane in self._lanes.values():
            if lane.track.ssrc in feedback.keyframe_ssrcs:
                lane.keyframe_requests += 1
                lane.camera.request_keyframe()
        return Gst.PadProbeReturn.OK

    def _adapt(self) -> None:
        reports, self._reports = self._reports, []
        by_ssrc = {report.ssrc: report for report in reports}
        losses = []
        for lane in self._lanes.values():
            report = by_ssrc.get(lane.track.ssrc)
            if report is not None:
                lane.loss = report.loss
                losses.append(report.loss)
        if not losses:
            return
        rtts = [report.rtt for report in reports if report.rtt is not None]
        self._rtt = min(rtts) if rtts else self._rtt
        bitrate = self._controller.update(sum(losses) / len(losses), min(rtts) if rtts else None)
        for camera in self._cameras:
            camera.set_bitrate(bitrate)


def _uint_map(key: int, value: int):
    return Gst.Structure.new_from_string(f"application/x-rtp-map,{key}=(uint){value}")


def _milliseconds(seconds: float | None) -> float | None:
    return None if seconds is None else round(seconds * 1000, 1)
