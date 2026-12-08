"""Bitrate adaptation and the aggregate send cap."""

from __future__ import annotations

import statistics
import threading
from collections import deque

RTX_SHARE = 0.10
ENCODER_SHARE = 0.82
PACKET_OVERHEAD = 62   # IPv4 20, UDP 8, RTP 12, SRTP tag 10, H.264 fragment 2, and room for header extensions
RTP_PAYLOAD = 1080


def per_camera_limit(max_total: int, cameras: int) -> int:
    return int(max_total * ENCODER_SHARE / cameras)


def wire_bits(frame_bytes: int) -> int:
    packets = frame_bytes // RTP_PAYLOAD + 1
    return 8 * (frame_bytes + packets * PACKET_OVERHEAD)


class SendBudget:
    """Two token buckets that together hold everything sent under the cap."""

    def __init__(self, max_total: int):
        self._video = TokenBucket(max_total * (1 - RTX_SHARE), burst_seconds=0.5)
        self._retransmissions = TokenBucket(max_total * RTX_SHARE, burst_seconds=1.0)

    def admit_frame(self, frame_bytes: int, now: float) -> bool:
        return self._video.take(wire_bits(frame_bytes), now)

    def admit_retransmission(self, now: float) -> bool:
        return self._retransmissions.take(wire_bits(RTP_PAYLOAD - 1), now)


class TokenBucket:
    def __init__(self, rate: float, burst_seconds: float):
        self._rate, self._depth = rate, rate * burst_seconds
        self._tokens = self._depth
        self._updated: float | None = None
        self._lock = threading.Lock()

    def take(self, bits: int, now: float) -> bool:
        with self._lock:
            if self._updated is not None:
                self._tokens = min(self._depth, self._tokens + max(0.0, now - self._updated) * self._rate)
            self._updated = now
            if bits > self._tokens:
                return False
            self._tokens -= bits
            return True


class BitrateController:
    """Lowers the per-camera rate on sustained loss or delay growth, and recovers slowly."""

    LOSS_LIMIT = 0.05
    RTT_GROWTH_LIMIT = 0.120
    BAD_REPORTS = 3
    DECREASE = 0.8
    INCREASE = 1.05
    RECOVERY_REPORTS = 5

    def __init__(self, target: int, minimum: int):
        self.bitrate = self._target = target
        self._minimum = min(minimum, target)
        self._rtts: deque[float] = deque(maxlen=120)
        self._bad = self._good = 0

    def update(self, loss: float, rtt: float | None) -> int:
        if rtt is not None:
            self._rtts.append(rtt)
        if loss > self.LOSS_LIMIT or self._delay_growing():
            self._bad, self._good = self._bad + 1, 0
        else:
            self._bad, self._good = 0, self._good + 1
        if self._bad >= self.BAD_REPORTS:
            self.bitrate = max(self._minimum, int(self.bitrate * self.DECREASE))
            self._bad = 0
        elif self._good >= self.RECOVERY_REPORTS:
            self.bitrate = min(self._target, int(self.bitrate * self.INCREASE))
            self._good = 0
        return self.bitrate

    def _delay_growing(self) -> bool:
        if len(self._rtts) < 5:
            return False
        # A median over five reports ignores the single RTT spikes a WiFi viewer produces.
        recent = statistics.median(list(self._rtts)[-5:])
        return recent > min(self._rtts) + self.RTT_GROWTH_LIMIT
