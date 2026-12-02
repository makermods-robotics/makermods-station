"""Read the receiver feedback that steers bitrate and keyframes."""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

SENDER_REPORT, RECEIVER_REPORT, TRANSPORT_FEEDBACK, PAYLOAD_FEEDBACK = 200, 201, 205, 206
NACK = 1
PLI, FIR = 1, 4
NTP_EPOCH_OFFSET = 2_208_988_800


@dataclass(frozen=True)
class ReceiverReport:
    ssrc: int
    loss: float
    rtt: float | None


@dataclass
class Feedback:
    reports: list[ReceiverReport] = field(default_factory=list)
    keyframe_ssrcs: set[int] = field(default_factory=set)
    nacks: int = 0


def parse_feedback(packet: bytes, unix_time: float) -> Feedback:
    feedback = Feedback()
    offset = 0
    while offset + 8 <= len(packet):
        first, kind, words = struct.unpack_from("!BBH", packet, offset)
        body = packet[offset:offset + 4 * (words + 1)]
        if first >> 6 != 2 or len(body) != 4 * (words + 1):
            break
        count = first & 0x1F
        if kind in (SENDER_REPORT, RECEIVER_REPORT):
            start = 28 if kind == SENDER_REPORT else 8
            for block in range(start, min(start + 24 * count, len(body) - 23), 24):
                feedback.reports.append(_report(body[block:block + 24], unix_time))
        elif kind == TRANSPORT_FEEDBACK and count == NACK:
            feedback.nacks += 1
        elif kind == PAYLOAD_FEEDBACK and count == PLI and len(body) >= 12:
            feedback.keyframe_ssrcs.add(struct.unpack_from("!I", body, 8)[0])
        elif kind == PAYLOAD_FEEDBACK and count == FIR:
            feedback.keyframe_ssrcs.update(struct.unpack_from("!I", body, at)[0]
                                           for at in range(12, len(body) - 7, 8))
        offset += len(body)
    return feedback


def _report(block: bytes, unix_time: float) -> ReceiverReport:
    ssrc, lost, _, _, last_sr, delay = struct.unpack("!IIIIII", block)
    rtt = None
    if last_sr:
        now = int((unix_time + NTP_EPOCH_OFFSET) * 65536) & 0xFFFFFFFF
        elapsed = (now - last_sr - delay) & 0xFFFFFFFF
        if elapsed < 10 * 65536:
            rtt = elapsed / 65536
    return ReceiverReport(ssrc, (lost >> 24) / 256, rtt)
