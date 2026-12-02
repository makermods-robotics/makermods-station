"""The RTP header extension that tells the browser to show each frame as soon as it can decode it."""

from __future__ import annotations

PLAYOUT_DELAY_URI = "http://www.webrtc.org/experiments/rtp-hdrext/playout-delay"
EXTENSION_FLAG = 0x10


def with_zero_playout_delay(packet: bytes, extension_id: int) -> bytes:
    """Insert playout-delay min=0 max=0 as a one-byte-header extension (RFC 8285)."""
    if packet[0] & EXTENSION_FLAG:
        raise ValueError("packet already has a header extension")
    header_size = 12 + 4 * (packet[0] & 0x0F)
    extension = bytes((0xBE, 0xDE, 0, 1, extension_id << 4 | 2, 0, 0, 0))
    return bytes((packet[0] | EXTENSION_FLAG,)) + packet[1:header_size] + extension + packet[header_size:]
