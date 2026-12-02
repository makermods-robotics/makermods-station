"""Read a browser's receive-only WebRTC offer and write the ICE-lite answer."""

from __future__ import annotations

import re
from dataclasses import dataclass

from .rtp import PLAYOUT_DELAY_URI

RTPMAP = re.compile(r"^a=rtpmap:(\d+) ([^/]+)/(\d+)")
FMTP = re.compile(r"^a=fmtp:(\d+) (.+)$")
CONSTRAINED_BASELINE = re.compile(r"^42[ec]0", re.IGNORECASE)


class OfferError(ValueError):
    pass


@dataclass(frozen=True)
class Offer:
    ufrag: str
    password: str
    fingerprint: str
    mids: tuple[str, ...]
    h264_pt: int
    rtx_pt: int
    playout_delay_id: int | None


@dataclass(frozen=True)
class Track:
    name: str
    ssrc: int
    rtx_ssrc: int


@dataclass(frozen=True)
class Transport:
    host: str
    port: int
    ufrag: str
    password: str
    fingerprint: str


def _value(lines: list[str], prefix: str) -> str:
    for line in lines:
        if line.startswith(prefix):
            return line[len(prefix):].strip()
    raise OfferError(f"offer has no {prefix}")


def _payload_types(section: list[str]) -> tuple[int, int]:
    codecs: dict[int, str] = {}
    parameters: dict[int, dict[str, str]] = {}
    for line in section:
        if match := RTPMAP.match(line):
            codecs[int(match[1])] = match[2].upper()
        elif match := FMTP.match(line):
            pairs = (item.strip().partition("=") for item in match[2].split(";"))
            parameters[int(match[1])] = {key: value for key, _, value in pairs}
    for pt, codec in codecs.items():
        options = parameters.get(pt, {})
        if codec != "H264" or options.get("packetization-mode") != "1" or \
                not CONSTRAINED_BASELINE.match(options.get("profile-level-id", "")):
            continue
        for rtx_pt, rtx_codec in codecs.items():
            if rtx_codec == "RTX" and parameters.get(rtx_pt, {}).get("apt") == str(pt):
                return pt, rtx_pt
    raise OfferError("offer has no constrained-baseline H.264 with retransmission")


def _playout_delay_id(section: list[str]) -> int | None:
    for line in section:
        match = re.match(r"^a=extmap:(\d+) (\S+)$", line)
        # Only ids up to 14 fit the one-byte extension header.
        if match and match[2] == PLAYOUT_DELAY_URI and 1 <= int(match[1]) <= 14:
            return int(match[1])
    return None


def parse_offer(text: str) -> Offer:
    lines = text.splitlines()
    starts = [i for i, line in enumerate(lines) if line.startswith("m=")]
    sections = [lines[a:b] for a, b in zip(starts, starts[1:] + [len(lines)])]
    if not sections or any(not section[0].startswith("m=video ") for section in sections):
        raise OfferError("offer must hold only video sections")
    algorithm, _, digest = _value(lines, "a=fingerprint:").partition(" ")
    if algorithm.lower() != "sha-256":
        raise OfferError("offer must use a sha-256 fingerprint")
    h264_pt, rtx_pt = _payload_types(sections[0])
    return Offer(ufrag=_value(lines, "a=ice-ufrag:"), password=_value(lines, "a=ice-pwd:"),
                 fingerprint=digest.strip().upper(), mids=tuple(_value(s, "a=mid:") for s in sections),
                 h264_pt=h264_pt, rtx_pt=rtx_pt, playout_delay_id=_playout_delay_id(sections[0]))


def build_answer(offer: Offer, transport: Transport, tracks: list[Track],
                 immediate: bool) -> str:
    if len(offer.mids) != len(tracks):
        raise OfferError(f"offer has {len(offer.mids)} video sections for {len(tracks)} cameras")
    pt, rtx = offer.h264_pt, offer.rtx_pt
    lines = ["v=0", f"o=- 1 1 IN IP4 {transport.host}", "s=-", "t=0 0", "a=ice-lite",
             f"a=group:BUNDLE {' '.join(offer.mids)}", "a=msid-semantic: WMS *"]
    for mid, track in zip(offer.mids, tracks):
        lines += [
            f"m=video {transport.port} UDP/TLS/RTP/SAVPF {pt} {rtx}",
            f"c=IN IP4 {transport.host}",
            f"a=mid:{mid}",
            "a=sendonly",
            "a=rtcp-mux",
            f"a=ice-ufrag:{transport.ufrag}",
            f"a=ice-pwd:{transport.password}",
            f"a=fingerprint:sha-256 {transport.fingerprint}",
            "a=setup:passive",
            f"a=candidate:1 1 udp 2130706431 {transport.host} {transport.port} typ host",
            "a=end-of-candidates",
            f"a=rtpmap:{pt} H264/90000",
            f"a=fmtp:{pt} level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f",
            f"a=rtcp-fb:{pt} nack",
            f"a=rtcp-fb:{pt} nack pli",
            f"a=rtcp-fb:{pt} ccm fir",
            f"a=rtpmap:{rtx} rtx/90000",
            f"a=fmtp:{rtx} apt={pt}",
            *([f"a=extmap:{offer.playout_delay_id} {PLAYOUT_DELAY_URI}"] if immediate else []),
            f"a=msid:{track.name} {track.name}",
            f"a=ssrc-group:FID {track.ssrc} {track.rtx_ssrc}",
            f"a=ssrc:{track.ssrc} cname:{track.name}",
            f"a=ssrc:{track.rtx_ssrc} cname:{track.name}",
        ]
    return "\r\n".join(lines) + "\r\n"
