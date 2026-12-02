"""Teleop datagrams: fixed header, payload, 16-byte keyed MAC. Network byte order, radians, N·m, °C."""

from __future__ import annotations

import hashlib
import hmac
import struct
from dataclasses import dataclass
from typing import Optional, Sequence

MAGIC = b"MMTP"
VERSION = 1
COMMAND, STATE = 1, 2
DEADMAN = 0x01
TRIGGER = 0x02
MAC_BYTES = 16
MAX_DATAGRAM = 1200

PHASES = ("disarmed", "held", "syncing", "following", "fault")

_HEAD = struct.Struct("!4sBBBB16sQQ")
_COMMAND = struct.Struct("!Q")
_STATE = struct.Struct("!BQQI")


@dataclass(frozen=True)
class Command:
    seq: int
    sent_us: int
    deadman: bool
    echo_state_seq: int      # newest state the operator had when it read the leader; 0: none yet
    q: tuple[float, ...]
    trigger: bool = False    # the leader's trigger is pulled: press the tool on this arm


@dataclass(frozen=True)
class State:
    seq: int
    sent_us: int
    phase: str
    echo_command_seq: int    # newest accepted command; 0: none yet
    echo_sent_us: int        # that command's sent_us, on the operator's clock
    residence_us: int        # from its arrival to this packet leaving
    q: tuple[float, ...]
    dq: tuple[float, ...]
    tau: tuple[float, ...]
    temp: tuple[float, ...]
    age_ms: tuple[int, ...]  # age of each joint's encoder reading, saturating at 65535


class Channel:
    """Seals and opens the packets of one session. Each direction has its own key."""

    def __init__(self, session_id: bytes, secret: bytes):
        if len(session_id) != 16 or len(secret) != 32:
            raise ValueError("session id must be 16 bytes and the secret 32")
        self.session_id = session_id
        self._keys = {kind: hashlib.blake2s(session_id, key=secret, person=person).digest()
                      for kind, person in ((COMMAND, b"mm-cmd"), (STATE, b"mm-state"))}

    def _mac(self, kind: int, body: bytes) -> bytes:
        return hashlib.blake2s(body, key=self._keys[kind], digest_size=MAC_BYTES).digest()

    def _seal(self, kind: int, flags: int, joints: int, seq: int, sent_us: int, payload: bytes) -> bytes:
        body = _HEAD.pack(MAGIC, VERSION, kind, joints, flags, self.session_id, seq, sent_us) + payload
        return body + self._mac(kind, body)

    def _open(self, kind: int, data: bytes):
        if not _HEAD.size + MAC_BYTES <= len(data) <= MAX_DATAGRAM:
            return None
        body, mac = data[:-MAC_BYTES], data[-MAC_BYTES:]
        magic, version, got, joints, flags, session, seq, sent_us = _HEAD.unpack_from(body)
        if (magic, version, got, session) != (MAGIC, VERSION, kind, self.session_id):
            return None
        if not hmac.compare_digest(mac, self._mac(kind, body)):
            return None
        return joints, flags, seq, sent_us, body[_HEAD.size:]

    def seal_command(self, c: Command) -> bytes:
        payload = _COMMAND.pack(c.echo_state_seq) + struct.pack(f"!{len(c.q)}f", *c.q)
        return self._seal(COMMAND, (DEADMAN if c.deadman else 0) | (TRIGGER if c.trigger else 0), len(c.q), c.seq, c.sent_us, payload)

    def open_command(self, data: bytes) -> Optional[Command]:
        opened = self._open(COMMAND, data)
        if opened is None:
            return None
        joints, flags, seq, sent_us, payload = opened
        if len(payload) != _COMMAND.size + 4 * joints:
            return None
        return Command(seq, sent_us, bool(flags & DEADMAN), _COMMAND.unpack_from(payload)[0],
                       struct.unpack_from(f"!{joints}f", payload, _COMMAND.size), bool(flags & TRIGGER))

    def seal_state(self, s: State) -> bytes:
        n = len(s.q)
        payload = (_STATE.pack(PHASES.index(s.phase), s.echo_command_seq, s.echo_sent_us, s.residence_us)
                   + struct.pack(f"!{4 * n}f", *s.q, *s.dq, *s.tau, *s.temp) + struct.pack(f"!{n}H", *s.age_ms))
        return self._seal(STATE, 0, n, s.seq, s.sent_us, payload)

    def open_state(self, data: bytes) -> Optional[State]:
        opened = self._open(STATE, data)
        if opened is None:
            return None
        n, _, seq, sent_us, payload = opened
        if len(payload) != _STATE.size + 18 * n:
            return None
        phase, echo_seq, echo_us, residence = _STATE.unpack_from(payload)
        if phase >= len(PHASES):
            return None
        f = struct.unpack_from(f"!{4 * n}f", payload, _STATE.size)
        age = struct.unpack_from(f"!{n}H", payload, _STATE.size + 16 * n)
        return State(seq, sent_us, PHASES[phase], echo_seq, echo_us, residence,
                     f[:n], f[n:2 * n], f[2 * n:3 * n], f[3 * n:], age)


def saturate_ms(ages_s: Sequence[float]) -> tuple[int, ...]:
    return tuple(int(min(65535.0, max(0.0, a * 1000.0))) if a == a else 65535 for a in ages_s)
