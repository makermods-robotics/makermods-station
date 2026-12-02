"""The STUN subset an ICE-lite endpoint needs (RFC 8445, RFC 8489)."""

from __future__ import annotations

import hashlib
import hmac
import ipaddress
import struct
import zlib
from dataclasses import dataclass

MAGIC_COOKIE = 0x2112A442
BINDING_REQUEST = 0x0001
BINDING_SUCCESS = 0x0101
USERNAME = 0x0006
MESSAGE_INTEGRITY = 0x0008
XOR_MAPPED_ADDRESS = 0x0020
USE_CANDIDATE = 0x0025
FINGERPRINT = 0x8028
FINGERPRINT_XOR = 0x5354554E
HEADER = struct.Struct("!HHI12s")


@dataclass(frozen=True)
class BindingRequest:
    transaction: bytes
    nominated: bool


def is_stun(packet: bytes) -> bool:
    return len(packet) >= HEADER.size and packet[0] < 4


def _attribute(kind: int, value: bytes) -> bytes:
    return struct.pack("!HH", kind, len(value)) + value + bytes(-len(value) % 4)


def _integrity(message: bytes, password: str) -> bytes:
    length = struct.pack("!H", len(message) - HEADER.size + 24)
    return hmac.new(password.encode(), message[:2] + length + message[4:], hashlib.sha1).digest()


def parse_binding_request(packet: bytes, username: str, password: str) -> BindingRequest | None:
    """The request, or None when it is malformed or not signed with this session's credentials."""
    if not is_stun(packet):
        return None
    kind, length, cookie, transaction = HEADER.unpack_from(packet)
    if kind != BINDING_REQUEST or cookie != MAGIC_COOKIE or length != len(packet) - HEADER.size:
        return None
    presented_username = None
    nominated = False
    offset = HEADER.size
    while offset + 4 <= len(packet):
        attribute, size = struct.unpack_from("!HH", packet, offset)
        value = packet[offset + 4:offset + 4 + size]
        if len(value) != size:
            return None
        if attribute == USERNAME:
            presented_username = value
        elif attribute == USE_CANDIDATE:
            nominated = True
        elif attribute == MESSAGE_INTEGRITY:
            signed = hmac.compare_digest(value, _integrity(packet[:offset], password))
            if signed and presented_username == username.encode():
                return BindingRequest(transaction, nominated)
            return None
        offset += 4 + size + (-size % 4)
    return None


def binding_success(request: BindingRequest, address: tuple[str, int], password: str) -> bytes:
    host, port = address
    mapped = struct.pack("!BBHI", 0, 1, port ^ (MAGIC_COOKIE >> 16),
                         int(ipaddress.IPv4Address(host)) ^ MAGIC_COOKIE)
    body = _attribute(XOR_MAPPED_ADDRESS, mapped)
    message = HEADER.pack(BINDING_SUCCESS, len(body), MAGIC_COOKIE, request.transaction) + body
    message += _attribute(MESSAGE_INTEGRITY, _integrity(message, password))
    message = message[:2] + struct.pack("!H", len(message) - HEADER.size + 8) + message[4:]
    return message + _attribute(FINGERPRINT, struct.pack("!I", zlib.crc32(message) ^ FINGERPRINT_XOR))
