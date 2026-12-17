"""The direct path to the headset page: a WebRTC data channel between the headset's browser and this computer.

Each message is one packet that is never resent and may arrive out of order, so a lost packet does not hold up the
ones behind it as it does on the page's WebSocket. The page offers the channel over that WebSocket and this
computer answers on it; no server outside the two takes part, so they must be able to reach each other directly.
"""

from __future__ import annotations

import asyncio
import ipaddress
import logging
import re
import threading
from typing import Callable, Optional

log = logging.getLogger("makermods_station.teleop.rtc")

ANSWER_S = 10.0
BACKLOG = 16384            # bytes waiting on the channel beyond which a message is dropped, not queued

_CANDIDATE = re.compile(r"^a=candidate:\S+ \d+ \S+ \d+ (\S+) \d+ typ .*\r?\n", re.MULTILINE)


def reachable(offer: str, address: Optional[str]) -> str:
    """The page's offer with only ``address``, where the page's WebSocket came from, as a place to reach it.

    A browser names its own address as ``<random>.local``, to be looked up by multicast, which many Wi-Fi networks
    do not carry: those names become ``address``. Any other address is dropped, so an offer cannot make this
    computer send packets elsewhere. A socket that arrives through ``adb reverse`` tells nothing, and the offer is
    left as it is.
    """
    if address is None or ipaddress.ip_address(address).is_loopback:
        return offer

    def kept(candidate: re.Match) -> str:
        host = candidate[1]
        if host.lower().endswith(".local"):
            return candidate[0].replace(host, address, 1)
        try:
            return candidate[0] if ipaddress.ip_address(host) == ipaddress.ip_address(address) else ""
        except ValueError:
            return ""
    return _CANDIDATE.sub(kept, offer)


class Peer:
    """One page's data channel. ``send`` may be called from any thread and never waits."""

    def __init__(self, loop: asyncio.AbstractEventLoop, connection):
        self.loop, self.connection = loop, connection
        self.channel = None

    @property
    def open(self) -> bool:
        channel = self.channel
        return channel is not None and channel.readyState == "open" and self.connection.connectionState == "connected"

    def send(self, text: str) -> None:
        self.loop.call_soon_threadsafe(self._send, text)

    def _send(self, text: str) -> None:
        if self.open and self.channel.bufferedAmount < BACKLOG:
            self.channel.send(text)

    def close(self) -> None:
        if not self.loop.is_closed():
            asyncio.run_coroutine_threadsafe(self.connection.close(), self.loop)


class Direct:
    """Answers pages' offers. Its channels run on one event loop in a thread of their own."""

    def __init__(self):
        import aiortc   # noqa: F401   fail here, not at the first offer, when it is not installed
        self.loop = asyncio.new_event_loop()
        self.connections: set = set()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True, name="quest-direct")
        self.thread.start()

    def answer(self, offer: str, address: Optional[str], on_message: Callable[[str], None]) -> tuple[str, Peer]:
        """The answer to a page's offer and the peer its messages will arrive on. ``on_message`` runs on the
        channel's thread."""
        answering = asyncio.run_coroutine_threadsafe(self._answer(offer, address, on_message), self.loop)
        try:
            return answering.result(ANSWER_S)
        except BaseException:
            answering.cancel()
            raise

    async def _answer(self, offer: str, address: Optional[str], on_message) -> tuple[str, Peer]:
        from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

        # No servers: aiortc would otherwise ask a public one for this computer's address on the internet.
        connection = RTCPeerConnection(RTCConfiguration(iceServers=[]))
        peer = Peer(self.loop, connection)
        self.connections.add(connection)

        @connection.on("datachannel")
        def opened(channel) -> None:
            peer.channel = channel
            channel.on("message", lambda message: isinstance(message, str) and on_message(message))

        @connection.on("connectionstatechange")
        def changed() -> None:
            log.info("direct path to the headset page: %s", connection.connectionState)
            if connection.connectionState == "closed":
                self.connections.discard(connection)

        try:
            await connection.setRemoteDescription(RTCSessionDescription(reachable(offer, address), "offer"))
            await connection.setLocalDescription(await connection.createAnswer())
        except BaseException:       # a caller that stopped waiting cancels this: nobody would own the connection
            await connection.close()
            raise
        return connection.localDescription.sdp, peer

    def close(self) -> None:
        async def close_all() -> None:
            await asyncio.gather(*(c.close() for c in list(self.connections)), return_exceptions=True)
        try:
            asyncio.run_coroutine_threadsafe(close_all(), self.loop).result(ANSWER_S)
        except Exception as e:
            log.warning("closing the direct paths: %r", e)
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(ANSWER_S)
        if not self.loop.is_running():
            self.loop.close()
