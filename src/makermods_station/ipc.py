"""Worker <-> API link: newline-delimited JSON over a Unix socket.

The worker is the server. A client sends ``{"id": n, "cmd": "...", "args": {...}}`` and gets
``{"type": "reply", "id": n, "ok": true, "data": ...}`` or ``{"type": "reply", "id": n, "ok": false,
"code": 409, "error": "..."}``. The worker also pushes ``{"type": "sample", ...}`` every loop and
``{"type": "status", ...}`` on every change. The server never blocks on a slow client: samples
are dropped while its buffer is full, and a client that stops reading entirely is disconnected.
The API's client sends ``{"cmd": "heartbeat"}`` (no reply) every HEARTBEAT_S; a run stops when
those stop coming (station.api_grace_s).
"""

from __future__ import annotations

import asyncio
import errno
import itertools
import json
import logging
import os
import selectors
import socket
from pathlib import Path
from typing import Any, Callable, Optional

log = logging.getLogger(__name__)

SAMPLE_BACKLOG = 64 * 1024        # bytes queued for a client above which samples are dropped
MAX_BACKLOG = 4 * 1024 * 1024     # above which the client is disconnected
MAX_LINE = 1024 * 1024
HEARTBEAT_S = 0.5


def encode(obj: Any) -> bytes:
    return json.dumps(obj, separators=(",", ":"), allow_nan=False).encode() + b"\n"


class _Conn:
    def __init__(self, sock: socket.socket):
        self.sock = sock
        self.inbuf = bytearray()
        self.outbuf = bytearray()


class Server:
    def __init__(self, path: Path):
        self.path = Path(path)
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.bind(str(self.path))
        os.chmod(self.path, 0o600)
        self.sock.listen(8)
        self.sock.setblocking(False)
        self.sel = selectors.DefaultSelector()
        self.sel.register(self.sock, selectors.EVENT_READ, None)
        self.conns: dict[int, _Conn] = {}

    def close(self) -> None:
        for c in list(self.conns.values()):
            self._drop(c)
        self.sel.close()
        self.sock.close()
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass

    @property
    def clients(self) -> int:
        return len(self.conns)

    def _drop(self, c: _Conn) -> None:
        self.conns.pop(c.sock.fileno(), None)
        try:
            self.sel.unregister(c.sock)
        except (KeyError, ValueError):
            pass
        c.sock.close()

    def _update_events(self, c: _Conn) -> None:
        events = selectors.EVENT_READ | (selectors.EVENT_WRITE if c.outbuf else 0)
        self.sel.modify(c.sock, events, c)

    def _flush(self, c: _Conn) -> None:
        try:
            while c.outbuf:
                n = c.sock.send(c.outbuf)
                if n <= 0:
                    break
                del c.outbuf[:n]
        except BlockingIOError:
            pass
        except OSError:
            self._drop(c)
            return
        if c.sock.fileno() in self.conns:
            self._update_events(c)

    def send(self, c: _Conn, obj: Any, droppable: bool = False) -> None:
        if c.sock.fileno() not in self.conns:
            return
        if droppable and len(c.outbuf) > SAMPLE_BACKLOG:
            return
        c.outbuf += encode(obj)
        if len(c.outbuf) > MAX_BACKLOG:
            log.warning("IPC client is not reading; disconnecting it")
            self._drop(c)
            return
        self._flush(c)

    def broadcast(self, obj: Any, droppable: bool = False) -> None:
        if not self.conns:
            return
        data = None
        for c in list(self.conns.values()):
            if droppable and len(c.outbuf) > SAMPLE_BACKLOG:
                continue
            if data is None:
                data = encode(obj)
            c.outbuf += data
            if len(c.outbuf) > MAX_BACKLOG:
                log.warning("IPC client is not reading; disconnecting it")
                self._drop(c)
                continue
            self._flush(c)

    def poll(self, timeout: float, on_message: Callable[[_Conn, dict], None],
             on_connect: Optional[Callable[[_Conn], None]] = None) -> None:
        """Wait up to ``timeout`` s for socket activity; call ``on_message`` for each request."""
        for key, events in self.sel.select(max(0.0, timeout)):
            if key.data is None:
                try:
                    sock, _ = self.sock.accept()
                except (BlockingIOError, InterruptedError):
                    continue
                sock.setblocking(False)
                c = _Conn(sock)
                self.conns[sock.fileno()] = c
                self.sel.register(sock, selectors.EVENT_READ, c)
                if on_connect:
                    on_connect(c)
                continue
            c = key.data
            if events & selectors.EVENT_WRITE:
                self._flush(c)
                if c.sock.fileno() not in self.conns:
                    continue
            if events & selectors.EVENT_READ:
                try:
                    data = c.sock.recv(65536)
                except (BlockingIOError, InterruptedError):
                    continue
                except OSError:
                    data = b""
                if not data:
                    self._drop(c)
                    continue
                c.inbuf += data
                if len(c.inbuf) > MAX_LINE and b"\n" not in c.inbuf:
                    self._drop(c)
                    continue
                while b"\n" in c.inbuf:
                    line, _, rest = bytes(c.inbuf).partition(b"\n")
                    c.inbuf = bytearray(rest)
                    if not line.strip():
                        continue
                    try:
                        msg = json.loads(line)
                    except json.JSONDecodeError:
                        self.send(c, {"type": "reply", "id": None, "ok": False, "code": 400, "error": "bad JSON"})
                        continue
                    if isinstance(msg, dict):
                        on_message(c, msg)


class CommandError(Exception):
    def __init__(self, code: int, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


class AsyncClient:
    """The API process's connection to the worker: requests with replies, plus a push feed.
    Reconnects on its own; ``connected`` says whether the worker is reachable now."""

    def __init__(self, path: Path, on_push: Callable[[dict], None], on_connect: Optional[Callable[[], None]] = None,
                 on_disconnect: Optional[Callable[[], None]] = None):
        self.path = Path(path)
        self.on_push = on_push
        self.on_connect = on_connect
        self.on_disconnect = on_disconnect
        self._writer: Optional[asyncio.StreamWriter] = None
        self._pending: dict[int, asyncio.Future] = {}
        self._ids = itertools.count(1)
        self._task: Optional[asyncio.Task] = None
        self.connected = False

    def start(self) -> None:
        self._task = asyncio.get_running_loop().create_task(self._run())

    async def close(self) -> None:
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except (asyncio.CancelledError, Exception):
                pass

    async def _run(self) -> None:
        while True:
            try:
                reader, writer = await asyncio.open_unix_connection(str(self.path), limit=MAX_LINE)
            except (FileNotFoundError, ConnectionRefusedError, OSError) as e:
                if getattr(e, "errno", None) not in (None, errno.ENOENT, errno.ECONNREFUSED):
                    log.debug("worker socket: %s", e)
                await asyncio.sleep(0.5)
                continue
            self._writer = writer
            self.connected = True
            log.info("connected to the arm worker")
            if self.on_connect:
                self.on_connect()
            beat = asyncio.get_running_loop().create_task(self._heartbeat(writer))
            try:
                while True:
                    line = await reader.readline()
                    if not line:
                        break
                    try:
                        msg = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if msg.get("type") == "reply":
                        fut = self._pending.pop(msg.get("id"), None)
                        if fut is not None and not fut.done():
                            fut.set_result(msg)
                    else:
                        self.on_push(msg)
            except (ConnectionError, asyncio.IncompleteReadError, ValueError):
                pass
            finally:
                beat.cancel()
                self.connected = False
                self._writer = None
                if self.on_disconnect:
                    self.on_disconnect()
                for fut in self._pending.values():
                    if not fut.done():
                        fut.set_exception(CommandError(503, "lost the connection to the arm worker"))
                self._pending.clear()
                writer.close()
                log.warning("arm worker connection closed; reconnecting")
            await asyncio.sleep(0.2)

    async def _heartbeat(self, writer: asyncio.StreamWriter) -> None:
        line = encode({"cmd": "heartbeat"})
        while True:
            try:
                writer.write(line)
            except (ConnectionError, RuntimeError):
                return
            await asyncio.sleep(HEARTBEAT_S)

    async def request(self, cmd: str, args: Optional[dict] = None, timeout: float = 10.0) -> Any:
        if self._writer is None:
            raise CommandError(503, "the arm worker is not running")
        rid = next(self._ids)
        fut = asyncio.get_running_loop().create_future()
        self._pending[rid] = fut
        self._writer.write(encode({"id": rid, "cmd": cmd, "args": args or {}}))
        try:
            msg = await asyncio.wait_for(fut, timeout)
        except asyncio.TimeoutError:
            self._pending.pop(rid, None)
            raise CommandError(504, f"the arm worker did not answer {cmd!r} within {timeout:g} s") from None
        if not msg.get("ok"):
            raise CommandError(int(msg.get("code", 500)), str(msg.get("error", "error")))
        return msg.get("data")
