"""The pruner's Arduino: "R1" presses its trigger, "R0" releases it, one line each at 9600 baud."""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, Optional

log = logging.getLogger("makermods_station.teleop.pruner")

BAUD = 9600
BOOT_S = 2.0               # some Arduinos restart when the port opens
REPEAT_S = 0.5             # each state is sent again, in case a line was lost
RETRY_S = 1.0


def _serial(port: str):
    import serial
    return serial.Serial(port, BAUD, timeout=0, write_timeout=0.5)


class Pruner:
    """Writes from its own thread, so a slow port never delays a control tick."""

    def __init__(self, port: str, open_port: Callable = _serial, boot_s: float = BOOT_S):
        self.port, self._open, self._boot_s = port, open_port, boot_s
        self._wake = threading.Condition()
        self._wanted = False
        self._blocked = True        # after (re)connecting, only once the trigger has been seen released
        self._done = False
        self.connected = False
        self.pressed = False
        self._thread = threading.Thread(target=self._run, daemon=True, name="pruner")
        self._thread.start()

    def set(self, pressed: bool) -> None:
        with self._wake:
            if not pressed:
                self._blocked = False
            if pressed != self._wanted:
                self._wanted = pressed
                self._wake.notify()

    def status(self) -> dict:
        return {"connected": self.connected, "pressed": self.pressed}

    def close(self) -> None:
        with self._wake:
            self._wanted, self._done = False, True
            self._wake.notify()
        self._thread.join(3.0)

    def _send(self, port, pressed: bool) -> None:
        port.write(b"R1\n" if pressed else b"R0\n")
        if pressed != self.pressed:
            log.info("pruner %s", "PRESSED" if pressed else "released")
        self.pressed = pressed

    def _run(self) -> None:
        while not self._done:
            port = None
            try:
                port = self._open(self.port)
                time.sleep(self._boot_s)
                with self._wake:
                    self._blocked = True
                self._send(port, False)
                self.connected = True
                self._talk(port)
            except Exception as e:
                if self.connected or self.pressed:
                    log.error("pruner port lost: %s", e)
                self.connected = self.pressed = False
            finally:
                if port is not None:
                    try:
                        port.close()
                    except Exception:
                        pass
            if not self._done:
                time.sleep(RETRY_S)

    def _talk(self, port) -> None:
        sent: Optional[float] = None
        while True:
            with self._wake:
                wanted = self._wanted and not self._blocked
                if not self._done and wanted == self.pressed and sent is not None:
                    self._wake.wait(max(0.0, sent + REPEAT_S - time.monotonic()))
                    wanted = self._wanted and not self._blocked
                done = self._done
            self._send(port, wanted and not done)
            sent = time.monotonic()
            if done:
                return
