"""python3 -m makermods_station.media: needs only the standard library, gi and GStreamer."""

from __future__ import annotations

import logging
import os
import signal
import sys
import threading

from .auth import load_token
from .options import parse_args

SHUTDOWN_SECONDS = 15


def main() -> int:
    options = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        token = load_token(options.token_file)
    except (OSError, ValueError) as error:
        print(f"token: {error}", file=sys.stderr)
        return 2

    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
    from .server import Sender, make_server

    stopping = threading.Event()
    # SIGHUP included: losing the SSH session must also restore the camera controls.
    for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(number, lambda *_: stopping.set())
    sender = Sender(options)
    server = make_server(sender, options.bind, options.port, token)
    threading.Thread(target=server.serve_forever, name="http", daemon=True).start()
    try:
        sender.start()
        logging.info("http://%s:%d/ media udp %d", options.bind, options.port, options.media_port)
        while not stopping.wait(1):
            sender.drop_silent_viewer()
    finally:
        # The kernel ends the process if teardown hangs, even when a stuck native call holds the interpreter lock.
        signal.signal(signal.SIGALRM, signal.SIG_DFL)
        signal.alarm(SHUTDOWN_SECONDS)
        server.shutdown()
        sender.stop()
        logging.info("stopped")
        logging.shutdown()
    # A camera thread stuck in a driver call must not keep the process alive.
    os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
