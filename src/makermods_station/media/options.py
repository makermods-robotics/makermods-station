"""Command line of the camera sender."""

from __future__ import annotations

import argparse
import ipaddress
import re
from dataclasses import dataclass
from pathlib import Path

USB_PATH = re.compile(r"^\d+-\d+(\.\d+)*$")
CAMERA_NAME = re.compile(r"^[A-Za-z0-9_-]{1,32}$")


@dataclass(frozen=True)
class CameraSpec:
    name: str
    usb_path: str


def camera_spec(text: str) -> CameraSpec:
    name, _, usb_path = text.partition("=")
    if not CAMERA_NAME.match(name) or not USB_PATH.match(usb_path):
        raise argparse.ArgumentTypeError(f"expected name=usb-path such as top=1-2.2.3, got {text!r}")
    return CameraSpec(name, usb_path)


def bind_address(text: str) -> str:
    try:
        address = ipaddress.IPv4Address(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"not an IPv4 address: {text!r}") from None
    if address.is_unspecified or address.is_multicast:
        raise argparse.ArgumentTypeError("bind to one specific interface address, not a wildcard")
    return str(address)


def port_number(text: str) -> int:
    port = int(text)
    if not 1024 <= port <= 65535:
        raise argparse.ArgumentTypeError("port must be between 1024 and 65535")
    return port


def megabits(text: str) -> int:
    value = float(text)
    if not 0.1 <= value <= 50:
        raise argparse.ArgumentTypeError("rate must be between 0.1 and 50 Mbps")
    return round(value * 1_000_000)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="makermods_station.media", description=__doc__)
    parser.add_argument("--bind", required=True, type=bind_address, metavar="ADDR")
    parser.add_argument("--port", type=port_number, default=8710, help="HTTP port for the page and signalling")
    parser.add_argument("--media-port", type=port_number, help="UDP port for media (default: --port + 1)")
    parser.add_argument("--token-file", required=True, type=Path, metavar="FILE")
    parser.add_argument("--camera", required=True, action="append", type=camera_spec, dest="cameras",
                        metavar="NAME=USB_PATH")
    parser.add_argument("--bitrate", type=megabits, default=megabits("1.3"), metavar="MBPS",
                        help="starting and highest video rate per camera (default 1.3)")
    parser.add_argument("--min-bitrate", type=megabits, default=megabits("0.3"), metavar="MBPS",
                        help="lowest rate adaptation may choose per camera (default 0.3)")
    parser.add_argument("--max-total", type=megabits, default=megabits("5"), metavar="MBPS",
                        help="hard cap for all cameras together, with retransmissions and headers (default 5)")
    parser.add_argument("--full-rate", action="store_true",
                        help="forbid long exposures that lower the frame rate in the dark; the image gets darker")
    return parser


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = build_parser()
    options = parser.parse_args(argv)
    for field in ("name", "usb_path"):
        values = [getattr(camera, field) for camera in options.cameras]
        if len(set(values)) != len(values):
            parser.error(f"--camera {field.replace('_', ' ')} values must be unique")
    if options.media_port is None:
        options.media_port = options.port + 1
    if options.min_bitrate > options.bitrate:
        parser.error("--min-bitrate is above --bitrate")
    return options
