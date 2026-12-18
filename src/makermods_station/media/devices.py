"""Find a USB camera by its port and adjust its exposure control."""

from __future__ import annotations

import fcntl
import logging
import struct
import threading
from pathlib import Path

from .options import USB_PATH

log = logging.getLogger(__name__)

SYSFS_VIDEO = Path("/sys/class/video4linux")
VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C
EXPOSURE_DYNAMIC_FRAMERATE = 0x009A0903


def capture_node(usb_path: str, sysfs: Path = SYSFS_VIDEO) -> str | None:
    """The /dev node that captures from the camera on this USB port, or None when it is unplugged."""
    try:
        entries = sorted(sysfs.iterdir())
    except OSError:
        return None
    for entry in entries:
        try:
            interface = (entry / "device").resolve(strict=True).name
            index = (entry / "index").read_text().strip()
        except OSError:
            continue
        # UVC cameras expose a metadata node with index 1 beside the capture node.
        if interface.partition(":")[0] == usb_path and index == "0":
            return f"/dev/{entry.name}"
    return None


def usb_cameras(sysfs: Path = SYSFS_VIDEO) -> list[tuple[str, str]]:
    """Every USB camera plugged in: its USB port and the name it reports."""
    found = []
    try:
        entries = sorted(sysfs.iterdir())
    except OSError:
        return found
    for entry in entries:
        try:
            interface = (entry / "device").resolve(strict=True).name
            if (entry / "index").read_text().strip() != "0":
                continue
            name = (entry / "name").read_text().strip()
        except OSError:
            continue
        usb_path = interface.partition(":")[0]
        if USB_PATH.match(usb_path):
            found.append((usb_path, name.partition(": ")[0]))
    return found


def usb_port_of(node: str, sysfs: Path = SYSFS_VIDEO) -> str | None:
    """The USB port of the camera behind a /dev node or a link to one, such as those in /dev/v4l/by-path."""
    try:
        interface = (sysfs / Path(node).resolve(strict=True).name / "device").resolve(strict=True).name
    except OSError:
        return None
    usb_path = interface.partition(":")[0]
    return usb_path if USB_PATH.match(usb_path) else None


def read_control(node: str, control: int) -> int:
    with open(node, "rb+", buffering=0) as device:
        request = bytearray(struct.pack("Ii", control, 0))
        fcntl.ioctl(device, VIDIOC_G_CTRL, request)
        return struct.unpack("Ii", request)[1]


def write_control(node: str, control: int, value: int) -> None:
    with open(node, "rb+", buffering=0) as device:
        fcntl.ioctl(device, VIDIOC_S_CTRL, struct.pack("Ii", control, value))


class ExposureGuard:
    """Forces the full frame rate on cameras and puts their original setting back."""

    def __init__(self, read=read_control, write=write_control, find=capture_node):
        self._read, self._write, self._find = read, write, find
        self._originals: dict[str, int] = {}
        self._lock = threading.Lock()
        self._closed = False

    def force_full_rate(self, usb_path: str, node: str) -> None:
        with self._lock:
            if self._closed:
                return
            # Only the first reading is the user's: a restarted pipeline would read back our own 0.
            if usb_path not in self._originals:
                self._originals[usb_path] = self._read(node, EXPOSURE_DYNAMIC_FRAMERATE)
            self._write(node, EXPOSURE_DYNAMIC_FRAMERATE, 0)

    def restore(self) -> None:
        with self._lock:
            self._closed = True
            for usb_path, value in self._originals.items():
                node = self._find(usb_path)
                if node is None:
                    log.warning("camera %s is unplugged; exposure control not restored", usb_path)
                    continue
                try:
                    self._write(node, EXPOSURE_DYNAMIC_FRAMERATE, value)
                    log.info("camera %s exposure control restored to %d", usb_path, value)
                except OSError as error:
                    log.error("camera %s exposure control not restored: %s", usb_path, error)
            self._originals.clear()
