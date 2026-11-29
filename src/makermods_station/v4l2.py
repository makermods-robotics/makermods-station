"""Minimal V4L2 MJPEG capture (Linux): memory-mapped streaming with ioctl, no decoding.

Each dequeued buffer is one JPEG as the camera produced it.
"""

from __future__ import annotations

import ctypes
import errno
import fcntl
import mmap
import os
import select
from typing import Optional

V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_ANY = 0


def fourcc(code: str) -> int:
    a, b, c, d = (ord(ch) for ch in code)
    return a | (b << 8) | (c << 16) | (d << 24)


V4L2_PIX_FMT_MJPEG = fourcc("MJPG")


class v4l2_pix_format(ctypes.Structure):
    _fields_ = [("width", ctypes.c_uint32), ("height", ctypes.c_uint32), ("pixelformat", ctypes.c_uint32),
                ("field", ctypes.c_uint32), ("bytesperline", ctypes.c_uint32), ("sizeimage", ctypes.c_uint32),
                ("colorspace", ctypes.c_uint32), ("priv", ctypes.c_uint32), ("flags", ctypes.c_uint32),
                ("ycbcr_enc", ctypes.c_uint32), ("quantization", ctypes.c_uint32), ("xfer_func", ctypes.c_uint32)]


class _fmt_union(ctypes.Union):
    _fields_ = [("pix", v4l2_pix_format), ("raw_data", ctypes.c_uint8 * 200),
                ("_align", ctypes.c_void_p)]   # the kernel union holds pointers: 8-byte aligned on 64-bit


class v4l2_format(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("fmt", _fmt_union)]


class v4l2_fract(ctypes.Structure):
    _fields_ = [("numerator", ctypes.c_uint32), ("denominator", ctypes.c_uint32)]


class v4l2_captureparm(ctypes.Structure):
    _fields_ = [("capability", ctypes.c_uint32), ("capturemode", ctypes.c_uint32), ("timeperframe", v4l2_fract),
                ("extendedmode", ctypes.c_uint32), ("readbuffers", ctypes.c_uint32),
                ("reserved", ctypes.c_uint32 * 4)]


class _parm_union(ctypes.Union):
    _fields_ = [("capture", v4l2_captureparm), ("raw_data", ctypes.c_uint8 * 200)]


class v4l2_streamparm(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("parm", _parm_union)]


class v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [("count", ctypes.c_uint32), ("type", ctypes.c_uint32), ("memory", ctypes.c_uint32),
                ("capabilities", ctypes.c_uint32), ("flags", ctypes.c_uint8), ("reserved", ctypes.c_uint8 * 3)]


class timeval(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long)]


class v4l2_timecode(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("flags", ctypes.c_uint32), ("frames", ctypes.c_uint8),
                ("seconds", ctypes.c_uint8), ("minutes", ctypes.c_uint8), ("hours", ctypes.c_uint8),
                ("userbits", ctypes.c_uint8 * 4)]


class _buf_m(ctypes.Union):
    _fields_ = [("offset", ctypes.c_uint32), ("userptr", ctypes.c_ulong), ("planes", ctypes.c_void_p),
                ("fd", ctypes.c_int32)]


class v4l2_buffer(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("type", ctypes.c_uint32), ("bytesused", ctypes.c_uint32),
                ("flags", ctypes.c_uint32), ("field", ctypes.c_uint32), ("timestamp", timeval),
                ("timecode", v4l2_timecode), ("sequence", ctypes.c_uint32), ("memory", ctypes.c_uint32),
                ("m", _buf_m), ("length", ctypes.c_uint32), ("reserved2", ctypes.c_uint32),
                ("request_fd", ctypes.c_int32)]


def _ioc(direction: int, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (ord("V") << 8) | nr


_W, _R = 1, 2
VIDIOC_S_FMT = _ioc(_W | _R, 5, ctypes.sizeof(v4l2_format))
VIDIOC_REQBUFS = _ioc(_W | _R, 8, ctypes.sizeof(v4l2_requestbuffers))
VIDIOC_QUERYBUF = _ioc(_W | _R, 9, ctypes.sizeof(v4l2_buffer))
VIDIOC_QBUF = _ioc(_W | _R, 15, ctypes.sizeof(v4l2_buffer))
VIDIOC_DQBUF = _ioc(_W | _R, 17, ctypes.sizeof(v4l2_buffer))
VIDIOC_STREAMON = _ioc(_W, 18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _ioc(_W, 19, ctypes.sizeof(ctypes.c_int))
VIDIOC_S_PARM = _ioc(_W | _R, 22, ctypes.sizeof(v4l2_streamparm))


class CaptureError(OSError):
    pass


class MjpegCapture:
    """Open a V4L2 device in MJPEG and hand out each frame's bytes."""

    def __init__(self, device: str, width: int = 640, height: int = 480, fps: int = 30, buffers: int = 4):
        self.device = device
        self.fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
        self._maps: list[mmap.mmap] = []
        self._streaming = False
        try:
            fmt = v4l2_format()
            fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            fmt.fmt.pix.width, fmt.fmt.pix.height = width, height
            fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG
            fmt.fmt.pix.field = V4L2_FIELD_ANY
            fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)
            if fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG:
                raise CaptureError(f"{device} does not offer MJPEG")
            self.width, self.height = fmt.fmt.pix.width, fmt.fmt.pix.height
            parm = v4l2_streamparm()
            parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            parm.parm.capture.timeperframe.numerator = 1
            parm.parm.capture.timeperframe.denominator = fps
            try:
                fcntl.ioctl(self.fd, VIDIOC_S_PARM, parm)
            except OSError:
                pass   # some cameras have a fixed rate
            tpf = parm.parm.capture.timeperframe
            self.fps = tpf.denominator / tpf.numerator if tpf.numerator else float(fps)
            req = v4l2_requestbuffers()
            req.count, req.type, req.memory = buffers, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
            for i in range(req.count):
                buf = v4l2_buffer()
                buf.type, buf.memory, buf.index = V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP, i
                fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
                self._maps.append(mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED, mmap.PROT_READ,
                                            offset=buf.m.offset))
                fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)
            fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
            self._streaming = True
        except BaseException:
            self.close()
            raise

    def read(self, timeout: float = 1.0) -> Optional[bytes]:
        """The next frame's JPEG bytes, or None on timeout."""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        buf = v4l2_buffer()
        buf.type, buf.memory = V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
        except OSError as e:
            if e.errno == errno.EAGAIN:
                return None
            raise
        try:
            data = self._maps[buf.index][:buf.bytesused]
        finally:
            fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)
        return data

    def close(self) -> None:
        if self._streaming:
            try:
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
            self._streaming = False
        for m in self._maps:
            m.close()
        self._maps = []
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1
