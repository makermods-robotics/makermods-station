"""Per-run CSV log (one row per sample) and a JSON summary next to it, in the runs directory.

Logging never raises into the control path: a write error marks the log ``failed`` (the worker then
stops the run), and the CSV stops growing at ``max_bytes`` or when free disk space falls below
``min_free_bytes`` (the summary keeps its peaks and notes why rows stopped)."""

from __future__ import annotations

import csv
import io
import json
import logging
import math
import re
import shutil
import time
from pathlib import Path
from typing import Optional

from .robots import Sample

RUN_ID_RE = re.compile(r"^\d{8}-\d{6}(-\d+)?$")
log = logging.getLogger(__name__)
DISK_CHECK_S = 5.0


def free_bytes(directory: Path) -> int:
    return shutil.disk_usage(directory).free


def new_run_id(directory: Path) -> str:
    base = time.strftime("%Y%m%d-%H%M%S")
    rid, n = base, 1
    while (directory / f"{rid}.csv").exists() or (directory / f"{rid}.json").exists():
        n += 1
        rid = f"{base}-{n}"
    return rid


def _f(v: float, digits: int = 5) -> str:
    return f"{v:.{digits}f}" if math.isfinite(v) else ""


class RunLog:
    def __init__(self, directory: Path, run_id: str, joint_names: list[str], info: dict,
                 max_bytes: float = math.inf, min_free_bytes: float = 0.0):
        """Creates both files; raises OSError when it cannot (nothing has moved yet then)."""
        directory.mkdir(parents=True, exist_ok=True)
        self.directory = directory
        self.max_bytes = max_bytes
        self.min_free_bytes = min_free_bytes
        self.failed: Optional[str] = None       # a write error: the run should stop
        self.capped: Optional[str] = None       # why CSV rows stopped (the run goes on)
        self._bytes = 0
        self._next_disk_check = 0.0
        self._line = io.StringIO()
        self.csv_path = directory / f"{run_id}.csv"
        self.json_path = directory / f"{run_id}.json"
        self.joints = joint_names
        self.started = time.monotonic()
        self.summary = {"id": run_id, **info, "started": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                        "ended": None, "duration_s": None, "loops_completed": 0, "stop_reason": None,
                        "result": None, "rows": 0, "csv_stopped": None}
        n = len(joint_names)
        self.peak_temp = [-math.inf] * n
        self.peak_tau = [0.0] * n
        self.peak_err = [0.0] * n
        self.loop_hz: list[float] = []
        self.gap_max = 0.0
        self._file = self.csv_path.open("w", newline="")
        self._csv = csv.writer(self._line)
        try:
            header = ["t", "wall_time", "loop_index", "phase", "loop"]
            for name in joint_names:
                header += [f"{name}_{k}" for k in ("q", "cmd", "dq", "tau", "temp", "fault")]
            header.append("stop_reason")
            self._write_row(header)
            self._last_flush = time.monotonic()
            self._write_summary()
        except BaseException:
            self._file.close()
            raise

    def _fail(self, what: str, e: BaseException) -> None:
        if self.failed is None:
            self.failed = f"{what}: {e}"
            log.error("run log %s failed: %s", self.summary["id"], e)

    def _write_row(self, row: list) -> None:
        self._line.seek(0)
        self._line.truncate()
        self._csv.writerow(row)
        text = self._line.getvalue()
        self._file.write(text)
        self._bytes += len(text)

    def _stop_rows(self, why: str) -> None:
        if self.capped is None:
            self.capped = why
            self.summary["csv_stopped"] = why
            log.warning("run log %s: CSV rows stopped (%s)", self.summary["id"], why)

    def row(self, s: Sample, ticks: int, phase: str, loop: int, stop_reason: str = "") -> None:
        now = time.monotonic()
        try:
            out = [f"{now - self.started:.4f}", f"{time.time():.3f}", ticks, phase, loop]
            for i in range(len(self.joints)):
                out += [_f(s.q[i]), _f(s.cmd[i]), _f(s.dq[i]), _f(s.tau[i], 3), _f(s.temp[i], 1), s.faults[i] or ""]
                if math.isfinite(s.temp[i]):
                    self.peak_temp[i] = max(self.peak_temp[i], s.temp[i])
                if math.isfinite(s.tau[i]):
                    self.peak_tau[i] = max(self.peak_tau[i], abs(s.tau[i]))
                if phase == "playing" and math.isfinite(s.q[i]) and math.isfinite(s.cmd[i]):
                    self.peak_err[i] = max(self.peak_err[i], abs(s.cmd[i] - s.q[i]))
            out.append(stop_reason)
        except Exception as e:   # a malformed sample: never into the control path
            self._fail("row", e)
            return
        if self.failed is not None:
            return
        if now >= self._next_disk_check:
            self._next_disk_check = now + DISK_CHECK_S
            try:
                if free_bytes(self.directory) < self.min_free_bytes:
                    self._stop_rows("free disk space low")
            except OSError as e:
                self._fail("disk check", e)
                return
        if self._bytes >= self.max_bytes:
            self._stop_rows(f"CSV reached {self.max_bytes / 1e6:.0f} MB")
        if self.capped is not None and not stop_reason:
            return
        try:
            self._write_row(out)
            self.summary["rows"] += 1
            if now - self._last_flush >= 1.0:
                self._file.flush()
                self._last_flush = now
        except Exception as e:
            self._fail("CSV write", e)

    def rate(self, loop_hz: float, gap_max: float) -> None:
        if loop_hz > 0 and math.isfinite(loop_hz):
            self.loop_hz.append(loop_hz)
            del self.loop_hz[:-86400]   # a day of one-second windows
        if math.isfinite(gap_max):
            self.gap_max = max(self.gap_max, gap_max)

    def update(self, **fields) -> None:
        self.summary.update(fields)

    def close(self, stop_reason: str, result: str, final: Optional[Sample] = None, ticks: int = 0,
              loop: int = 0) -> dict:
        """Final row and summary. Never raises; a write error is noted in the returned summary."""
        if final is not None:
            self.row(final, ticks, "ended", loop, stop_reason)
        try:
            self._file.close()
        except Exception as e:
            self._fail("CSV close", e)
        r = lambda v, d=2: round(v, d) if math.isfinite(v) else None   # noqa: E731
        self.summary.update({
            "ended": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "duration_s": round(time.monotonic() - self.started, 2),
            "stop_reason": stop_reason,
            "result": result,
            "peak_temp_c": dict(zip(self.joints, (r(v, 1) for v in self.peak_temp))),
            "peak_abs_torque_nm": dict(zip(self.joints, (r(v) for v in self.peak_tau))),
            "peak_tracking_error_deg": dict(zip(self.joints, (r(math.degrees(v)) for v in self.peak_err))),
            "loop_hz": {"mean": r(sum(self.loop_hz) / len(self.loop_hz), 1) if self.loop_hz else None,
                        "min": r(min(self.loop_hz), 1) if self.loop_hz else None},
            "max_loop_gap_ms": r(self.gap_max * 1e3, 1),
            "log_error": self.failed,
        })
        try:
            self._write_summary()
        except Exception as e:
            self._fail("summary write", e)
            self.summary["log_error"] = self.failed
        return self.summary

    def _write_summary(self) -> None:
        tmp = self.json_path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(self.summary, indent=2))
        tmp.replace(self.json_path)


def list_runs(directory: Path) -> list[dict]:
    out = []
    for p in sorted(directory.glob("*.json"), reverse=True):
        if not RUN_ID_RE.match(p.stem):
            continue
        try:
            out.append(json.loads(p.read_text()))
        except (OSError, json.JSONDecodeError):
            out.append({"id": p.stem, "error": "unreadable summary"})
    return out
