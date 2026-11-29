import math
import threading
import time

import pytest

from makermods_station import config as config_mod
from makermods_station.robots.sdk_arm import maker_arm
from makermods_station.trajectory import Trajectory, TrajectoryStore
from makermods_station.worker import Worker


@pytest.fixture
def cfg(tmp_path):
    c = config_mod.load(None)
    c.data_dir = tmp_path / "data"
    c.runtime_dir = tmp_path / "run"
    c.robot.backend = "mock"
    c.cameras = [config_mod.CameraConfig(id="test", device="test", fps=30)]
    c.ensure_dirs()
    return c


@pytest.fixture
def robot(cfg):
    return maker_arm(cfg.robot)


def short_trajectory(name="short", seconds=1.0, amplitude_deg=5.0):
    """Shoulder lift and elbow raised, wrist_roll swinging; ends where it starts."""
    rate = 50
    t = [k / rate for k in range(int(seconds * rate) + 1)]
    q = [[math.radians(-20), math.radians(25), math.radians(amplitude_deg) * math.sin(2 * math.pi * x / seconds)]
         for x in t]
    return Trajectory(name=name, joints=["shoulder_lift", "elbow_flex", "wrist_roll"], t=t, q=q)


@pytest.fixture
def store(cfg):
    s = TrajectoryStore(cfg.trajectories_dir)
    s.save(short_trajectory())
    return s


class Driver:
    """Steps a Worker at its loop rate on a background thread; ``until`` waits for a condition."""

    def __init__(self, worker: Worker):
        self.worker = worker
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        period = 1.0 / self.worker.cfg.loop_hz
        while not self._stop.is_set():
            with self.lock:
                try:
                    self.worker.step()
                except Exception as e:   # as serve() does
                    self.worker.on_error(e)
            time.sleep(period)

    def call(self, cmd, **args):
        with self.lock:
            return self.worker.handle(cmd, args)

    def until(self, cond, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self.lock:
                if cond(self.worker):
                    return True
            time.sleep(0.01)
        raise AssertionError(f"timed out; state={self.worker.state} status={self.worker.status()}")

    def close(self):
        self._stop.set()
        self.thread.join()
        self.worker.request_shutdown()
        for _ in range(2000):
            if self.worker.done:
                break
            self.worker.step()
            time.sleep(0.005)
        if not self.worker.done:     # a test that left the arm holding: force the exit, release the sim
            self.worker.request_shutdown()
            self.worker.step()
        if self.worker.robot.torque_owned:
            self.worker.robot.release()


def drop_frames(sim, joint, kind, then=None):
    """Make a simulated motor ignore frames of ``kind`` ("disable", ...): no reply, no effect.
    ``then(motor)`` runs when one arrives."""
    from maker_arm._sim_motor import classify
    m = sim.motor(joint)
    orig = m.handle

    def handle(can_id, data):
        if m.online and classify(can_id, data)[0] == kind:
            if then is not None:
                then(m)
            return []
        return orig(can_id, data)

    m.handle = handle
    return lambda: setattr(m, "handle", orig)


@pytest.fixture
def driver(cfg, robot, store):
    w = Worker(cfg, robot)
    w.start()
    d = Driver(w)
    d.until(lambda w: w.state == "idle")
    yield d
    d.close()
