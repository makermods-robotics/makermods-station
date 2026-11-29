import asyncio
import time

from makermods_station import video
from makermods_station.config import CameraConfig


def test_a_watcher_during_the_stop_window_gets_frames(monkeypatch):
    """A watcher arriving after the linger timer told the capture thread to stop, but before the
    thread exited, must still get frames."""

    class SlowClose(video.TestSource):
        def close(self):
            time.sleep(0.3)          # the thread is alive but past its capture loop meanwhile

    monkeypatch.setattr(video, "make_source", lambda cfg: SlowClose(cfg))

    async def scenario():
        cam = video.Camera(CameraConfig(id="t", device="test", fps=30), asyncio.get_running_loop())
        cam.watch()
        assert await cam.next_frame(-1, timeout=2) is not None
        cam.unwatch()
        cam._idle_stop()             # what the linger timer does
        await asyncio.sleep(0.1)     # the thread has left its loop and sits in close()
        assert cam.active
        cam.watch()
        await asyncio.sleep(0.6)     # the old thread has exited by now
        last = cam.latest.seq if cam.latest else -1
        frame = await cam.next_frame(last, timeout=2)
        cam.shutdown()
        return frame

    assert asyncio.run(scenario()) is not None


def test_a_blocked_event_loop_gets_only_the_newest_frame():
    async def scenario():
        cam = video.Camera(CameraConfig(id="t", device="test", fps=60), asyncio.get_running_loop())
        published = []
        real = cam._publish
        cam._publish = lambda f: published.append(f.seq) or real(f)
        cam.watch()
        await cam.next_frame(-1, timeout=2)
        before, seq_before = len(published), cam._seq
        time.sleep(0.5)              # the event loop is blocked; the camera keeps capturing
        for _ in range(3):
            await asyncio.sleep(0)
        captured = cam._seq - seq_before
        handed = len(published) - before
        cam.shutdown()
        return captured, handed, published[-1], cam._seq

    captured, handed, newest, seq = asyncio.run(scenario())
    assert captured >= 15 and handed <= 2, (captured, handed)
    assert newest >= seq - 2


def test_a_watcher_is_not_stranded_when_the_exit_hand_back_runs_before_the_thread_dies():
    """The capture thread hands its exit back to the event loop and is still alive for a moment
    after that: a watcher arriving around then must still get a capture thread."""

    async def scenario():
        cam = video.Camera(CameraConfig(id="t", device="test", fps=30), asyncio.get_running_loop())
        real = cam._capture
        cam._capture = lambda: (real(), time.sleep(0.5))   # alive after the hand-back
        cam.watch()
        assert await cam.next_frame(-1, timeout=2) is not None
        cam.unwatch()
        cam._idle_stop()
        await asyncio.sleep(0.2)     # the hand-back has run; the old thread still lives
        cam.watch()
        last = cam.latest.seq if cam.latest else -1
        frame = await cam.next_frame(last, timeout=2)
        cam.shutdown()
        return frame

    assert asyncio.run(scenario()) is not None
