"""The quest3s leader end to end: a stand-in for the headset page on a real WebSocket, the operator, and a simulated
arm behind mm-teleop-host."""

import asyncio
import json
from types import SimpleNamespace
import math
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import pytest

pytest.importorskip("metal_arm")
from websockets.sync.client import connect

from makermods_station.cli import build_parser
from makermods_station.teleop import host as host_mod
from makermods_station.teleop import quest as quest_mod
from makermods_station.teleop.cockpit import ArmSpec, Cockpit
from makermods_station.teleop.cockpit import drive as drive_arms
from makermods_station.teleop.control import Limits
from makermods_station.teleop.hand import Clutch
from makermods_station.teleop.operator import Leader, Operator
from makermods_station.teleop.quest import CameraSender, QuestLink, Quest3sSource
from makermods_station.teleop.wire import State
from test_teleop_host import TOKEN, Site, short_quiet_time, until  # noqa: F401

pytestmark = pytest.mark.filterwarnings("ignore:connect\\(\\) must be used as a context manager:DeprecationWarning")


class Headset:
    """Sends what the page would, every 11 ms: the head looking ahead, the right controller where ``hand`` says."""

    def __init__(self, link: QuestLink):
        self.link = link
        self.hand = {"p": [0.2, 1.0, -0.3], "q": [0, 0, 0, 1], "tracked": True, "grip": 0.0, "trigger": 0.0,
                     "a": False, "b": False}
        self.left = None
        self.head_q = [0, 0, 0, 1]
        self.sending, self.t, self.page, self.stops, self.stop_down = True, 0.0, "page", 0, False
        self.pulses = []
        self.direct = None
        self.done = threading.Event()
        self.ws = self._connect()
        threading.Thread(target=self._send, daemon=True).start()

    def _connect(self):
        ws = connect(f"ws://127.0.0.1:{self.link.port}/ws?token={self.link.token}",
                     origin=f"http://127.0.0.1:{self.link.port}")
        threading.Thread(target=self._receive, args=(ws,), daemon=True).start()
        return ws

    def _receive(self, ws):
        try:
            for message in ws:
                self.pulses.append(json.loads(message))
        except Exception:
            pass

    def _send(self):
        while not self.done.wait(0.011):
            self.t += 11.0
            down = any(h and h.get("b") for h in (self.hand, self.left))
            self.stops += down and not self.stop_down
            self.stop_down = down
            if self.sending:
                try:
                    send = self.direct.send if self.direct is not None else self.ws.send
                    send(json.dumps({"page": self.page, "stops": self.stops, "t": self.t, "n": self.t, "head": {"p": [0, 1.6, 0], "q": self.head_q},
                                     "hands": {"right": dict(self.hand), "left": self.left}}))
                except Exception:
                    pass

    def move_to(self, xr_position, seconds=0.5):
        """Glide the controller to ``xr_position`` as a hand would, not in one jump."""
        start = list(self.hand["p"])
        steps = max(1, int(seconds / 0.011))
        for k in range(1, steps + 1):
            self.hand = {**self.hand, "p": [a + (b - a) * k / steps for a, b in zip(start, xr_position)]}
            time.sleep(0.011)

    def press(self, **buttons):
        self.hand = {**self.hand, **buttons}

    def reconnect(self):
        self.ws.close()
        self.ws = self._connect()

    def close(self):
        self.done.set()
        self.ws.close()


class DirectPath:
    """The page's side of the direct path, with aiortc standing in for the browser: it offers a channel over the
    headset's socket and, once that opens, the headset's frames go out on it."""

    def __init__(self, headset: Headset):
        from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()
        self.received = []

        async def offer():
            self.peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
            self.channel = self.peer.createDataChannel("frames", ordered=False, maxRetransmits=0)
            self.channel.on("message", lambda message: (self.received.append(json.loads(message)),
                                                        headset.pulses.append(json.loads(message))))
            await self.peer.setLocalDescription(await self.peer.createOffer())
            return self.peer.localDescription.sdp

        headset.ws.send(json.dumps({"offer": {"id": 1, "sdp": self._run(offer())}}))
        assert until(lambda: any("answer" in m for m in headset.pulses), 10.0)
        answer = [m["answer"] for m in headset.pulses if "answer" in m][-1]
        assert answer["id"] == 1
        self._run(self.peer.setRemoteDescription(RTCSessionDescription(answer["sdp"], "answer")))
        assert until(lambda: self.channel.readyState == "open", 10.0)
        headset.direct = self

    def _run(self, work):
        return asyncio.run_coroutine_threadsafe(work, self.loop).result(10.0)

    def send(self, text: str) -> None:
        self.loop.call_soon_threadsafe(self.channel.send, text)

    def close(self) -> None:
        self._run(self.peer.close())
        self.loop.call_soon_threadsafe(self.loop.stop)


@pytest.fixture(autouse=True)
def fast_sync(monkeypatch):
    monkeypatch.setattr(host_mod, "Limits", Limits)


@pytest.fixture
def rig():
    site = Site()
    site.host.limits = Limits(sync_velocity=1.0)
    link = QuestLink("127.0.0.1", 0)
    headset = Headset(link)
    yield site, link, headset
    headset.close()
    link.close()
    site.close()


def tool(site):
    return site.host.ik.chain.fk(np.array(site.arm.get_joint_positions()[:6]))


class Operating:
    def __init__(self, site, link, deadman=lambda: True):
        self.op = Operator(site.client, lambda joints: Quest3sSource(link, "right"), deadman)
        self.site = site
        self.ended = threading.Event()
        self.thread = threading.Thread(target=self.op.run, args=(60.0, None, self.ended), daemon=True)
        self.thread.start()
        assert until(lambda: self.op.latest is not None)

    def enable(self):
        time.sleep(0.3)
        self.op.client._post("/v1/teleop/enable", {"session": self.op.session, "confirm_clear": True})
        follower = self.site.host.session.follower
        assert until(lambda: not follower._needs_release)

    def phase(self, name, seconds=10.0):
        return until(lambda: self.op.latest.phase == name, seconds)

    def stop(self):
        self.ended.set()
        self.thread.join(5.0)
        assert not self.thread.is_alive()
        self.op.close()


def to_ready(o, headset):
    headset.press(a=True)
    assert o.phase("following")
    assert until(lambda: max(abs(a - b) for a, b in zip(o.site.arm.get_joint_positions()[:6], o.site.host.ready)) < 0.03, 15.0)
    headset.press(a=False)
    assert o.phase("held")


def test_the_page_and_socket_share_one_port_and_need_the_token(rig):
    site, link, headset = rig
    with urllib.request.urlopen(f"http://127.0.0.1:{link.port}/") as r:
        assert b"immersive-ar" in r.read()
    with pytest.raises(Exception):
        connect(f"ws://127.0.0.1:{link.port}/ws?token=wrong", origin=f"http://127.0.0.1:{link.port}")
    with pytest.raises(Exception):
        connect(f"ws://127.0.0.1:{link.port}/ws?token={link.token}", origin="http://evil.example")
    assert until(lambda: link.newest()[0] is not None)


def test_a_page_that_only_sits_open_cannot_take_the_link(rig):
    site, link, headset = rig
    assert until(lambda: link.newest()[3] == 1)
    second = connect(f"ws://127.0.0.1:{link.port}/ws?token={link.token}", origin=f"http://127.0.0.1:{link.port}")
    try:
        time.sleep(0.3)
        _, at, _, pages = link.newest()
        assert pages == 1 and link.clock() - at < 0.1

        # Once it sends frames it is the page in use: the first is told so, and does not come back.
        second.send(json.dumps({"page": "other", "stops": 0, "t": 0.0, "head": {"p": [0, 1.6, 0], "q": [0, 0, 0, 1]}, "hands": {}}))
        assert until(lambda: link.newest()[3] == 2)
        assert until(lambda: headset.ws.close_code == quest_mod.REPLACED, 3.0)
    finally:
        second.close()


def test_a_page_that_lost_the_link_cannot_take_it_back_while_it_is_being_closed(rig, monkeypatch):
    site, link, headset = rig
    assert until(lambda: link.newest()[3] == 1)
    first = link.connection
    close = type(first).close
    monkeypatch.setattr(type(first), "close", lambda ws, *a: (time.sleep(0.5), close(ws, *a))[1])
    second = connect(f"ws://127.0.0.1:{link.port}/ws?token={link.token}", origin=f"http://127.0.0.1:{link.port}")
    try:
        second.send(json.dumps({"page": "other", "stops": 0, "t": 0.0, "head": {"p": [0, 1.6, 0], "q": [0, 0, 0, 1]}, "hands": {}}))
        assert until(lambda: link.newest()[3] == 2)
        time.sleep(0.3)      # the first page is still open and still sending
        frame, _, _, pages = link.newest()
        assert pages == 2 and frame["t"] == 0.0
    finally:
        second.close()


def test_a_frame_without_a_time_is_not_taken(rig):
    site, link, headset = rig
    assert until(lambda: link.newest()[3] == 1)
    second = connect(f"ws://127.0.0.1:{link.port}/ws?token={link.token}", origin=f"http://127.0.0.1:{link.port}")
    try:
        for t in ({}, {"t": None}, {"t": "7"}, {"t": float("nan")}):
            second.send(json.dumps({"page": "other", "stops": 0, "hands": {}, **t}))
        time.sleep(0.3)
        assert link.newest()[3] == 1 and link.connection is not None
    finally:
        second.close()


class Frames:
    """In place of a link: holds the frame a test gives it."""

    def __init__(self):
        self.now, self.frame, self.count, self.path, self.stops = 0.0, None, 0, "direct", 0
        self.sent = []

    def clock(self):
        return self.now

    def give(self, t, **hand):
        self.now = t / 1000.0
        self.count += 1
        self.frame = {"t": t, "head": {"q": [0, 0, 0, 1]}, "hands": {"right": {
            "p": [0.2, 1.0, -0.3], "q": [0, 0, 0, 1], "tracked": True, "grip": 1.0, "trigger": 0.0, **hand}}}

    def newest(self):
        return self.frame, self.now, self.count, 1

    def send(self, kind, body):
        self.sent.append((kind, body))


def test_a_release_in_frames_that_never_arrived_still_counts():
    link = Frames()
    source = Quest3sSource(link, "right")
    link.give(0.0)
    first = source.read()
    assert first.mode == "pose"

    # The frames up to 100 ms are lost; in them the hand let go, moved and gripped again.
    link.give(100.0, p=[0.25, 1.0, -0.3], released=60.0)
    again = source.read()
    assert again.mode == "pose" and again.clutch == first.clutch + 1
    link.give(111.0, p=[0.25, 1.0, -0.3], released=60.0)
    assert source.read().clutch == again.clutch


def test_a_hand_that_jumps_in_lost_frames_starts_a_new_press_where_it_is():
    link = Frames()
    source = Quest3sSource(link, "right")
    link.give(0.0)
    first = source.read()
    link.give(60.0, p=[0.7, 1.0, -0.3])
    assert source.read() is None
    link.give(71.0, p=[0.7, 1.0, -0.3])
    again = source.read()
    assert again.clutch > first.clutch and again.position == pytest.approx((0.3, -0.7, 1.0))


def test_what_the_hand_did_before_the_grip_does_not_follow_it_into_the_press():
    link = Frames()
    source = Quest3sSource(link, "right")
    for k in range(11):
        link.give(10.0 * k, p=[0.02 * k, 1.0, -0.3], grip=0.0)
        source.read()
    link.give(110.0, p=[0.2, 1.0, -0.3])
    assert source.read().position != pytest.approx((0.3, -0.2, 1.0), abs=1e-3)
    assert source.unfiltered().position == source.read().position == pytest.approx((0.3, -0.2, 1.0))
    link.give(121.0, p=[0.2, 1.0, -0.3])
    assert source.read().position == pytest.approx((0.3, -0.2, 1.0))


def test_a_let_go_in_lost_frames_makes_a_new_ready_press():
    link = Frames()
    source = Quest3sSource(link, "right")
    link.give(0.0, grip=0.0, a=True, a_released=-11.0)
    first = source.read()
    link.give(100.0, grip=0.0, a=True, a_released=50.0)
    assert source.read().mode == "ready" and source.read().clutch == first.clutch + 1


def test_b_or_y_counts_once_a_press_on_either_hand_tracked_or_not():
    link = QuestLink("127.0.0.1", 0, direct=False)

    class Page:
        def close(self, *_):
            pass

    page = Page()
    right, left = Quest3sSource(link, "right"), Quest3sSource(link, "left")

    def give(t, stops, socket=page, name="first", **hands):
        link._take(socket, json.dumps({"page": name, "stops": stops, "t": t, "head": {"q": [0, 0, 0, 1]},
                                       "hands": hands}), "socket")

    held = {"p": [0.2, 1.0, -0.3], "q": [0, 0, 0, 1], "tracked": True, "grip": 1.0, "trigger": 0.0}
    try:
        give(0.0, 0, right=held)
        assert right.stops == left.stops == 0 and right.read().mode == "pose"
        give(11.0, 1, right=held, left={"tracked": False, "b": True})
        assert right.stops == left.stops == 1 and right.read().mode is None and right.read().held
        give(22.0, 1, right=held, left={"tracked": False, "b": False})
        assert right.stops == 1
        # Down and up again in lost frames, the controller gone by the next one.
        give(200.0, 2, right=held, left=None)
        assert right.stops == 2
        # While the page was not linked, and on a page that replaced it.
        again, other = Page(), Page()
        give(300.0, 3, socket=again, right=held)
        assert right.stops == 3
        give(5.0, 1, socket=other, name="second", right=held)
        assert right.stops == 4
    finally:
        link.close()


def test_a_state_that_is_no_news_is_not_sent_to_the_page(rig):
    site, _, _ = rig
    link = Frames()
    source = Quest3sSource(link, "right")
    source.attach({"skeleton": site.host.skeleton})
    joints = tuple(site.arm.get_joint_positions())
    for now, seq, age_ms in ((1.0, 5, 3), (1.1, 5, 3), (1.2, 6, 3), (1.3, 7, 2000)):     # the last: old encoder readings
        link.now = now
        source.feedback(State(seq, 0, "held", 0, 0, 0, joints, joints, joints, joints, (age_ms,) * len(joints), 0), False)
    assert [kind for kind, _ in link.sent] == ["arm:right"] * 2


def test_what_is_held_before_control_starts_moves_nothing_until_it_is_let_go(rig):
    site, link, headset = rig
    headset.press(a=True)
    assert until(lambda: link.newest()[0] is not None and link.newest()[0]["hands"]["right"]["a"])
    o = Operating(site, link)
    try:
        o.enable()
        time.sleep(0.5)
        assert o.op.latest.phase == "held" and o.op.presses == 0
        headset.press(a=False)
        time.sleep(0.1)
        headset.press(a=True)
        assert o.phase("following")
    finally:
        o.stop()


def test_ready_pose_then_the_grip_moves_the_tool_with_the_hand(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        o.enable()
        assert site.host.status()["teleop"]["refused"] == {}
        to_ready(o, headset)

        start = tool(site)[:3, 3]
        headset.press(grip=1.0)
        assert o.phase("following")
        # XR: 5 cm to the operator's right (+x) and 4 cm up (+y) is the arm's -y and +z.
        headset.move_to([0.25, 1.04, -0.3])
        assert until(lambda: np.linalg.norm(tool(site)[:3, 3] - start - [0.0, -0.05, 0.04]) < 0.015, 5.0)

        headset.press(grip=0.0)
        assert o.phase("held")
        held = tool(site)[:3, 3]
        headset.move_to([0.2, 1.0, -0.3])
        time.sleep(0.3)
        assert np.linalg.norm(tool(site)[:3, 3] - held) < 0.005

        headset.press(grip=1.0)
        assert o.phase("following")
        headset.move_to([0.2, 1.0, -0.4])     # 10 cm ahead
        assert until(lambda: np.linalg.norm(tool(site)[:3, 3] - held - [0.1, 0.0, 0.0]) < 0.015, 5.0)
        assert o.op.leader_misses < 20
    finally:
        o.stop()


def test_the_trigger_closes_the_gripper(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        o.enable()
        to_ready(o, headset)
        gripper = site.arm.config.joints[-1]
        headset.press(grip=1.0, trigger=0.0)
        assert until(lambda: abs(site.arm.get_joint_positions()[-1] - gripper.open_position) < 0.05, 5.0)
        headset.press(trigger=1.0)
        assert until(lambda: abs(site.arm.get_joint_positions()[-1]) < 0.05, 5.0)
    finally:
        o.stop()


def test_lost_frames_a_dropped_socket_and_a_jump_each_hold_the_arm_until_a_new_press(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        o.enable()
        to_ready(o, headset)
        headset.press(grip=1.0)
        assert o.phase("following")

        headset.sending = False
        assert o.phase("held", 2.0)
        headset.sending = True
        assert o.phase("following")

        presses = o.op.presses
        headset.reconnect()
        assert until(lambda: o.op.presses > presses, 2.0)
        assert o.phase("following")

        before = tool(site)[:3, 3]
        presses = o.op.presses
        headset.press(p=[0.6, 1.0, -0.3])
        assert until(lambda: o.op.presses > presses, 2.0)
        time.sleep(0.5)
        # The arm stays where it was: the jump was taken as a glitch and the new press starts from there.
        assert np.linalg.norm(tool(site)[:3, 3] - before) < 0.01
    finally:
        o.stop()


def test_a_hand_far_ahead_of_the_arm_buzzes_the_controller(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        o.enable()
        to_ready(o, headset)
        headset.press(grip=1.0)
        assert o.phase("following")
        headset.move_to([0.2, 1.0, -0.8], seconds=0.4)
        assert until(lambda: any("pulse" in m for m in headset.pulses), 3.0)
    finally:
        o.stop()


def test_a_press_cannot_switch_from_joints_to_the_pose(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        o.enable()
        headset.press(a=True)
        assert o.phase("following")
        before = o.op.presses
        headset.press(grip=1.0)
        assert until(lambda: o.op.presses == before + 1)
        assert o.phase("following")
        assert "mode_changed_within_a_press" not in site.host.status()["teleop"]["refused"]
    finally:
        o.stop()


def test_without_the_deadman_nothing_moves(rig):
    site, link, headset = rig
    o = Operating(site, link, deadman=lambda: False)
    try:
        o.enable()
        headset.press(a=True, grip=1.0)
        time.sleep(0.5)
        assert o.op.latest.phase == "held"
    finally:
        o.stop()


def test_the_cockpit_lets_a_released_clutch_hold_and_b_stops_control(rig, monkeypatch):
    site, link, headset = rig
    cockpit = Cockpit([ArmSpec("right", site.client, Leader(lambda joints: Quest3sSource(link, "right"), True))])
    driver = cockpit.drivers[0]
    try:
        assert until(lambda: driver.phase == "disarmed")
        time.sleep(0.3)
        cockpit.torque_on(True)
        assert until(lambda: driver.phase == "held")

        def keep_page(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                cockpit.seen("page")
                time.sleep(0.02)

        cockpit.start("page", 1)
        assert cockpit.engaged
        keep_page(2.0)
        assert cockpit.engaged, cockpit.message

        headset.press(a=True)
        keep_page(1.0)
        assert driver.phase in ("syncing", "following")
        headset.press(a=False)
        keep_page(2.0)
        assert cockpit.engaged and driver.phase == "held", cockpit.message

        headset.press(b=True)
        keep_page(0.3)
        assert not cockpit.engaged and "stop pressed" in cockpit.message

        headset.press(b=False)
        cockpit.start("page", 2)
        assert cockpit.engaged
        headset.press(a=True)
        keep_page(0.5)
        headset.sending = False     # taken off: the arm holds, and on again a button still held moves nothing
        keep_page(1.5)
        assert cockpit.engaged and driver.phase == "held", cockpit.message
        headset.sending = True
        keep_page(0.5)
        assert cockpit.engaged and driver.phase == "held", cockpit.message
        headset.press(a=False)
        keep_page(0.1)
        headset.press(a=True)
        keep_page(0.5)
        assert cockpit.engaged and driver.phase in ("syncing", "following"), cockpit.message
    finally:
        cockpit.close()


class Pipe:
    """The operator's UDP socket with a switch that drops what it sends: the link pulled."""

    def __init__(self, sock):
        self.sock, self.blocked = sock, False

    def sendto(self, data, address):
        if not self.blocked:
            self.sock.sendto(data, address)

    def __getattr__(self, name):
        return getattr(self.sock, name)


def test_what_the_hand_does_during_a_short_stall_moves_nothing_and_the_press_goes_on(rig):
    site, link, headset = rig
    o = Operating(site, link)
    o.op.sock = pipe = Pipe(o.op.sock)
    try:
        o.enable()
        to_ready(o, headset)
        start = tool(site)[:3, 3]
        headset.press(grip=1.0)
        assert o.phase("following")
        presses = o.op.presses
        pipe.blocked = True
        headset.move_to([0.35, 1.0, -0.3], seconds=0.5)
        assert site.host.status()["teleop"]["phase"] == "held"
        pipe.blocked = False
        assert o.phase("following", 2.0)
        time.sleep(0.5)
        assert np.linalg.norm(tool(site)[:3, 3] - start) < 0.01
        headset.move_to([0.35, 1.0, -0.35], seconds=0.5)
        assert until(lambda: np.linalg.norm(tool(site)[:3, 3] - start - [0.05, 0.0, 0.0]) < 0.015, 5.0)
        assert o.op.presses == presses
    finally:
        o.stop()


def test_a_long_stall_pauses_and_the_resume_starts_from_where_the_arm_stands(rig):
    site, link, headset = rig
    cockpit = Cockpit([ArmSpec("right", site.client, Leader(lambda joints: Quest3sSource(link, "right"), True))])
    driver = cockpit.drivers[0]
    stop = threading.Event()

    def keep_page():
        while not stop.wait(0.02):
            cockpit.seen("page")

    threading.Thread(target=keep_page, daemon=True).start()
    try:
        assert until(lambda: driver.phase == "disarmed")
        time.sleep(0.3)
        cockpit.torque_on(True)
        assert until(lambda: driver.phase == "held")
        cockpit.start("page", 1)
        assert cockpit.engaged, cockpit.message
        assert until(lambda: driver.op.neutral)
        headset.press(a=True)
        assert until(lambda: max(abs(a - b) for a, b in zip(site.arm.get_joint_positions()[:6], site.host.ready)) < 0.03,
                     15.0), (cockpit.message, driver.phase, cockpit.engaged)
        headset.press(a=False, grip=1.0)
        assert until(lambda: driver.phase == "following" and driver.op.press_key[0] == "pose", 3.0)

        driver.op.sock = pipe = Pipe(driver.op.sock)
        before = tool(site)[:3, 3]
        pipe.blocked = True
        headset.move_to([0.2, 1.0, -0.35], seconds=0.3)
        assert until(lambda: cockpit.paused_at is not None, 3.0), cockpit.message
        pipe.blocked = False
        assert until(lambda: cockpit.paused_at is None and driver.phase == "following", 5.0), cockpit.message
        time.sleep(0.5)
        assert np.linalg.norm(tool(site)[:3, 3] - before) < 0.01

        headset.move_to([0.2, 1.0, -0.40], seconds=0.5)
        assert until(lambda: np.linalg.norm(tool(site)[:3, 3] - before - [0.05, 0.0, 0.0]) < 0.015, 5.0)
        assert cockpit.engaged
    finally:
        stop.set()
        cockpit.close()


def test_the_site_refuses_a_pose_on_a_press_that_drove_the_joints(rig):
    from makermods_station.teleop.wire import Channel, Command, PoseCommand
    site, link, headset = rig
    o = Operating(site, link, deadman=lambda: False)
    try:
        o.enable()
        info = site.host.session
        ch = Channel(info.id, info.secret)
        q = tuple(site.arm.get_joint_positions())
        seq = o.op.sent + 1000
        o.op.sock.sendto(ch.seal_command(Command(seq, 0, True, o.op.latest.seq, q, 77)), o.op.address)
        o.op.sock.sendto(ch.seal_pose(PoseCommand(seq + 1, 0, True, o.op.latest.seq, 77, (0.0, 0.0, 0.0),
                                                  (1.0, 0.0, 0.0, 0.0), 1.0)), o.op.address)
        assert until(lambda: site.host.status()["teleop"]["refused"].get("mode_changed_within_a_press") == 1, 2.0)
    finally:
        o.stop()


def test_a_solver_error_holds_the_arm_as_a_fault(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        o.enable()
        to_ready(o, headset)
        headset.press(grip=1.0)
        assert o.phase("following")

        def broken(*_):
            raise FloatingPointError("no solution")

        site.host.session.reach.work = broken
        assert o.phase("fault", 2.0)
        assert "the reach solver failed" in site.host.status()["teleop"]["reason"]
        before = tool(site)[:3, 3]
        headset.move_to([0.2, 1.1, -0.3])
        time.sleep(0.3)
        assert np.linalg.norm(tool(site)[:3, 3] - before) < 0.005
    finally:
        o.stop()


def test_the_page_is_sent_the_arm_as_it_stands(rig):
    site, link, headset = rig
    o = Operating(site, link)
    try:
        assert until(lambda: any("arm:right" in m for m in headset.pulses), 3.0)
        o.enable()
        to_ready(o, headset)
        headset.pulses.clear()
        assert until(lambda: any("arm:right" in m for m in headset.pulses), 3.0)
        arm = [m["arm:right"] for m in headset.pulses if "arm:right" in m][-1]
        assert len(arm["links"]) == 7 and arm["phase"] == "held" and not arm["pressed"]
        assert np.linalg.norm(np.array(arm["tool"][3::4]) - tool(site)[:3, 3]) < 0.01
        assert "Hz socket  grip 0.00  trigger 0.00  A up  B up" in o.op.summary()["leader"]
    finally:
        o.stop()


def test_the_direct_path_carries_the_frames_and_the_arm_when_it_opens(rig):
    pytest.importorskip("aiortc")
    site, link, headset = rig
    assert until(lambda: link.path == "socket")
    direct = DirectPath(headset)
    o = Operating(site, link)
    try:
        assert until(lambda: link.path == "direct")

        # The direct path keeps no order: a frame no newer than the newest one is dropped.
        headset.sending = False
        time.sleep(0.05)
        frame, at, count, _ = link.newest()
        direct.send(json.dumps({"page": "page", "stops": 0, "t": frame["t"] - 500.0, "head": {}, "hands": {}}))
        direct.send(json.dumps({"page": "page", "stops": 0, "t": frame["t"], "head": {}, "hands": {}}))
        time.sleep(0.2)
        assert link.newest()[:3] == (frame, at, count)
        headset.sending = True

        o.enable()
        to_ready(o, headset)
        before = tool(site)[:3, 3].copy()
        headset.press(grip=1.0)
        assert o.phase("following")
        headset.move_to([0.2, 1.1, -0.3])
        assert until(lambda: tool(site)[2, 3] - before[2] > 0.09, 5.0)
        direct.received.clear()
        assert until(lambda: any("arm:right" in m and "echo" in m for m in direct.received), 3.0)
        assert "Hz direct" in o.op.summary()["leader"]

        # The direct path goes: the page carries on over its socket, and it is still the same press.
        press = o.op.source.clutch
        headset.direct = None
        assert until(lambda: link.path == "socket")
        time.sleep(0.2)      # a message already on its way down the direct path
        direct.received.clear()
        headset.pulses.clear()
        time.sleep(0.3)
        assert not direct.received and any("arm:right" in m for m in headset.pulses)
        direct.close()
        headset.move_to([0.2, 1.05, -0.3])
        assert until(lambda: abs(tool(site)[2, 3] - before[2] - 0.05) < 0.01, 5.0)
        assert o.op.source.clutch == press and link.newest()[3] == 1
        assert until(lambda: not link.peers[link.connection].open, 5.0)
    finally:
        o.stop()


def test_without_aiortc_the_page_is_told_to_stay_on_its_socket():
    link = QuestLink("127.0.0.1", 0, direct=False)
    headset = Headset(link)
    try:
        headset.ws.send(json.dumps({"offer": {"id": 7, "sdp": "v=0"}}))
        assert until(lambda: {"answer": {"id": 7, "sdp": None}} in headset.pulses, 3.0)
        assert until(lambda: link.path == "socket")
    finally:
        headset.close()
        link.close()


def test_only_the_newest_offer_of_a_page_is_answered():
    class Peer:
        open = closed = False

        def close(self):
            self.closed = True

    class Slow:
        made = {}

        def answer(self, offer, address, on_message):
            time.sleep(0.5 if offer == "first" else 0.0)
            self.made[offer] = Peer()
            return f"answer to {offer}", self.made[offer]

        def close(self):
            pass

    link = QuestLink("127.0.0.1", 0, direct=False)
    link.direct = Slow()
    headset = Headset(link)
    try:
        headset.ws.send(json.dumps({"offer": {"id": 1, "sdp": "first"}}))
        headset.ws.send(json.dumps({"offer": {"id": 2, "sdp": "second"}}))
        assert until(lambda: "first" in Slow.made and Slow.made["first"].closed, 3.0)
        assert [m["answer"] for m in headset.pulses if "answer" in m] == [{"id": 2, "sdp": "answer to second"}]
        assert list(link.peers.values()) == [Slow.made["second"]]
    finally:
        headset.close()
        link.close()


def test_an_offer_may_only_name_the_address_its_socket_came_from():
    from makermods_station.teleop.rtc import reachable
    offer = ("a=ice-ufrag:abcd\r\n"
             "a=candidate:1 1 udp 2113937151 3f2a9c1e-77aa.local 54321 typ host generation 0\r\n"
             "a=candidate:2 1 udp 2113937150 192.0.2.50 54322 typ host generation 0\r\n"
             "a=candidate:3 1 udp 1677729535 12.0.0.9 40000 typ srflx raddr 0.0.0.0 rport 0\r\n"
             "a=candidate:4 1 udp 2113937149 192.0.2.51 54323 typ host generation 0\r\n"
             "a=end-of-candidates\r\n")
    assert reachable(offer, "192.0.2.50") == (
        "a=ice-ufrag:abcd\r\n"
        "a=candidate:1 1 udp 2113937151 192.0.2.50 54321 typ host generation 0\r\n"
        "a=candidate:2 1 udp 2113937150 192.0.2.50 54322 typ host generation 0\r\n"
        "a=end-of-candidates\r\n")
    assert reachable(offer, "127.0.0.1") == offer


def fetch(link, path):
    with urllib.request.urlopen(f"http://127.0.0.1:{link.port}{path}", timeout=5) as r:
        return r.read()


def test_the_page_can_load_the_model_the_site_names(rig):
    site, link, _ = rig
    name = site.host.skeleton["model"]
    parts = json.loads(fetch(link, f"/models/{name}/model.json"))["parts"]
    assert {p["link"] for p in parts} == set(range(7))
    for part in parts:
        mesh = fetch(link, f"/models/{name}/{part['mesh']}")
        assert len(mesh) == 84 + 50 * int.from_bytes(mesh[80:84], "little")
    for path in ("/models/other/model.json", "/models/../quest.html", "/models/%2e%2e/quest.html"):
        with pytest.raises(urllib.error.HTTPError):
            fetch(link, path)


class Sender(BaseHTTPRequestHandler):
    """The camera sender's two calls."""

    def _reply(self, body):
        data = json.dumps(body).encode()
        self.send_response(200 if self.headers["Authorization"] == "Bearer camera-token" else 401)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        self._reply({"cameras": [{"name": "top"}, {"name": "left_wrist"}]})

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self._reply({"session": "s", "sdp": "answer to " + body["sdp"]})

    def log_message(self, *_):
        pass


@pytest.mark.parametrize("token, works", [("camera-token", True), ("wrong", False)])
def test_the_page_reaches_the_camera_sender_through_the_link(token, works):
    sender = ThreadingHTTPServer(("127.0.0.1", 0), Sender)
    threading.Thread(target=sender.serve_forever, daemon=True).start()
    link = QuestLink("127.0.0.1", 0, direct=False,
                     cameras=CameraSender(f"http://127.0.0.1:{sender.server_port}", token))
    origin = f"http://127.0.0.1:{link.port}"
    try:
        with connect(f"ws://127.0.0.1:{link.port}/ws?token={link.token}", origin=origin) as ws:
            def ask(**body):
                ws.send(json.dumps({"cameras": body}))
                return json.loads(ws.recv(5))["cameras"]
            names, answer = ask(id=1), ask(id=2, sdp="offer " + "x" * 12000)
            if works:
                assert names == {"id": 1, "names": ["top", "left_wrist"], "sdp": None}
                assert answer["id"] == 2 and answer["sdp"].startswith("answer to offer x")
            else:
                assert names["error"] and answer["error"] and answer["sdp"] is None
            assert link.connection is None      # looking at the cameras does not take the link
    finally:
        link.close()
        sender.shutdown()


def test_a_button_held_through_a_second_out_of_sight_or_under_b_does_not_count():
    link = Frames()
    source = Quest3sSource(link, "right")
    op = Operator.__new__(Operator)
    op._neutral_at = op._neutral_after = op._hand_at = -math.inf
    op.leader_misses, op.leader_read_at = 0, 0.0
    op.presses, op._pressed, op.press_key, op.reading, op.latest = 0, False, None, None, None
    op.source, op.hands, op.info, op.deadman, op.clutch = source, True, {}, lambda: True, Clutch()
    op._send_hand = lambda *_: None

    def step(at=None):
        link.now = link.now if at is None else at
        op._step_hand(source.read(), link.now, 0)
        return op._pressed

    link.give(0.0, grip=1.0)
    link.frame["hands"]["left"] = {"b": True}
    assert not step()
    link.give(11.0, grip=1.0)
    assert not step()                       # B let go, the grip still held
    link.give(22.0, grip=0.0)
    step()
    link.give(33.0, grip=1.0)
    assert step()
    at = link.now
    link.newest = lambda: (link.frame, at, link.count, 1)
    for tick in range(1, 111):              # no frame for 1.1 s, the last one good for the first 0.2 s
        step(at + tick / 100.0)
    del link.newest
    link.give(1133.0, grip=1.0)
    assert not step()
    link.give(1144.0, grip=0.0)
    step()
    link.give(1155.0, grip=0.0)
    step()
    time.sleep(0.01)
    link.clock = time.monotonic
    link.now = time.monotonic()
    op.wait_for_neutral()                   # what has been read before says nothing about now
    op._step_hand(source.read(), time.monotonic(), 0)
    assert not op.neutral


def test_only_the_newest_camera_request_reaches_the_sender():
    class Slow:
        asked = []

        def names(self):
            self.asked.append("names")
            time.sleep(0.5)
            return ["top"]

        def connect(self, sdp):
            self.asked.append(sdp)
            return "answer to " + sdp

    link = QuestLink("127.0.0.1", 0, direct=False, cameras=Slow())
    try:
        with connect(f"ws://127.0.0.1:{link.port}/ws?token={link.token}", origin=f"http://127.0.0.1:{link.port}") as ws:
            ws.send(json.dumps({"cameras": {"id": 1}}))
            time.sleep(0.1)
            for number in (2, 3):
                ws.send(json.dumps({"cameras": {"id": number, "sdp": f"offer {number}"}}))
            answers = {}
            while 3 not in answers:
                answer = json.loads(ws.recv(5))["cameras"]
                answers[answer["id"]] = answer
            assert Slow.asked == ["names", "offer 3"] and 2 not in answers
            assert answers[3]["sdp"] == "answer to offer 3"
    finally:
        link.close()


def test_commands_made_on_old_state_do_not_move_the_anchor(rig):
    from makermods_station.teleop.wire import PoseCommand
    site, link, _ = rig
    o = Operating(site, link, deadman=lambda: False)
    try:
        o.enable()
        s = site.host.session
        pose = lambda press, echo, move: PoseCommand(   # noqa: E731
            s.follower.last_seq + 1, 0, True, echo, press, move, (1.0, 0.0, 0.0, 0.0), 1.0)
        with site.host.lock:
            now, newest = site.host.clock(), s.state_seq
            site.host._pose(s, pose(901, newest, (0.0, 0.0, 0.0)), now)
            assert s.reach.press == 901
            anchor = s.reach._anchor.copy()
            s.state_times[newest] = now - 1.0
            site.host._pose(s, pose(902, newest, (0.3, 0.0, 0.0)), now)
            site.host._pose(s, pose(901, newest, (0.3, 0.0, 0.0)), now)
            site.host._pose(s, pose(903, newest + 10000, (0.3, 0.0, 0.0)), now)
            assert s.reach.press == 901 and np.array_equal(s.reach._anchor, anchor)
    finally:
        o.stop()


def test_commands_that_a_gap_delayed_do_not_replay_the_hand_and_a_late_solver_stops_the_arm(rig):
    from makermods_station.teleop.wire import Command, PoseCommand
    site, link, _ = rig
    o = Operating(site, link, deadman=lambda: False)
    try:
        o.enable()
        s, host = site.host.session, site.host
        with host.lock:
            now, before = host.clock() + 1.0, s.state_seq
            measured = list(site.arm.get_joint_positions())
            stands = host.ik.chain.fk(np.array(measured[:6]))[:3, 3]

            def take(c, at):
                assert s.follower.receive(c, at, 0.0)
                s.last_command = (c.seq, 0, at)
                s.follower.tick(at, measured)
                return c

            def pose(press, move, at, echo, grip=1.0):
                s.state_times[echo] = at
                return take(host._pose(s, PoseCommand(s.follower.last_seq + 1, 0, True, echo, press, move,
                                                      (1.0, 0.0, 0.0, 0.0), grip), at), at)

            # The gap ends with a release of the press before it, and then come 0.4 s of what the hand did in it.
            release = Command(s.follower.last_seq + 1, 0, False, before, tuple(measured), 900)
            s.state_times[before] = now
            host._notice_gap(s, release, now)
            take(release, now)
            for k in range(1, 41):
                c = pose(901, (0.004 * k, 0.0, 0.0), now + 0.01 * k, before, grip=0.0)
                assert c.q == pytest.approx(measured)                       # the gripper too
            # The first command made after it only says where the hand is now; from there on it counts.
            pose(901, (0.2, 0.0, 0.0), now + 0.41, before + 1)
            anchor = s.reach._anchor.copy()
            assert np.allclose(anchor[:3, 3] + (0.2, 0.0, 0.0), stands)
            s.reach.late = lambda _: False
            pose(901, (0.21, 0.0, 0.0), now + 0.42, before + 1)
            assert np.array_equal(s.reach._anchor, anchor)
            s.reach.late = lambda _: True
            assert pose(901, (0.22, 0.0, 0.0), now + 0.43, before + 1).q[:6] == pytest.approx(measured[:6])
            assert s.follower.refused["solver_late"] == 1
            s.last_command = None       # received in the future, by the host's clock
    finally:
        o.stop()


def test_one_command_drives_two_arms_and_b_on_either_hand_ends_it(monkeypatch, capsys):
    sites = {"left": Site(), "right": Site()}
    link = QuestLink("127.0.0.1", 0, direct=False)
    headset = Headset(link)
    headset.left = {**headset.hand, "p": [-0.2, 1.0, -0.3]}
    monkeypatch.setattr(quest_mod, "link_for", lambda a: link)
    monkeypatch.setattr("builtins.input", lambda _: "clear")
    args = build_parser().parse_args(["teleop", "drive"] + [
        x for hand, s in sites.items() for x in ("--arm", f"{hand}=127.0.0.1:{s.http.server_port},quest3s:{hand}")])
    ended = []
    thread = threading.Thread(target=lambda: ended.append(drive_arms(TOKEN, args)), daemon=True)
    phase = lambda hand: (sites[hand].host.status()["teleop"] or {}).get("phase")     # noqa: E731
    try:
        time.sleep(0.5)     # the sites want the arms to have stood still
        thread.start()
        assert until(lambda: all(phase(h) == "held" for h in sites), 10.0)
        time.sleep(0.3)
        headset.press(a=True)                                        # the right hand only
        assert until(lambda: phase("right") in ("syncing", "following"), 3.0)
        assert phase("left") == "held"
        headset.left = {**headset.hand, "p": [-0.2, 1.0, -0.3]}
        assert until(lambda: all(phase(h) in ("syncing", "following") for h in sites), 3.0)
        headset.left = {"tracked": False, "b": True}
        thread.join(8.0)
        assert ended == [0]
        assert all(s.host.torque_on for s in sites.values())         # both hold until they are parked
        told = capsys.readouterr().err
        assert "left: torque is ON" in told and "right: torque is ON" in told
        assert until(lambda: phase("right") in ("held", None), 1.0)
    finally:
        headset.close()
        link.close()
        for s in sites.values():
            s.close()


def test_over_usb_the_frames_stay_on_the_cable(monkeypatch):
    monkeypatch.setattr(quest_mod, "_links", {})
    monkeypatch.setattr(quest_mod, "reverse_over_usb", lambda port: True)
    monkeypatch.setattr(quest_mod, "saved_token", lambda: "t")
    link = quest_mod.shared_link("127.0.0.1", 0)
    try:
        assert link.direct is None
    finally:
        link.close()


def test_the_page_opens_in_the_headset_only_when_asked_and_the_address_is_printed_otherwise(monkeypatch, capsys):
    opened = []
    monkeypatch.setattr(quest_mod, "reverse_over_usb", lambda port: True)
    monkeypatch.setattr(quest_mod, "saved_token", lambda: "t")
    monkeypatch.setattr(quest_mod, "open_in_headset", lambda url: opened.append(url) or len(opened) == 1)
    for open_page, said in ((False, "Open in the headset's browser: http://localhost:"), (True, "is open in the headset"),
                            (True, "Open in the headset's browser: http://localhost:")):
        monkeypatch.setattr(quest_mod, "_links", {})
        link = quest_mod.shared_link("127.0.0.1", 0, open_page=open_page)
        link.close()
        assert said in capsys.readouterr().out
    assert len(opened) == 2 and opened[0].startswith("http://localhost:") and opened[0].endswith("/#token=t")


def test_the_cameras_take_a_token_given_directly_or_in_a_file(monkeypatch, tmp_path):
    made = []
    monkeypatch.setattr(quest_mod, "shared_link", lambda bind, port, cameras=None, open_page=False: made.append(cameras))
    (tmp_path / "token").write_text("from-a-file\n")
    for given in ({"camera_token": "paired"}, {"camera_token_file": str(tmp_path / "token")}, {}):
        quest_mod.link_for(SimpleNamespace(action="drive", cameras="http://192.0.2.1:8700/cameras", **given))
    assert [(c.url, c.token) if c else None for c in made] == [
        ("http://192.0.2.1:8700/cameras", "paired"), ("http://192.0.2.1:8700/cameras", "from-a-file"), None]


def test_a_camera_token_file_is_read_only_when_the_cameras_are_shown(monkeypatch, tmp_path):
    made = []
    monkeypatch.setattr(quest_mod, "shared_link", lambda bind, port, cameras=None, open_page=False: made.append(cameras))
    missing = str(tmp_path / "no-such-file")
    quest_mod.link_for(SimpleNamespace(action="drive", cameras=None, camera_token_file=missing))
    quest_mod.link_for(SimpleNamespace(action="dashboard", cameras="http://192.0.2.1:8700", camera_token_file=missing))
    assert made == [None, None]


def test_a_stop_pressed_in_an_earlier_session_does_not_end_a_new_one():
    now = [100.0]
    link, socket = QuestLink("127.0.0.1", 0, direct=False, clock=lambda: now[0]), object()

    def give(page, t, stops, stopped):
        link._take(socket, json.dumps({"page": page, "stops": stops, "stopped": stopped, "t": t, "hands": {}}), "socket")

    try:
        now[0] = 102.0
        give("left open", 60_000.0, 1, 50_000.0)
        assert link.stops == 0
        give("left open", 60_010.0, 2, 60_010.0)
        assert link.stops == 1
        give("loaded since", 65_000.0, 1, 64_000.0)
        assert link.stops == 2
    finally:
        link.close()
