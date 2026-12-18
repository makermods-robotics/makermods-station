import math
import socket
import threading
import time

import pytest

pytest.importorskip("metal_arm")
from metal_arm.arm import ArmState
from metal_arm.testing import simulated_arm

from makermods_station.client import StationClient, StationError
from makermods_station.teleop import host as host_mod
from makermods_station.teleop.control import Limits
from makermods_station.teleop.host import Host, make_http
from makermods_station.teleop.operator import Operator

TOKEN = "t" * 32


class Leader:
    def __init__(self, joints):
        self.q, self.silent = [0.0] * len(joints), False

    def read(self):
        return None if self.silent else list(self.q)

    def close(self):
        pass


class Site:
    def __init__(self, allow_motion=True):
        self.arm, self.sim = simulated_arm()
        self.arm.connect()
        self.host = Host(self.arm, "127.0.0.1", 0, Limits(), allow_motion)
        self.http = make_http(self.host, "127.0.0.1", 0, TOKEN)
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.loop = threading.Thread(target=self.host.run, daemon=True)
        self.loop.start()
        self.client = StationClient(f"127.0.0.1:{self.http.server_port}", TOKEN)
        self.client.timeout = 60.0

    def close(self):
        if self.host.torque_on:
            self.arm.stop()
        self.host.close()
        self.loop.join(2.0)
        self.http.shutdown()
        self.arm.disconnect()


@pytest.fixture(autouse=True)
def short_quiet_time(monkeypatch):
    monkeypatch.setattr(host_mod, "HANDLED_QUIET_S", 0.2)


@pytest.fixture
def site():
    s = Site()
    yield s
    s.close()


def until(condition, seconds=10.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


class Driver:
    def __init__(self, site):
        self.pressed = False
        self.op_host = site.host
        self.op = Operator(site.client, Leader, lambda: self.pressed)
        self.thread = threading.Thread(target=self.op.run, args=(60.0,), daemon=True)

    def start(self):
        self.thread.start()
        assert until(lambda: self.op.latest is not None)

    def enable(self):
        self.op.client._post("/v1/teleop/enable", {"session": self.op.session, "confirm_clear": True})
        follower = self.op_host.session.follower
        assert until(lambda: not follower._needs_release)

    def phase(self, name):
        return until(lambda: self.op.latest.phase == name)


def test_a_wrong_token_is_refused(site):
    with pytest.raises(StationError) as e:
        StationClient(site.client.url, "wrong").status()
    assert e.value.status == 401


def test_a_host_that_is_exiting_does_not_turn_torque_on(site):
    d = Driver(site)
    d.start()
    site.host.exit_asked = True
    assert until(site.host.done.is_set)
    with pytest.raises(StationError) as e:
        d.enable()
    assert e.value.status == 409 and "shutting down" in e.value.message
    assert not site.host.torque_on and site.arm.state is ArmState.CONNECTED


def test_a_read_only_host_streams_encoders_and_never_enables():
    s = Site(allow_motion=False)
    try:
        d = Driver(s)
        d.pressed = True
        d.start()
        with pytest.raises(StationError, match="allow-motion"):
            s.client._post("/v1/teleop/enable", {"session": d.op.session, "confirm_clear": True})
        time.sleep(0.5)
        assert d.op.latest.phase == "disarmed" and s.arm.state is ArmState.CONNECTED
        assert d.op.summary()["rtt_ms"]["p50"] < 50
    finally:
        s.close()


def test_enable_needs_confirmation_and_rest(site):
    d = Driver(site)
    body = {"session": d.op.session}
    with pytest.raises(StationError) as e:
        site.client._post("/v1/teleop/enable", body)
    assert e.value.status == 422
    site.sim.motor("shoulder_lift").position = -0.5 * site.arm.config.joints[1].direction
    time.sleep(0.5)
    with pytest.raises(StationError, match="rest"):
        site.client._post("/v1/teleop/enable", {**body, "confirm_clear": True})
    assert site.arm.state is ArmState.CONNECTED


def test_drive_release_lose_the_operator_and_park(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    d.enable()
    assert d.phase("held")
    d.op.source.q[0] = 0.3
    d.pressed = True
    assert d.phase("following")
    assert until(lambda: abs(site.sim.positions[0] - 0.3) < 0.02)
    d.pressed = False
    assert d.phase("held")
    d.op.source.q[0] = 0.0
    time.sleep(0.3)
    assert site.sim.positions[0] == pytest.approx(0.3, abs=0.03)

    d.pressed = True
    assert until(lambda: site.sim.positions[0] < 0.25)
    d.op.sock.close()
    assert until(lambda: site.host.status()["teleop"]["phase"] == "held", 2.0)
    before = site.sim.positions[0]
    time.sleep(0.5)
    assert site.sim.positions[0] == pytest.approx(before, abs=0.03) and site.arm.state is ArmState.ENABLED

    with pytest.raises(StationError) as e:
        site.client._post("/v1/stop")
    assert e.value.status == 422
    assert site.client._post("/v1/stop", {"confirm_clear": True}) == {"torque": "off", "unconfirmed_motors": []}
    assert math.degrees(abs(site.sim.positions[0])) < 3


def test_a_live_session_is_not_replaced(site):
    d = Driver(site)
    d.start()
    with pytest.raises(StationError, match="active"):
        site.client._post("/v1/teleop/sessions")


def test_a_motor_fault_holds(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    d.enable()
    d.pressed = True
    assert d.phase("following") or d.phase("syncing")
    site.sim.fault("elbow_flex")
    assert d.phase("fault")
    site.sim.fault("elbow_flex", False)
    site.arm.estop()


def test_garbage_datagrams_do_not_disturb_the_host(site):
    d = Driver(site)
    d.start()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for n in (0, 1, 60, 1200, 4000):
            s.sendto(b"\xff" * n, ("127.0.0.1", site.host.udp_port))
    seq = d.op.latest.seq
    assert until(lambda: d.op.latest.seq > seq + 20)


def test_enable_is_refused_while_someone_moves_the_arm(site, monkeypatch):
    monkeypatch.setattr(host_mod, "HANDLED_QUIET_S", 30.0)
    d = Driver(site)
    site.sim.motor("wrist_roll").position = 0.2
    time.sleep(0.3)
    with pytest.raises(StationError, match="moved by hand"):
        site.client._post("/v1/teleop/enable", {"session": d.op.session, "confirm_clear": True})
    assert site.arm.state is ArmState.CONNECTED


def test_what_was_sent_before_torque_cannot_move_the_arm_while_it_comes_on(site):
    session = site.client._post("/v1/teleop/sessions")
    time.sleep(0.3)
    old = site.host.session.follower
    enable, acted = site.arm.enable, []

    def enable_then_tick(**kwargs):
        enable(**kwargs)
        old._deadman, old._press_pending, old._needs_release = True, True, False
        old._goal, old._accepted_at = [0.2] * len(site.host.joints), site.host.clock()
        site.host._control()
        acted.append(old.phase)

    site.arm.enable = enable_then_tick
    site.client._post("/v1/teleop/enable", {"session": session["session"], "confirm_clear": True})
    assert acted == ["held"] and site.host.session.follower is not old
    assert site.host.session.follower.phase == "held"


def test_a_press_made_before_torque_came_on_never_moves_the_arm(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    d.op.source.q[0] = 0.3
    send, delayed = d.op._send, []

    def hold_back(c):
        d.op.sent += 1
        delayed.append(c)

    d.op._send = hold_back
    assert until(lambda: len(delayed) > 5)
    d.pressed = True
    assert until(lambda: delayed[-1].deadman)
    d.op.client._post("/v1/teleop/enable", {"session": d.op.session, "confirm_clear": True})
    d.op._send = lambda c: None
    d.op.sent -= len(delayed)
    for c in delayed:
        send(c)
    follower = site.host.session.follower
    assert until(lambda: follower.refused.get("stale_echo", 0) > 0)
    d.op._send = send
    accepted = follower.accepted
    assert until(lambda: follower.accepted > accepted + 30)
    assert follower.phase == "held" and site.sim.positions[0] == pytest.approx(0.0, abs=0.01)
    d.pressed = False
    assert until(lambda: not follower._needs_release)
    d.pressed = True
    assert until(lambda: site.sim.positions[0] > 0.05)


def test_a_park_that_arrives_while_torque_comes_on_waits_and_then_parks(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    enable, entered, go, answers = site.arm.enable, threading.Event(), threading.Event(), []

    def slow(**kwargs):
        entered.set()
        go.wait(10.0)
        return enable(**kwargs)

    site.arm.enable = slow
    threading.Thread(target=d.enable, daemon=True).start()
    assert entered.wait(5.0)
    stop, asked = site.host.stop, threading.Event()

    def seen(confirm_clear):
        asked.set()
        return stop(confirm_clear)

    site.host.stop = seen
    park = threading.Thread(target=lambda: answers.append(site.client._post("/v1/stop", {"confirm_clear": True})), daemon=True)
    park.start()
    assert asked.wait(5.0)
    time.sleep(0.2)
    assert not answers
    go.set()
    park.join(60.0)
    assert answers and answers[0]["torque"] == "off" and site.arm.state is ArmState.CONNECTED


def test_the_session_that_asked_for_torque_cannot_be_closed_while_it_comes_on(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    enable, entered, go = site.arm.enable, threading.Event(), threading.Event()

    def slow(**kwargs):
        entered.set()
        go.wait(10.0)
        return enable(**kwargs)

    site.arm.enable = slow
    asking = threading.Thread(target=d.enable, daemon=True)
    asking.start()
    assert entered.wait(5.0)
    with pytest.raises(StationError):
        site.client._request("DELETE", f"/v1/teleop/sessions/{d.op.session}")
    go.set()
    asking.join(30.0)
    assert site.host.torque_on and site.host.session is not None


def test_a_release_and_a_new_press_while_the_leader_gave_no_reading_start_with_a_slow_sync(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    d.enable()
    d.pressed = True
    assert d.phase("following")
    d.op.source.silent = True
    d.pressed = False
    time.sleep(0.15)
    d.pressed = True
    time.sleep(0.2)
    d.op.source.q[0] = 0.3
    d.op.source.silent = False
    seen = set()
    assert until(lambda: seen.add(d.op.latest.phase) or abs(site.sim.positions[0] - 0.3) < 0.02)
    assert "syncing" in seen


def test_told_to_exit_with_torque_on_the_host_holds_and_stays(site):
    d = Driver(site)
    d.start()
    time.sleep(0.3)
    d.enable()
    d.pressed = True
    assert d.phase("following")
    site.host.exit_asked = True
    assert d.phase("fault")
    assert not site.host.done.is_set() and site.arm.state is ArmState.ENABLED
    site.client._post("/v1/stop", {"confirm_clear": True})
    site.host.exit_asked = True
    assert until(site.host.done.is_set)


def test_motors_that_did_not_confirm_torque_off_are_reported(site):
    site.arm.unconfirmed_disable = [3]
    assert site.client.status()["unconfirmed_motors"] == [3]
    assert site.client._post("/v1/stop", {"confirm_clear": True}) == {"torque": "off", "unconfirmed_motors": [3]}


def test_a_motor_that_reports_torque_while_the_arm_counts_as_off_is_reported(site):
    assert site.client.status()["unconfirmed_motors"] == []
    site.sim.motors["elbow_flex"].enabled = True
    assert until(lambda: len(site.client.status()["unconfirmed_motors"]) == 1)
    site.sim.motors["elbow_flex"].enabled = False
