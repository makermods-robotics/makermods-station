import json
import threading
import time
import urllib.request

import pytest

pytest.importorskip("metal_arm")
from metal_arm.arm import ArmState

from makermods_station.teleop import cockpit as cockpit_mod
from makermods_station.teleop.cockpit import ArmSpec, Cockpit
from makermods_station.teleop.dashboard import make_dashboard
from test_teleop_host import Site, short_quiet_time, until  # noqa: F401


class Leader:
    def __init__(self, joints):
        self.q, self.broken = [0.0] * len(joints), False

    def read(self):
        if self.broken:
            raise RuntimeError("leader unplugged")
        return list(self.q)

    def close(self):
        pass


class Rig:
    def __init__(self):
        self.sites, self.leaders = [Site(), Site()], {}
        self.cockpit = Cockpit([ArmSpec(n, s.client, self.opener(n)) for n, s in zip(("left", "right"), self.sites)])
        self.number = 0
        assert until(lambda: all(d.phase == "disarmed" for d in self.cockpit.drivers))
        time.sleep(0.3)

    def opener(self, name):
        def open_leader(joints):
            self.leaders[name] = Leader(joints)
            return self.leaders[name]
        return open_leader

    def phases(self):
        return [d.phase for d in self.cockpit.drivers]

    def start(self):
        self.number += 1
        self.cockpit.start("page", self.number)

    def follow(self, seconds=3.0):
        """Keep the page alive until both arms follow."""
        end = time.monotonic() + seconds
        while time.monotonic() < end and self.phases() != ["following"] * 2:
            self.cockpit.seen("page")
            time.sleep(0.02)
        assert self.phases() == ["following"] * 2

    def close(self):
        self.cockpit.close()
        for s in self.sites:
            s.close()


@pytest.fixture
def rig():
    r = Rig()
    yield r
    r.close()


@pytest.fixture
def ready(rig):
    rig.cockpit.torque_on(True)
    assert until(lambda: rig.phases() == ["held"] * 2)
    time.sleep(0.2)
    return rig


def test_nothing_starts_with_torque_off_or_without_confirmation(rig):
    rig.start()
    assert not rig.cockpit.engaged and "torque" in rig.cockpit.message
    rig.cockpit.torque_on(False)
    assert "confirm_clear" in rig.cockpit.message
    assert all(s.arm.state is ArmState.CONNECTED for s in rig.sites)


def test_one_press_drives_both_arms_and_one_press_holds_both(ready):
    ready.start()
    ready.follow()
    ready.cockpit.stop("stopped", "page", 99)
    assert until(lambda: ready.phases() == ["held"] * 2, 1.0)
    assert all(s.arm.state is ArmState.ENABLED for s in ready.sites)


def test_a_start_that_arrives_after_its_stop_is_ignored(ready):
    ready.cockpit.stop("stopped", "page", 8)
    ready.cockpit.start("page", 7)
    assert not ready.cockpit.engaged


def test_control_stops_when_the_page_goes_quiet_and_other_pages_do_not_count(ready):
    ready.start()
    ready.follow()
    end = time.monotonic() + cockpit_mod.PAGE_SILENT_S + 1.0
    while time.monotonic() < end:
        ready.cockpit.seen("another page")
        time.sleep(0.02)
    assert not ready.cockpit.engaged and "quiet" in ready.cockpit.message
    assert ready.phases() == ["held"] * 2


def test_one_leader_failing_holds_both_arms(ready):
    ready.start()
    ready.follow()
    ready.leaders["left"].broken = True
    assert until(lambda: not ready.cockpit.engaged, 1.0)
    assert "unplugged" in ready.cockpit.message
    assert until(lambda: all(s.host.status()["teleop"] is None or s.host.status()["teleop"]["phase"] == "held"
                             for s in ready.sites), 2.0)


def test_one_arm_faulting_holds_both_and_needs_a_new_press(ready):
    ready.start()
    ready.follow()
    ready.sites[1].host.session.follower.fault("test")
    assert until(lambda: not ready.cockpit.engaged, 0.5)
    assert until(lambda: ready.phases() == ["held", "fault"], 1.0)
    ready.start()
    assert not ready.cockpit.engaged
    assert until(lambda: ready.phases() == ["held"] * 2, 5.0)


def cut_link(op):
    """Both directions of one operator's UDP link, until the returned function is called."""
    send, opened = op._send, op.channel.open_state
    op._send, op.channel.open_state = (lambda c: None), (lambda data: None)

    def restore():
        op._send, op.channel.open_state = send, opened
    return restore


def keep_page_alive(rig, seconds, condition=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not condition():
        rig.cockpit.seen("page")
        time.sleep(0.02)
    return condition()


def test_a_lost_link_holds_both_arms_then_they_resume_slowly_toward_the_leaders(ready):
    ready.start()
    ready.follow()
    restore = cut_link(ready.cockpit.drivers[0].op)
    assert keep_page_alive(ready, 2.0, lambda: ready.cockpit.paused_at is not None)
    assert keep_page_alive(ready, 2.0, lambda: all(s.host.session.follower.phase == "held" for s in ready.sites))
    ready.leaders["left"].q[0] = 0.5
    keep_page_alive(ready, 3.0)
    assert ready.cockpit.engaged and abs(ready.sites[0].sim.positions[0]) < 0.03
    restore()
    peak, last, when = 0.0, ready.sites[0].sim.positions[0], time.monotonic()
    end = time.monotonic() + 1.8
    while time.monotonic() < end:
        ready.cockpit.seen("page")
        time.sleep(0.1)
        now, position = time.monotonic(), ready.sites[0].sim.positions[0]
        peak, last, when = max(peak, abs(position - last) / (now - when)), position, now
    assert 0.02 < last and peak < 0.6
    assert keep_page_alive(ready, 5.0, lambda: ready.phases() == ["following"] * 2)
    assert keep_page_alive(ready, 2.0, lambda: abs(ready.sites[0].sim.positions[0] - 0.5) < 0.03)


def test_a_long_outage_needs_a_new_press(ready, monkeypatch):
    monkeypatch.setattr(cockpit_mod, "MAX_OUTAGE_S", 1.0)
    ready.start()
    ready.follow()
    restore = cut_link(ready.cockpit.drivers[0].op)
    assert keep_page_alive(ready, 4.0, lambda: not ready.cockpit.engaged)
    restore()
    keep_page_alive(ready, 1.5)
    assert ready.phases() == ["held"] * 2 and "press start" in ready.cockpit.message


def test_stop_during_an_outage_stays_stopped(ready):
    ready.start()
    ready.follow()
    restore = cut_link(ready.cockpit.drivers[0].op)
    assert keep_page_alive(ready, 2.0, lambda: ready.cockpit.paused_at is not None)
    ready.cockpit.stop("stopped", "page", 50)
    restore()
    keep_page_alive(ready, 1.5)
    assert not ready.cockpit.engaged and ready.phases() == ["held"] * 2


def test_park_returns_both_arms_and_opens_new_sessions(ready):
    ready.start()
    ready.follow()
    ready.cockpit.park(True)
    assert not ready.cockpit.engaged
    assert all(s.arm.state is ArmState.CONNECTED for s in ready.sites)
    assert until(lambda: ready.phases() == ["disarmed"] * 2, 5.0)


def test_a_driven_arm_shows_its_udp_readings_and_torque():
    site = Site()
    server = make_dashboard([ArmSpec("left", site.client, Leader)], "http://127.0.0.1:9", "t", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def arm():
        request = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/arm", headers={"Authorization": "x"})
        return json.load(urllib.request.urlopen(request, timeout=5))["arms"][0]

    try:
        assert until(lambda: arm()["state"] is not None)
        assert arm()["status"]["torque"] == "off" and arm()["age_ms"] < 500
        assert len(arm()["state"]["q"]) == len(site.arm.joint_names)
        time.sleep(0.3)
        server.cockpit.torque_on(True)
        assert until(lambda: arm()["status"]["torque"] == "on")
    finally:
        server.shutdown()
        server.server_close()
        site.close()
