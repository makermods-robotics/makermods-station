import json
import threading
import time
import urllib.request

import pytest

pytest.importorskip("metal_arm")
from metal_arm.arm import ArmState

from makermods_station.client import StationError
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


def test_a_park_that_fails_on_one_arm_still_parks_the_other(ready):
    client = ready.sites[0].client
    post = client._post

    def unreachable(path, body=None):
        if path == "/v1/stop":
            raise StationError(0, "unreachable")
        return post(path, body)

    client._post = unreachable
    ready.cockpit.park(True)
    assert "left: unreachable" in ready.cockpit.message
    assert ready.sites[1].arm.state is ArmState.CONNECTED and ready.sites[0].arm.state is ArmState.ENABLED


def test_a_park_that_leaves_a_motor_unconfirmed_says_so(ready):
    client = ready.sites[0].client
    post = client._post
    client._post = lambda path, body=None: {**post(path, body), **({"unconfirmed_motors": [3]} if path == "/v1/stop" else {})}
    ready.cockpit.park(True)
    assert "left" in ready.cockpit.message and "[3]" in ready.cockpit.message
    assert all(s.arm.state is ArmState.CONNECTED for s in ready.sites)


class Readings:
    """A driver that reports what the test sets."""

    def __init__(self, name):
        self.spec, self.error, self.phase, self.silent, self.round_trip = ArmSpec(name, None, None), None, "held", 0.0, 0.05
        self.held_since = self.refusing_since = None
        self.released = False      # a leader with a clutch of its own has let go

    def silent_s(self):
        return self.silent

    def leader_silent_s(self):
        return 0.0

    def hears_commands(self):
        return True

    def acknowledged(self, seq):
        return True

    def sent(self):
        return 0

    def round_trip_s(self):
        return self.round_trip

    def idle(self):
        return self.released

    def stop_asked(self):
        return False

    def fresh_start(self):
        pass


def watched(*drivers):
    now = [0.0]
    cockpit = Cockpit([], clock=lambda: now[0])
    cockpit.done.set()
    cockpit.drivers = list(drivers)

    def run(seconds, *phases):
        for _ in range(round(seconds / cockpit_mod.WATCH_S)):
            now[0] += cockpit_mod.WATCH_S
            for d, phase in zip(drivers, phases):
                d.phase = phase
            cockpit.seen("page")
            cockpit._check()

    cockpit.start("page", 1)
    return cockpit, now, run


def test_no_resume_over_a_link_too_slow_for_a_press_to_be_accepted():
    left, right = Readings("left"), Readings("right")
    cockpit, _, run = watched(left, right)
    run(0.5, "following", "following")
    left.silent = 2.0
    run(0.1, "held", "held")
    left.silent, left.round_trip, paused = 0.0, 0.6, cockpit.paused_at
    for _ in range(40):
        run(cockpit_mod.WATCH_S, "held", "held")
        assert cockpit.engaged and cockpit.paused_at == paused
    left.round_trip = 0.1
    run(1.0, "held", "held")
    assert cockpit.paused_at is None


def test_arms_that_never_move_together_again_end_control_when_the_outage_has_lasted_too_long():
    left, right = Readings("left"), Readings("right")
    cockpit, now, run = watched(left, right)
    run(0.5, "following", "following")
    left.silent = 2.0
    run(0.1, "held", "held")
    paused = now[0]
    assert cockpit.paused_at is not None
    left.silent = 0.0
    run(1.0, "held", "held")
    assert cockpit.engaged and cockpit.paused_at is None
    while cockpit.engaged and now[0] < paused + 60.0:
        run(0.1, "following", "held")
        run(0.1, "held", "following")
    assert "has not held" in cockpit.message and now[0] - paused == pytest.approx(cockpit_mod.MAX_OUTAGE_S, abs=0.5)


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


def test_a_short_stall_is_ridden_out_without_pausing_either_arm(ready):
    ready.start()
    ready.follow()
    healthy = ready.cockpit.drivers[1].op
    send, pressed = healthy._send, []
    healthy._send = lambda c: (pressed.append(c.deadman), send(c))
    restore = cut_link(ready.cockpit.drivers[0].op)
    assert keep_page_alive(ready, 1.0, lambda: ready.sites[0].host.session.follower.phase == "held")
    keep_page_alive(ready, 0.2)
    restore()
    assert keep_page_alive(ready, 1.0, lambda: ready.phases() == ["following"] * 2)
    assert ready.cockpit.paused_at is None and ready.cockpit.message == ""
    assert len(pressed) > 20 and all(pressed)


def test_a_leader_that_moved_far_during_a_short_stall_gets_a_slow_sync_without_a_pause(ready):
    ready.start()
    ready.follow()
    restore = cut_link(ready.cockpit.drivers[0].op)
    assert keep_page_alive(ready, 1.0, lambda: ready.sites[0].host.session.follower.phase == "held")
    ready.leaders["left"].q[0] = 1.6
    restore()
    assert keep_page_alive(ready, 1.0, lambda: ready.sites[0].host.session.follower.phase == "syncing")
    assert keep_page_alive(ready, 8.0, lambda: abs(ready.sites[0].sim.positions[0] - 1.6) < 0.03)
    assert ready.phases() == ["following"] * 2 and ready.cockpit.paused_at is None and ready.cockpit.message == ""


def test_no_resume_while_one_arm_only_sends_telemetry_back(ready):
    ready.start()
    ready.follow()
    op = ready.cockpit.drivers[0].op
    send, op._send = op._send, lambda c: None
    assert keep_page_alive(ready, 3.0, lambda: ready.cockpit.paused_at is not None)
    keep_page_alive(ready, 1.5)
    assert ready.cockpit.paused_at is not None and ready.phases() == ["held"] * 2
    op._send = send
    assert keep_page_alive(ready, 3.0, lambda: ready.phases() == ["following"] * 2)


def test_an_arm_that_does_not_start_again_after_a_resume_pauses_again_instead_of_stopping(ready):
    ready.start()
    ready.follow()
    op = ready.cockpit.drivers[0].op
    send, op._send = op._send, lambda c: None
    assert keep_page_alive(ready, 3.0, lambda: ready.cockpit.paused_at is not None)
    first = ready.cockpit.paused_at
    op._send = lambda c: None if c.deadman else send(c)
    assert keep_page_alive(ready, 5.0, lambda: ready.cockpit.paused_at not in (None, first))
    assert ready.cockpit.engaged and "did not start again" in ready.cockpit.message
    op._send = send
    assert keep_page_alive(ready, 5.0, lambda: ready.phases() == ["following"] * 2 and ready.cockpit.outage_since is None)


def test_no_resume_when_commands_stop_arriving_after_one_release(ready):
    ready.start()
    ready.follow()
    driver = ready.cockpit.drivers[0]
    send, driver.op._send = driver.op._send, lambda c: None
    assert keep_page_alive(ready, 3.0, lambda: ready.cockpit.paused_at is not None)
    driver.op._send = send
    assert keep_page_alive(ready, 1.0, lambda: driver.acknowledged(ready.cockpit.sent_at_pause[driver.spec.name]))
    driver.op._send = lambda c: None
    keep_page_alive(ready, 1.5)
    assert ready.cockpit.paused_at is not None and ready.phases() == ["held"] * 2


def test_a_failing_check_stops_control_and_the_watch_carries_on(ready):
    ready.start()
    ready.follow()
    ready.cockpit._judge = lambda: 1 / 0
    assert keep_page_alive(ready, 3.0, lambda: not ready.cockpit.engaged)
    assert "check failed" in ready.cockpit.message
    del ready.cockpit._judge
    assert until(lambda: ready.phases() == ["held"] * 2)
    ready.start()
    ready.follow()
    assert until(lambda: not ready.cockpit.engaged, 5.0)
    assert "went quiet" in ready.cockpit.message


def test_a_leader_that_stops_answering_ends_control_and_refuses_a_new_start(ready):
    ready.start()
    ready.follow()
    ready.leaders["left"].read = lambda: None
    assert keep_page_alive(ready, 2.0, lambda: not ready.cockpit.engaged)
    assert "leader is not answering" in ready.cockpit.message
    assert until(lambda: ready.phases() == ["held"] * 2)
    ready.cockpit.message = ""
    ready.start()
    assert not ready.cockpit.engaged and "leader is not answering" in ready.cockpit.message


def test_an_arm_whose_clutch_is_released_holds_for_as_long_as_it_likes():
    arm = Readings("right")
    arm.released = True
    cockpit, _, run = watched(arm)
    run(5.0, "held")
    assert cockpit.engaged and cockpit.paused_at is None
    # Each grip has the usual time to show as moving, however long ago control started.
    arm.released = False
    run(0.5, "held")
    assert cockpit.engaged
    run(1.0, "following")
    arm.released = True
    run(3.0, "held")
    assert cockpit.engaged and cockpit.paused_at is None


def test_an_arm_that_does_not_move_after_its_clutch_is_pressed_ends_control():
    arm = Readings("right")
    arm.released = True
    cockpit, _, run = watched(arm)
    run(3.0, "held")
    arm.released = False
    run(1.5, "held")
    assert not cockpit.engaged and "did not start" in cockpit.message
