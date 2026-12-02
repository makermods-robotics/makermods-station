import math

import pytest

pytest.importorskip("metal_arm")
from metal_arm.teleop import SpeedCap

from makermods_station.teleop.control import Follower, Limits
from makermods_station.teleop.wire import Channel, Command, State

DT = 0.01
L = Limits()


class Bench:
    """A perfect arm, an operator and a clock."""

    def __init__(self, limits=L, joints=2):
        self.f = Follower([(-3.0, 3.0)] * joints, limits, SpeedCap)
        self.q = [0.0] * joints
        self.now, self.seq, self.holds = 100.0, 0, 0
        self.blocked = False

    def send(self, q, deadman=True, echo=0.05):
        self.seq += 1
        return self.f.receive(Command(self.seq, 0, deadman, 1, tuple(q)), self.now, echo)

    def tick(self):
        self.now += DT
        a = self.f.tick(self.now, self.q)
        self.holds += a.hold
        if a.target is not None and not self.blocked:
            self.q = list(a.target)
        return a

    def run(self, seconds, q=None, deadman=True, echo=0.05):
        peak = 0.0
        for _ in range(round(seconds / DT)):
            if q is not None:
                self.send(q, deadman, echo)
            before = list(self.q)
            self.tick()
            peak = max(peak, *(abs(a - b) / DT for a, b in zip(self.q, before)))
        return peak

    def engage(self, q):
        self.run(0.1, q, deadman=False)
        self.run(0.5, q)
        assert self.f.phase == "following"


def test_a_press_is_required_and_syncs_slowly():
    b = Bench()
    b.run(0.5, [0.5, 0.0])
    assert b.f.phase == "held" and b.q == [0.0, 0.0]
    b.run(0.1, [0.5, 0.0], deadman=False)
    assert b.run(1.0, [0.5, 0.0]) <= L.sync_velocity + 1e-9
    assert b.f.phase == "syncing"
    b.run(2.0, [0.5, 0.0])
    assert b.f.phase == "following" and b.q[0] == pytest.approx(0.5, abs=1e-3)


def test_release_holds_at_the_next_tick():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.2, [1.0, 0.0])
    b.send([1.0, 0.0], deadman=False)
    assert b.tick().hold and b.f.phase == "held"
    assert b.run(1.0, [1.0, 0.0], deadman=False) == 0.0


def test_speed_and_acceleration_stay_bounded_while_following():
    b = Bench()
    b.engage([0.0, 0.0])
    assert b.run(2.0, [2.0, -2.0]) <= L.max_velocity + 1e-9


def test_short_gap_resumes_when_the_leader_stayed_close():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.5)
    assert b.f.phase == "held"
    b.run(0.1, [0.1, 0.0])
    assert b.f.phase == "following"


@pytest.mark.parametrize("gap, target", [(0.5, 0.5), (1.5, 0.0), (3.0, 0.5)])
def test_a_long_gap_or_a_moved_leader_needs_release_and_press(gap, target):
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(gap)
    assert b.run(1.0, [target, 0.0]) == 0.0 and b.f.phase == "held"
    b.run(0.1, [target, 0.0], deadman=False)
    assert 0.0 <= b.run(0.5, [target, 0.0]) <= L.sync_velocity + 1e-9
    assert b.f.phase in ("syncing", "following")


def test_a_paused_site_notices_the_gap_before_the_packet_that_ends_it():
    b = Bench()
    b.engage([0.0, 0.0])
    b.now += 2.0
    b.send([0.5, 0.0])
    b.tick()
    assert b.run(0.5, [0.5, 0.0]) == 0.0 and b.f.phase == "held"


def test_a_gap_during_sync_never_resumes_by_itself():
    b = Bench()
    b.run(0.1, [1.0, 0.0], deadman=False)
    b.run(0.3, [1.0, 0.0])
    assert b.f.phase == "syncing"
    b.run(0.4)
    assert b.run(0.5, [b.q[0], 0.0]) == 0.0 and b.f.phase == "held"


def test_old_duplicate_stale_and_malformed_commands_are_refused():
    b = Bench()
    b.engage([0.0, 0.0])
    assert not b.f.receive(Command(b.seq, 0, True, 1, (1.0, 0.0)), b.now, 0.05)
    assert not b.send([1.0, 0.0], echo=L.max_echo_age_s + 0.01)
    assert not b.send([1.0, 0.0], echo=None)
    assert not b.send([math.nan, 0.0])
    assert not b.send([1.0])
    assert b.send([1.0, 0.0], deadman=False, echo=None)
    assert b.tick().hold


def test_steady_stale_echo_holds():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.4, [0.1, 0.0], echo=1.0)
    assert b.f.phase == "held"


def test_a_blocked_arm_faults_and_stays_faulted():
    b = Bench()
    b.engage([0.0, 0.0])
    b.blocked = True
    b.run(2.0, [1.0, 0.0])
    assert b.f.phase == "fault" and b.holds >= 1
    b.blocked = False
    b.run(0.2, [1.0, 0.0], deadman=False)
    assert b.run(1.0, [1.0, 0.0]) == 0.0


def test_lost_encoders_fault():
    b = Bench()
    b.engage([0.0, 0.0])
    b.q = [math.nan, 0.0]
    assert b.tick().hold and b.f.phase == "fault"


def test_targets_are_clamped_to_the_joint_limits():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(12.0, [9.0, 0.0])
    assert b.q[0] == pytest.approx(3.0, abs=1e-3)


def test_packets_round_trip_and_reject_tampering():
    ch = Channel(b"s" * 16, b"k" * 32)
    c = Command(7, 123, True, 5, (0.5, -0.25))
    data = ch.seal_command(c)
    assert ch.open_command(data) == c
    for i in range(len(data)):
        assert ch.open_command(data[:i] + bytes([data[i] ^ 1]) + data[i + 1:]) is None
    assert ch.open_command(data[:-1]) is None and ch.open_command(b"") is None
    assert ch.open_state(data) is None
    assert Channel(b"s" * 16, b"x" * 32).open_command(data) is None
    s = State(1, 2, "held", 7, 123, 50, (0.5, 1.0), (0.0, 0.0), (0.25, 0.0), (20.0, 21.0), (3, 65535))
    assert ch.open_state(ch.seal_state(s)) == s


def test_damping_lead_is_proportional_to_speed_ends_at_the_goal_and_respects_limits():
    f = Follower([(-3.0, 0.5)], L, SpeedCap, lead_s=[0.1])
    q, now, seq, ahead = [0.0], 10.0, 0, []

    def step(goal, deadman=True):
        nonlocal now, seq
        now, seq = now + DT, seq + 1
        f.receive(Command(seq, 0, deadman, 1, (goal,)), now, 0.05)
        a = f.tick(now, q)
        if a.target is not None:
            ahead.append(a.target[0] - f._shaper.position[0])
            assert a.target[0] <= 0.5
            q[0] = f._shaper.position[0]

    for _ in range(5):
        step(0.0, deadman=False)
    for _ in range(30):
        step(0.0)
    for _ in range(300):
        step(0.5)
    assert max(ahead) == pytest.approx(0.1 * L.max_velocity, abs=1e-6)
    assert ahead[-1] == pytest.approx(0.0, abs=1e-6) and q[0] == pytest.approx(0.5, abs=1e-3)


def test_a_free_joint_has_no_speed_cap_and_may_stay_short_of_its_target():
    b = Bench()
    b.f = Follower([(-3.0, 3.0)] * 2, L, SpeedCap, free=[False, True])
    b.run(0.1, [0.0, 2.0], deadman=False)
    b.send([0.0, 2.0])
    b.tick()
    assert b.q[1] == pytest.approx(2.0)
    b.blocked = True
    b.run(2.0, [0.0, -2.0])
    assert b.f.phase == "following"


def test_the_tool_works_only_while_following_and_after_a_seen_release():
    b = Bench()

    def send(trigger, deadman=True):
        b.seq += 1
        b.f.receive(Command(b.seq, 0, deadman, 1, (0.0, 0.0), trigger), b.now, 0.05)
        b.tick()

    send(True, deadman=False)
    for _ in range(50):
        send(True)
    assert b.f.phase == "following" and not b.f.tool_pressed
    send(False)
    assert not b.f.tool_pressed
    send(True)
    assert b.f.tool_pressed
    b.run(0.4)
    assert b.f.phase == "held" and not b.f.tool_pressed
    for _ in range(10):
        send(True)
    assert b.f.phase == "following" and not b.f.tool_pressed
    send(False)
    send(True)
    assert b.f.tool_pressed
    send(True, deadman=False)
    assert not b.f.tool_pressed
