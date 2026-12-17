import math

import pytest

pytest.importorskip("metal_arm")
from metal_arm.teleop import SpeedCap

from makermods_station.teleop.control import Follower, JointsTogether, Limits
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

    def send(self, q, deadman=True, echo=0.05, press=0):
        self.seq += 1
        return self.f.receive(Command(self.seq, 0, deadman, 1, tuple(q), press), self.now, echo)

    def tick(self):
        self.now += DT
        a = self.f.tick(self.now, self.q)
        self.holds += a.hold
        if a.target is not None and not self.blocked:
            self.q = list(a.target)
        return a

    def run(self, seconds, q=None, deadman=True, echo=0.05, press=0):
        peak = 0.0
        for _ in range(round(seconds / DT)):
            if q is not None:
                self.send(q, deadman, echo, press)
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


def test_after_a_short_gap_the_arm_catches_up_with_a_leader_it_could_have_followed():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.5)
    assert L.sync_velocity < b.run(1.0, [0.5, 0.0]) <= L.max_velocity + 1e-9
    assert b.f.phase == "following" and b.q[0] == pytest.approx(0.5, abs=0.02)


def test_after_a_short_gap_a_leader_that_moved_faster_than_the_arm_may_is_reached_slowly():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.5)
    assert 0.0 < b.run(1.0, [1.5, 0.0]) <= L.sync_velocity + 1e-9
    assert b.f.phase == "syncing"
    b.run(6.0, [1.5, 0.0])
    assert b.f.phase == "following" and b.q[0] == pytest.approx(1.5, abs=1e-3)


@pytest.mark.parametrize("gap, target", [(1.5, 0.0), (3.0, 0.5)])
def test_a_long_gap_needs_release_and_press(gap, target):
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(gap)
    assert b.run(1.0, [target, 0.0]) == 0.0 and b.f.phase == "held"
    b.run(0.1, [target, 0.0], deadman=False)
    assert 0.0 <= b.run(0.5, [target, 0.0]) <= L.sync_velocity + 1e-9
    assert b.f.phase in ("syncing", "following")


def test_a_new_press_whose_release_was_lost_in_the_gap_starts_with_a_slow_sync():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.5)
    assert b.f.phase == "held"
    assert 0.0 < b.run(1.0, [0.5, 0.0], press=1) <= L.sync_velocity + 1e-9
    assert b.f.phase == "syncing"


def test_a_new_press_ends_a_long_gap_without_its_release_arriving():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(1.5)
    assert b.run(0.5, [0.5, 0.0]) == 0.0
    assert 0.0 < b.run(0.5, [0.5, 0.0], press=1) <= L.sync_velocity + 1e-9


def test_the_first_press_needs_a_release_made_on_a_state_of_this_follower():
    b = Bench()
    assert b.send([0.5, 0.0], deadman=False, echo=None)
    assert b.run(0.5, [0.5, 0.0]) == 0.0 and b.f.phase == "held"
    b.run(0.1, [0.5, 0.0], deadman=False)
    b.run(0.2, [0.5, 0.0], press=1)
    assert b.f.phase == "syncing"


def test_the_catch_up_reach_does_not_grow_while_the_tick_is_late():
    b = Bench()
    b.engage([0.0, 0.0])
    b.now += 0.99
    b.send([1.3, 0.0])
    b.now += 0.2
    b.send([1.3, 0.0])
    b.tick()
    assert b.f.phase == "syncing"


def test_a_press_that_waited_through_a_long_gap_for_its_first_tick_does_not_start():
    b = Bench()
    b.run(0.1, [0.5, 0.0], deadman=False)
    b.send([0.5, 0.0])
    b.now += 1.2
    b.send([0.5, 0.0])
    b.tick()
    assert b.f.phase == "held" and b.run(0.5, [0.5, 0.0]) == 0.0


def test_a_paused_site_notices_the_gap_before_the_packet_that_ends_it():
    b = Bench()
    b.engage([0.0, 0.0])
    b.now += 2.0
    b.send([0.5, 0.0])
    b.tick()
    assert b.run(0.5, [0.5, 0.0]) == 0.0 and b.f.phase == "held"


def test_a_short_gap_during_sync_carries_on_with_the_sync():
    b = Bench()
    b.run(0.1, [1.0, 0.0], deadman=False)
    b.run(0.3, [1.0, 0.0])
    assert b.f.phase == "syncing"
    b.run(0.4)
    assert b.f.phase == "held"
    b.send([b.q[0] + 0.1, 0.0])
    b.tick()
    assert b.f.phase == "syncing"
    assert 0.0 < b.run(0.2, [1.0, 0.0]) <= L.sync_velocity + 1e-9


def test_a_long_gap_during_sync_needs_release_and_press():
    b = Bench()
    b.run(0.1, [1.0, 0.0], deadman=False)
    b.run(0.3, [1.0, 0.0])
    b.run(1.5)
    assert b.run(0.5, [1.0, 0.0]) == 0.0 and b.f.phase == "held"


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


def test_stalls_do_not_keep_a_blocked_arm_from_faulting():
    b = Bench()
    b.engage([0.0, 0.0])
    b.blocked = True
    for _ in range(12):
        b.run(0.4, [0.42, 0.0])
        b.run(0.28)
    assert b.f.phase == "fault"


def test_another_joint_that_moves_does_not_excuse_the_blocked_one():
    b = Bench()
    b.engage([0.0, 0.0])
    held, tick = 0.0, b.tick

    def tick_with_one_joint_blocked():
        action = tick()
        b.q[0] = held
        return action

    b.tick = tick_with_one_joint_blocked
    for cycle in range(12):
        b.run(0.4, [0.42, 0.3 * (cycle % 2)])
        b.run(0.28)
    assert b.f.phase == "fault"


def test_a_resume_must_come_soon_after_the_gap_even_when_the_tick_is_late():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.3)
    assert b.f.phase == "held"
    b.now += 0.5
    b.send([0.1, 0.0])
    b.now += 0.7
    b.send([0.1, 0.0])
    b.tick()
    assert b.run(0.5, [0.1, 0.0]) == 0.0 and b.f.phase == "held"


def test_tracking_error_from_long_ago_is_forgotten_while_the_arm_follows_well():
    b = Bench()
    b.engage([0.0, 0.0])
    b.blocked = True
    b.run(0.7, [0.5, 0.0])
    b.blocked = False
    b.run(L.tracking_forget_s + 1.0, [0.05, 0.0])
    b.blocked = True
    b.run(0.7, [0.55, 0.0])
    assert b.f.phase == "following"


def test_a_hold_that_would_come_after_the_long_gap_rule_is_refused():
    with pytest.raises(ValueError):
        Limits(hold_after_s=2.0)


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
    c = Command(7, 123, True, 5, (0.5, -0.25), 3)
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


def test_a_release_and_press_in_one_burst_start_a_new_slow_sync():
    b = Bench()
    b.engage([0.0, 0.0])
    b.send([1.0, 0.0], deadman=False)
    b.send([1.0, 0.0])
    b.tick()
    assert b.f.phase == "syncing"
    assert b.run(1.0, [1.0, 0.0]) <= L.sync_velocity + 1e-9


def test_a_release_during_a_link_hold_makes_the_next_press_sync_slowly():
    b = Bench()
    b.engage([0.0, 0.0])
    b.run(0.4)
    assert b.f.phase == "held"
    b.send([0.1, 0.0], deadman=False)
    b.send([0.1, 0.0])
    b.tick()
    assert b.f.phase == "syncing"


def test_the_sync_is_never_faster_than_the_speed_cap():
    b = Bench(Limits(max_velocity=0.05))
    b.run(0.1, [0.5, 0.0], deadman=False)
    assert b.run(1.0, [0.5, 0.0]) <= 0.05 + 1e-9


def test_joints_limited_together_keep_their_limits_stop_on_the_goal_and_stay_in_step():
    start, goal = [0.0, 1.0, -0.5, 0.0], [1.2, 0.7, -0.5, 2.0]
    shaper, before, dt = JointsTogether(start), [0.0] * 4, 0.01
    speed, acceleration = [2.0, 2.0, 2.0, math.inf], [8.0, 8.0, 8.0, math.inf]
    for _ in range(300):
        at = shaper.step(goal, dt, speed, acceleration)
        assert at[3] == 2.0                                      # the gripper waits for nobody
        assert all(abs(v) <= 2.0 + 1e-9 for v in shaper.velocity)
        assert all(abs(v - b) <= 8.0 * dt + 1e-9 for v, b in zip(shaper.velocity, before))
        assert (at[0] - start[0]) / (goal[0] - start[0]) == pytest.approx((at[1] - start[1]) / (goal[1] - start[1]))
        assert at[0] <= goal[0] + 1e-6 and at[2] == -0.5
        before = list(shaper.velocity)
    assert at[:2] == pytest.approx(goal[:2], abs=1e-3)


def test_a_joint_whose_goal_comes_closer_stops_on_it_whatever_the_others_need():
    shaper, dt = JointsTogether([0.0, 0.0]), 0.01
    speed, acceleration = [2.0, 2.0], [8.0, 8.0]
    for _ in range(60):
        shaper.step([3.0, 3.0], dt, speed, acceleration)
    goal = [3.0, shaper.position[1] + shaper.velocity[1] ** 2 / (2 * 8.0) + 0.02]
    before, furthest = list(shaper.velocity), 0.0
    for _ in range(200):
        furthest = max(furthest, shaper.step(goal, dt, speed, acceleration)[1])
        assert all(abs(v - b) <= 8.0 * dt + 1e-9 for v, b in zip(shaper.velocity, before))
        before = list(shaper.velocity)
    assert furthest <= goal[1] + 0.005 and shaper.position == pytest.approx(goal, abs=1e-3)


def test_the_command_of_joints_limited_together_stays_near_an_arm_that_lags():
    follower = Follower([(-3.0, 3.0)] * 3, Limits(max_velocity=3.0, max_acceleration=25.0, sync_velocity=3.0,
                                                  max_tracking_error=2.0), JointsTogether, free=[False, False, True])
    now, at, speed, peak = 100.0, 0.1, 0.0, 0.0
    command = [0.1] * 3
    for i in range(200):
        follower.receive(Command(i + 1, 0, i > 5, 1, (2.0, 1.05, 2.0), 0), now, 0.0)
        now += DT
        at += 0.04 * (i in (100, 101))                          # stuck, and then it gives way a little
        target = follower.tick(now, [at, 0.1, 0.1]).target
        if target is None:
            continue
        before, speed = speed, (target[0] - command[0]) / DT
        assert abs(speed) <= 3.0 + 1e-6 and abs(speed - before) <= 25.0 * DT + 1e-6
        assert target[0] - at <= JointsTogether.leash + 1e-3 and target[2] == 2.0
        command, peak = target, max(peak, target[0] - at)
        if i == 99:
            assert (target[1] - 0.1) / (target[0] - 0.1) == pytest.approx(0.5, abs=1e-6)
    assert peak == pytest.approx(JointsTogether.leash, abs=1e-3)


@pytest.mark.parametrize("goal", [(0.36, 1.0), (0.19, 0.3)])
def test_a_joint_that_must_stop_is_not_held_up_by_one_that_turns_round(goal):
    shaper, dt = JointsTogether([0.0, 0.0]), 0.01
    for _ in range(12):
        shaper.step([0.36, -0.36], dt, [3.0, 3.0], [25.0, 25.0])
    speed, furthest = abs(shaper.velocity[0]), 0.0
    stops = shaper.position[0] + speed * speed / (2 * 25.0)
    for _ in range(200):
        furthest = max(furthest, shaper.step(goal, dt, [3.0, 3.0], [25.0, 25.0])[0])
    assert furthest <= max(goal[0], stops) + 1e-6 and shaper.position == pytest.approx(goal, abs=1e-3)


def test_goals_that_come_slower_than_the_ticks_do_not_stop_and_start_a_fast_joint():
    shaper, dt, speeds = JointsTogether([0.0, 0.0]), 0.01, []
    for k in range(200):
        arrived = int(k * 0.72) / 72        # 72 goals a second from a hand at 1 rad/s, 100 ticks
        shaper.step([arrived, 0.0], dt, [3.0] * 2, [25.0] * 2)
        speeds.append(shaper.velocity[0])
    assert min(speeds[100:]) > 0.8 and max(speeds[100:]) < 1.2
