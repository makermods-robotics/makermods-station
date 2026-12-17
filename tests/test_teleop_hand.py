import math

import pytest

from makermods_station.teleop import hand
from makermods_station.teleop.hand import Clutch, HandReading, about_z, angle, from_xr, multiply, rotate
from makermods_station.teleop.wire import LIMITED, Channel, PoseCommand, State


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def xr_about(axis, theta):
    """A WebXR orientation (x, y, z, w) turning ``theta`` about ``axis`` in XR axes."""
    s = math.sin(theta / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(theta / 2))


def test_xr_axes_become_the_arms_axes():
    ahead, left, up = (0, 0, -1), (-1, 0, 0), (0, 1, 0)
    assert close(from_xr(ahead, (0, 0, 0, 1))[0], (1, 0, 0))
    assert close(from_xr(left, (0, 0, 0, 1))[0], (0, 1, 0))
    assert close(from_xr(up, (0, 0, 0, 1))[0], (0, 0, 1))


def test_a_turn_about_xr_up_is_a_turn_about_the_arms_z():
    _, q = from_xr((0, 0, 0), xr_about((0, 1, 0), 0.4))
    assert close(rotate(q, (1, 0, 0)), (math.cos(0.4), math.sin(0.4), 0))


def test_heading_follows_where_the_headset_looks():
    for yaw in (0.0, 0.7, -2.0):
        _, head = from_xr((0, 0, 0), xr_about((0, 1, 0), yaw))
        assert hand.heading(head) == pytest.approx(yaw)
    _, nodding = from_xr((0, 0, 0), xr_about((1, 0, 0), -0.5))
    assert hand.heading(nodding) == pytest.approx(0.0, abs=1e-9)


def test_the_clutch_measures_from_its_press_in_the_direction_the_operator_faced():
    facing_left = math.pi / 2
    start = HandReading("pose", 1, (0.2, 0.3, 1.0), about_z(0.1), facing_left)
    c = Clutch()
    assert c.motion(start) == ((0.0, 0.0, 0.0), hand.IDENTITY)
    c.begin(start)
    # The operator faces the arm's +y; a hand moved that way is "ahead" for them, so the arm's +x.
    moved = HandReading("pose", 1, (0.2, 0.4, 1.0), multiply(about_z(0.3), about_z(0.1)), facing_left)
    move, turn = c.motion(moved)
    assert close(move, (0.1, 0.0, 0.0), 1e-9)
    assert angle(turn) == pytest.approx(0.3)


def test_the_clutch_turns_the_hands_rotation_into_the_operators_frame():
    c = Clutch()
    c.begin(HandReading("pose", 1, (0, 0, 0), hand.IDENTITY, math.pi / 2))
    # Facing the arm's +y, the arm's +x is on the operator's right, which the clutch maps to the arm's -y.
    tilt = (math.cos(0.2), math.sin(0.2), 0.0, 0.0)
    _, turn = c.motion(HandReading("pose", 1, (0, 0, 0), tilt, math.pi / 2))
    assert close(rotate(turn, (0, 0, 1)), (-math.sin(0.4), 0, math.cos(0.4)), 1e-9)


def test_a_scaled_clutch_moves_further():
    c = Clutch(scale=2.0)
    c.begin(HandReading("pose", 1))
    assert close(c.motion(HandReading("pose", 1, (0.05, 0, 0)))[0], (0.1, 0, 0))


def test_pose_packets_round_trip_and_are_their_own_kind():
    ch = Channel(b"s" * 16, b"k" * 32)
    p = PoseCommand(7, 123, True, 5, 2, (0.1, -0.2, 0.3), (1.0, 0.0, 0.0, 0.0), 0.25)
    back = ch.open_pose(ch.seal_pose(p))
    assert back.seq == 7 and back.deadman and back.press == 2 and back.echo_state_seq == 5
    assert close(back.move, p.move, 1e-6) and close(back.turn, p.turn) and back.grip == pytest.approx(0.25)
    assert ch.open_command(ch.seal_pose(p)) is None
    assert Channel(b"t" * 16, b"k" * 32).open_pose(ch.seal_pose(p)) is None


def test_the_state_carries_the_limited_flag():
    ch = Channel(b"s" * 16, b"k" * 32)
    s = State(1, 2, "following", 3, 4, 5, (0.0,), (0.0,), (0.0,), (20.0,), (1,), LIMITED)
    assert ch.open_state(ch.seal_state(s)).flags == LIMITED
    assert ch.open_state(ch.seal_state(State(1, 2, "held", 3, 4, 5, (0.0,), (0.0,), (0.0,), (20.0,), (1,)))).flags == 0
