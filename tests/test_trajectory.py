import math

import pytest

from makermods_station.trajectory import (DEFAULT_NAME, Recorder, Trajectory, TrajectoryError, TrajectoryStore,
                                          default_trajectory)
from makermods_station.trajectory import make_plan as _make_plan

from conftest import short_trajectory

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
LIMITS = [(-2.7, 2.7), (-3.0, -0.05), (0.05, 4.1), (-1.1, 1.8), (-1.7, 1.3), (-2.6, 2.6), (-1.6, -0.04)]
REST = [0.0, -0.05, 0.05, 0.0, 0.0, 0.0, -0.04]
COMMAND_PERIOD = 0.01   # the worker's 100 Hz loop


def make_plan(*args, **kwargs):
    return _make_plan(*args, command_period=COMMAND_PERIOD, **kwargs)


def test_linear_interpolation_and_clamping():
    tr = Trajectory(name="a", joints=["x", "y"], t=[0.0, 1.0, 3.0], q=[[0, 0], [1, -1], [3, 1]])
    assert tr.sample(0.5) == [0.5, -0.5]
    assert tr.sample(2.0) == [2.0, 0.0]
    assert tr.sample(-1) == [0, 0] and tr.sample(9) == [3, 1]


def test_times_are_shifted_to_zero_and_must_increase():
    tr = Trajectory(name="a", joints=["x"], t=[5.0, 6.0], q=[[0], [1]])
    assert tr.t == [0.0, 1.0]
    with pytest.raises(TrajectoryError):
        Trajectory(name="a", joints=["x"], t=[0.0, 0.0], q=[[0], [1]])
    with pytest.raises(TrajectoryError):
        Trajectory(name="a", joints=["x"], t=[0.0, 1.0], q=[[0], [math.nan]])


def test_default_is_seamless_slow_and_inside_v2_limits(robot):
    tr = default_trajectory()
    assert tr.duration == pytest.approx(8.0)
    assert max(tr.peak_speed()) < math.radians(30)
    plan = make_plan(tr, robot.joint_names, robot.limits, REST, 1.0, 3, 1.5, math.radians(90))
    assert plan.seamless


def test_plan_holds_joints_outside_the_trajectory_and_scales_time():
    plan = make_plan(short_trajectory(), NAMES, LIMITS, REST, 0.5, 2, 1.5, math.radians(90))
    assert plan.loop_seconds == pytest.approx(2.0)
    pose = plan.pose(0.5)          # a quarter of the trajectory at half speed
    assert pose[0] == REST[0] and pose[6] == REST[6]
    assert pose[5] == pytest.approx(math.radians(5.0), abs=1e-3)
    assert pose[1] == pytest.approx(math.radians(-20))


@pytest.mark.parametrize("kwargs, message", [
    ({"speed": 0}, "speed"),
    ({"speed": 2.0}, "speed"),
    ({"loops": 0}, "loops"),
    ({"speed": 1.5, "max_joint_speed": math.radians(10)}, "deg/s"),
])
def test_plan_refusals(kwargs, message):
    args = {"speed": 1.0, "loops": 1, "max_speed": 1.5, "max_joint_speed": math.radians(90), **kwargs}
    with pytest.raises(TrajectoryError, match=message):
        make_plan(short_trajectory(), NAMES, LIMITS, REST, args["speed"], args["loops"], args["max_speed"],
                  args["max_joint_speed"])


def test_plan_refuses_limits_and_unknown_joints():
    tr = Trajectory(name="a", joints=["elbow_flex"], t=[0, 1], q=[[0.0], [5.0]])
    with pytest.raises(TrajectoryError, match="limits"):
        make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, 10.0)
    tr = Trajectory(name="a", joints=["tail"], t=[0, 1], q=[[0.0], [0.1]])
    with pytest.raises(TrajectoryError, match="not on this robot"):
        make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, 10.0)


def test_store_round_trip_and_default_protection(tmp_path):
    store = TrajectoryStore(tmp_path)
    store.save(short_trajectory("wave"))
    assert store.names() == [DEFAULT_NAME, "wave"]
    assert store.load("wave").sample(0.25) == pytest.approx(short_trajectory().sample(0.25))
    with pytest.raises(TrajectoryError):
        store.delete(DEFAULT_NAME)
    with pytest.raises(TrajectoryError):
        store.path("../escape")
    store.delete("wave")
    with pytest.raises(KeyError):
        store.load("wave")


def test_recorder_skips_incomplete_samples():
    rec = Recorder("hand", ["a", "b"])
    rec.add(rec.started + 0.00, [0.0, 0.0])
    rec.add(rec.started + 0.01, [0.1, math.nan])
    rec.add(rec.started + 0.02, [0.2, 0.2])
    tr = rec.finish()
    assert len(tr.t) == 2 and rec.gaps == 1


def test_duplicate_joints_are_refused():
    with pytest.raises(TrajectoryError, match="more than once"):
        Trajectory(name="a", joints=["elbow_flex", "elbow_flex"], t=[0, 1], q=[[0.5, 0.5], [0.6, 3.0]])


def test_a_fast_reversal_between_samples_is_caught():
    # +3 deg and back within 20 ms: 300 deg/s, invisible to a 50 ms averaging window.
    t = [k * 0.01 for k in range(11)]
    q = [[math.radians(30)] for _ in t]
    q[5] = [math.radians(33)]
    tr = Trajectory(name="spike", joints=["elbow_flex"], t=t, q=q)
    with pytest.raises(TrajectoryError, match="deg/s"):
        make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, math.radians(90))


def test_a_step_at_the_wrap_is_not_seamless():
    t = [k * 0.01 for k in range(101)]
    base = math.radians(30)
    end_step = math.radians(0.9)        # under the 1 deg tolerance, but 90 deg/s across one command interval
    q = [[base + end_step * k / 100] for k in range(101)]
    tr = Trajectory(name="wrap", joints=["elbow_flex"], t=t, q=q)
    assert not make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, math.radians(60)).seamless
    # The wrap is one command interval at any playback speed: a slower speed does not make it slower.
    assert not make_plan(tr, NAMES, LIMITS, REST, 0.5, 1, 1.5, math.radians(60)).seamless
    assert make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, math.radians(100)).seamless   # 90.9 deg/s
    closed = Trajectory(name="c", joints=["elbow_flex"], t=t, q=[[base] for _ in t])
    assert make_plan(closed, NAMES, LIMITS, REST, 1.0, 1, 1.5, math.radians(60)).seamless


def test_the_wrap_checks_every_segment_within_one_command_interval():
    """Short plateaus at both ends hide the steep segments next to them; the steps that straddle
    the wrap reach 112 deg/s across one 10 ms interval."""
    d, base = math.radians, math.radians(30)
    t = [0.0, 0.001, 0.011, 0.5, 0.989, 0.999, 1.0]
    q = [[base], [base], [base - d(0.3)], [base], [base], [base + d(0.85)], [base + d(0.85)]]
    tr = Trajectory(name="plateaus", joints=["elbow_flex"], t=t, q=q)
    assert not make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, d(90)).seamless
    assert make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, d(113)).seamless


def test_overflowing_durations_are_refused_before_a_run():
    with pytest.raises(TrajectoryError, match="at most"):
        Trajectory(name="a", joints=["x"], t=[0.0, 1e308, 1.7e308], q=[[0], [0], [0]])
    with pytest.raises(TrajectoryError):
        Trajectory(name="a", joints=["x"], t=[-1e308, 1e308], q=[[0], [0]])
    with pytest.raises(TrajectoryError, match="duration"):
        make_plan(short_trajectory(), NAMES, LIMITS, REST, 1e-320, 1, 1.5, math.radians(90))
    with pytest.raises(TrajectoryError, match="loops"):
        make_plan(short_trajectory(), NAMES, LIMITS, REST, 1.0, 10 ** 30, 1.5, math.radians(90))


def test_unknown_joints_are_refused_by_column():
    # The check uses each joint's own column (not the first column of its name).
    tr = Trajectory(name="a", joints=["wrist_roll", "elbow_flex"], t=[0, 1], q=[[0.0, 0.5], [0.1, 9.0]])
    with pytest.raises(TrajectoryError, match="elbow_flex leaves its limits"):
        make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, 100.0)


def test_clipped_samples_are_what_playback_interpolates():
    """A segment starting past a limit is clipped there: playback must follow the clipped samples,
    whose slope is what make_plan checked, not the raw ones (which cross the limit much faster)."""
    lo = LIMITS[2][0]
    tr = Trajectory(name="clip", joints=["elbow_flex"], t=[0.0, 1.0, 2.0],
                    q=[[lo - math.radians(9)], [lo + math.radians(5)], [lo - math.radians(9)]])
    limit = math.radians(6)
    plan = make_plan(tr, NAMES, LIMITS, REST, 1.0, 1, 1.5, limit)   # clipped: 5 deg/s
    worst, prev = 0.0, plan.pose(0.0)[2]
    for k in range(1, 201):
        q = plan.pose(k * COMMAND_PERIOD)[2]
        worst = max(worst, abs(q - prev) / COMMAND_PERIOD)
        prev = q
    assert worst <= limit * 1.0001, math.degrees(worst)
    assert plan.traj.q[0][0] == lo
