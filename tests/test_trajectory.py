import math

import pytest

from makermods_station.trajectory import (DEFAULT_NAME, Recorder, Trajectory, TrajectoryError, TrajectoryStore,
                                          default_trajectory, make_plan)

from conftest import short_trajectory

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
LIMITS = [(-2.7, 2.7), (-3.0, -0.05), (0.05, 4.1), (-1.1, 1.8), (-1.7, 1.3), (-2.6, 2.6), (-1.6, -0.04)]
REST = [0.0, -0.05, 0.05, 0.0, 0.0, 0.0, -0.04]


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
    assert tr.seamless and tr.duration == pytest.approx(8.0)
    assert max(tr.peak_speed()) < math.radians(30)
    make_plan(tr, robot.joint_names, robot.limits, REST, 1.0, 3, 1.5, math.radians(90))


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
