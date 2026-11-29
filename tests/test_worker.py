import csv
import json
import math

import pytest

from makermods_station.config import StallConfig
from makermods_station.robots import Sample
from makermods_station.worker import CommandFailed, StallWatch


def test_run_completes_loops_and_returns_to_rest(driver, cfg):
    res = driver.call("run", trajectory="short", loops=2, speed=1.0)
    driver.until(lambda w: w.state == "running" and w.run.phase == "playing")
    driver.until(lambda w: w.state == "idle", timeout=20)
    last = driver.worker.last_run
    assert last["loops_completed"] == 2 and last["result"] == "rest"
    assert last["stop_reason"] == "completed 2 loops"
    rows = list(csv.DictReader(open(cfg.runs_dir / f"{res['run_id']}.csv")))
    assert len(rows) > 20 and rows[-1]["stop_reason"] == "completed 2 loops"
    assert {"shoulder_lift_q", "gripper_temp", "loop_index"} <= set(rows[0])
    summary = json.loads((cfg.runs_dir / f"{res['run_id']}.json").read_text())
    assert summary["result"] == "rest" and summary["peak_temp_c"]["elbow_flex"] == 30.0
    assert not driver.worker.robot.torque_on


def test_stop_returns_to_rest(driver):
    driver.call("run", trajectory="short", loops=None, speed=1.0)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    driver.call("stop")
    driver.until(lambda w: w.state == "idle", timeout=15)
    assert driver.worker.last_run["stop_reason"] == "stopped by request"
    assert driver.worker.last_run["result"] == "rest"


def test_stop_during_enable_is_honoured(driver):
    driver.call("run", trajectory="short", loops=None)
    driver.call("stop")
    driver.until(lambda w: w.state == "idle", timeout=15)
    assert driver.worker.last_run["stop_reason"] == "stopped by request"


def test_temperature_limit_stops_the_run(driver):
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    driver.worker.robot.sim.set_temperature("elbow_flex", 70.5)
    driver.until(lambda w: w.state == "idle", timeout=15)
    assert driver.worker.last_run["stop_reason"].startswith("temperature: elbow_flex 70.5")
    assert driver.worker.last_run["result"] == "rest"
    with pytest.raises(CommandFailed, match="too hot") as e:
        driver.call("run", trajectory="short")
    assert e.value.code == 409


def test_gripper_keeps_the_sdk_limit(driver):
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    driver.worker.robot.sim.set_temperature("gripper", 60.0)    # exempt from 70 °C, over the SDK's 55 °C
    driver.until(lambda w: w.state in ("idle", "fault") and w.run is None, timeout=15)
    assert "gripper" in driver.worker.last_run["stop_reason"]
    assert driver.worker.last_run["stop_reason"].startswith("fault: gripper: overtemperature")
    assert driver.worker.state == "fault" and not driver.worker.robot.torque_on


def test_motor_fault_holds_then_release_and_clear(driver):
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    driver.worker.robot.sim.fault("wrist_roll")
    driver.until(lambda w: w.run is None, timeout=20)
    w = driver.worker
    assert w.state == "fault" and w.last_run["stop_reason"].startswith("fault: wrist_roll")
    assert w.last_run["result"] == "holding" and w.robot.torque_on     # a faulted joint blocks the verified return
    with pytest.raises(CommandFailed) as e:
        driver.call("faults_clear")
    assert e.value.code == 409
    with pytest.raises(CommandFailed) as e:
        driver.call("release")
    assert e.value.code == 400
    driver.call("release", confirm=True)
    driver.until(lambda w: w.op is None and not w.robot.torque_on)
    w.robot.sim.fault("wrist_roll", False)
    driver.call("faults_clear")
    driver.until(lambda w: w.state == "idle")


@pytest.mark.parametrize("cmd, args", [("run", {"trajectory": "short"}), ("record_start", {"name": "x"}),
                                       ("faults_clear", {}), ("connect", {})])
def test_wrong_state_is_409(driver, cmd, args):
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    with pytest.raises(CommandFailed) as e:
        driver.call(cmd, **args)
    assert e.value.code == 409
    driver.call("stop")
    driver.until(lambda w: w.state == "idle", timeout=15)


def test_idle_requests_that_need_another_state(driver):
    for cmd in ("stop", "record_stop"):
        with pytest.raises(CommandFailed) as e:
            driver.call(cmd)
        assert e.value.code == 409
    with pytest.raises(CommandFailed) as e:
        driver.call("run", trajectory="nope")
    assert e.value.code == 404
    with pytest.raises(CommandFailed) as e:
        driver.call("run", trajectory="short", speed=9)
    assert e.value.code == 422


def test_record_then_play_back(driver, cfg):
    sim = driver.worker.robot.sim
    driver.call("record_start", name="hand")
    with pytest.raises(CommandFailed) as e:
        driver.call("record_start", name="hand2")
    assert e.value.code == 409
    joints = sim.config.joints
    for k in range(40):   # move shoulder_lift and elbow by "hand"
        with driver.lock:
            for name, deg in (("shoulder_lift", -10 - 0.4 * k), ("elbow_flex", 10 + 0.4 * k)):
                j = joints[[x.label for x in joints].index(name)]
                sim.motor(name).position = math.radians(deg) * j.direction + j.offset
        driver.until(lambda w: True)
        import time
        time.sleep(0.02)
    res = driver.call("record_stop")
    assert res["name"] == "hand" and res["samples"] > 20
    saved = json.loads((cfg.trajectories_dir / "hand.json").read_text())
    lift = [row[1] for row in saved["q"]]
    assert math.degrees(min(lift)) < -20 < math.degrees(max(lift))
    with pytest.raises(CommandFailed) as e:
        driver.call("record_start", name="hand")
    assert e.value.code == 409   # exists
    driver.call("run", trajectory="hand", loops=1, speed=1.0)
    driver.until(lambda w: w.state == "idle", timeout=20)
    assert driver.worker.last_run["loops_completed"] == 1


def _sample(err=0.2, vel=0.0, tau=1.0, age=0.01):
    n = 7
    return Sample(q=[0.0] * n, dq=[vel] * n, tau=[tau] * n, temp=[30.0] * n, cmd=[err] * n,
                  faults=[None] * n, feedback_age=[age] * n)


def test_stall_needs_persistence_and_skips_excluded_joints():
    names = ["a", "b", "c", "d", "e", "f", "gripper"]
    watch = StallWatch(StallConfig(persistence_s=0.5, exclude=["a", "b", "c", "d", "e", "f"]), names)
    assert watch.update(0.0, _sample()) is None             # only the gripper is watched, and it is not
    watch = StallWatch(StallConfig(persistence_s=0.5), names)
    assert watch.update(0.0, _sample()) is None
    assert watch.update(0.3, _sample()) is None
    assert watch.update(0.6, _sample()).startswith("stall: a")
    watch.reset()
    assert watch.update(0.0, _sample(vel=0.5)) is None        # moving: not a stall
    assert watch.update(1.0, _sample(vel=0.5)) is None
    assert watch.update(2.0, _sample(tau=0.1)) is None        # not pushing
    assert watch.update(3.0, _sample(tau=0.1)) is None


def test_shutdown_brings_a_run_to_rest_first(driver):
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    with driver.lock:
        driver.worker.request_shutdown()
    driver.until(lambda w: w.done, timeout=20)
    assert driver.worker.last_run["stop_reason"] == "daemon shutdown"
    assert driver.worker.last_run["result"] == "rest"
