import csv
import json
import math
import time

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
    assert driver.worker.torque == "off" and not driver.worker.robot.torque_owned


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
    driver.worker.robot.sim.set_temperature("gripper", 56.0)    # under 70 °C, over the SDK's 55 °C
    driver.until(lambda w: w.state in ("idle", "fault") and w.run is None, timeout=15)
    reason = driver.worker.last_run["stop_reason"]
    assert reason.startswith(("fault: gripper: overtemperature", "temperature: gripper 56.0")), reason
    assert driver.worker.last_run["result"] == "rest" and driver.worker.torque == "off"


def test_motor_fault_holds_then_release_and_clear(driver):
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    driver.worker.robot.sim.fault("wrist_roll")
    driver.until(lambda w: w.run is None, timeout=20)
    w = driver.worker
    assert w.state == "recovery" and w.last_run["stop_reason"].startswith("fault: wrist_roll")
    assert w.last_run["result"] == "holding" and w.robot.torque_owned   # a faulted joint blocks the verified return
    assert w.torque == "on"
    with pytest.raises(CommandFailed) as e:
        driver.call("faults_clear")
    assert e.value.code == 409
    with pytest.raises(CommandFailed) as e:
        driver.call("release")
    assert e.value.code == 400
    driver.call("release", confirm=True)
    driver.until(lambda w: w.op is None and w.state == "fault" and w.torque == "off")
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
    for k in range(81):   # move shoulder_lift and elbow by "hand", out from rest and back
        deg = 0.5 * min(k, 80 - k)
        with driver.lock:
            for name, sign in (("shoulder_lift", -1), ("elbow_flex", 1)):
                j = joints[[x.label for x in joints].index(name)]
                sim.motor(name).position = math.radians(sign * deg) * j.direction + j.offset
        driver.until(lambda w: True)
        time.sleep(0.02)
    res = driver.call("record_stop")
    assert res["name"] == "hand" and res["samples"] > 20
    saved = json.loads((cfg.trajectories_dir / "hand.json").read_text())
    lift = [row[1] for row in saved["q"]]
    assert math.degrees(min(lift)) < -18 and math.degrees(max(lift)) > -1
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
    assert driver.worker.last_run["stop_reason"] == "shutdown"
    assert driver.worker.last_run["result"] == "rest"


# ── fault injection ──
import threading  # noqa: E402

from conftest import Driver, drop_frames  # noqa: E402
from makermods_station.robots.sdk_arm import maker_arm  # noqa: E402
from makermods_station.worker import Worker  # noqa: E402


def _disables(sim) -> int:
    return sum(m.log.count("disable") for m in sim.motors.values())


def test_failed_return_on_shutdown_keeps_holding(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    sim.fault("wrist_roll")          # a faulted joint: the return to rest cannot be verified
    driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    assert w.state == "recovery" and w.torque == "on" and w.robot.torque_owned
    disables = _disables(sim)
    with driver.lock:
        w.request_shutdown()
    time.sleep(2.0)
    with driver.lock:
        assert not w.done and w.state == "recovery" and w.robot.torque_owned
        assert "shutting down once torque is off" in w.message and w.waiting
    assert _disables(sim) == disables, "shutdown must not turn torque off"
    with pytest.raises(CommandFailed):
        driver.call("run", trajectory="short")
    driver.call("release", confirm=True)              # an operator decision; allowed while shutting down
    driver.until(lambda w: w.done, timeout=10)
    assert not w.robot.torque_owned


def test_exception_path_never_disconnects_a_holding_arm(driver):
    w = driver.worker
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    with driver.lock:
        w.on_error(RuntimeError("boom"))
    driver.until(lambda w: w.state == "fault" and w.run is None, timeout=20)
    assert w.last_run["stop_reason"] == "internal error: boom" and w.last_run["result"] == "rest"


def test_lost_disable_is_not_torque_off(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    restore = drop_frames(sim, "wrist_roll", "disable")   # the motor never takes (or answers) the disable
    driver.call("stop")
    driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    assert not w.robot.torque_owned and w.robot.unconfirmed_disable == ["wrist_roll"]
    assert w.state == "recovery" and w.torque == "on"
    assert w.last_run["result"] == "torque unconfirmed"
    for cmd, args in (("run", {"trajectory": "short"}), ("record_start", {"name": "x"}), ("faults_clear", {})):
        with pytest.raises(CommandFailed) as e:
            driver.call(cmd, **args)
        assert e.value.code == 409
    with pytest.raises(CommandFailed, match="does not hold the arm"):
        driver.call("stop")
    driver.call("release", confirm=True)              # still ignored: stays in recovery
    driver.until(lambda w: w.op is None)
    assert w.state == "recovery" and w.torque == "on" and "cut motor power" in w.fault_text
    restore()
    driver.call("release", confirm=True)
    driver.until(lambda w: w.op is None and w.state == "fault" and w.torque == "off")
    driver.call("faults_clear")
    driver.until(lambda w: w.state == "idle")


def test_silent_motor_after_disable_is_never_reported_off(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    drop_frames(sim, "elbow_flex", "disable", then=lambda m: setattr(m, "online", False))
    driver.call("stop")
    seen = set()
    deadline = time.monotonic() + 4.0
    while time.monotonic() < deadline:
        with driver.lock:
            if w.run is None:
                seen.add((w.state, w.torque))
        time.sleep(0.01)
    assert all(t != "off" for _, t in seen), seen
    assert ("offline", "unknown") in seen and not any(s == "idle" for s, _ in seen)


def test_stop_during_enable_sends_no_waypoint(driver):
    w = driver.worker
    gate, sent, speeds = threading.Event(), [], []
    real_enable, real_command = w.robot.enable, w.robot.command

    def slow_enable(speed=None, cancel=None):      # an enable that completes despite the stop
        speeds.append(speed)
        gate.wait(5)
        real_enable(speed=speed)

    w.robot.enable = slow_enable
    w.robot.command = lambda q, speed: sent.append(q) or real_command(q, speed)
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: speeds)                 # inside enable()
    driver.call("stop")
    gate.set()
    driver.until(lambda w: w.state == "idle", timeout=20)
    assert sent == [], "no waypoint may follow an accepted stop"
    assert speeds == [pytest.approx(math.radians(w.cfg.limits.approach_speed_deg_s))]
    assert w.last_run["stop_reason"] == "stopped by request" and w.last_run["result"] == "rest"


def test_stop_during_enable_cancels_it(driver):
    w = driver.worker
    sent = []
    real_read, real_command = w.robot.read_watchdogs, w.robot.command
    w.robot.read_watchdogs = lambda: time.sleep(0.3) or real_read()
    w.robot.command = lambda q, speed: sent.append(q) or real_command(q, speed)
    driver.call("run", trajectory="short", loops=None)
    driver.call("stop")
    driver.until(lambda w: w.state == "idle", timeout=20)
    assert sent == [] and w.last_run["result"] == "not started"
    assert w.last_run["stop_reason"] == "stopped by request" and w.torque == "off"


def test_expired_start_commands_are_refused_and_queryable(driver):
    w = driver.worker
    with pytest.raises(CommandFailed) as e:
        driver.call("run", trajectory="short", request_id="late1", deadline=time.monotonic() - 0.01)
    assert e.value.code == 408
    assert w.state == "idle" and w.run is None and w.op is None
    out = driver.call("request", id="late1")
    assert out["ok"] is False and out["code"] == 408 and out["cmd"] == "run"
    res = driver.call("run", trajectory="short", loops=1, request_id="ok1", deadline=time.monotonic() + 5)
    assert driver.call("request", id="ok1")["data"]["run_id"] == res["run_id"]
    with pytest.raises(CommandFailed) as e:
        driver.call("request", id="never")
    assert e.value.code == 404
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=20)


def test_feedback_loss_while_idle_goes_offline_and_reconnects(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    w.cfg.reconnect_s = 0.3
    sim.offline("wrist_roll")
    driver.until(lambda w: w.state == "offline", timeout=5)
    assert "wrist_roll" in w.message and w.torque == "unknown" and not w.connected
    with pytest.raises(CommandFailed):
        driver.call("run", trajectory="short")
    time.sleep(1.0)
    assert w.state == "offline"                      # still silent: reconnects keep failing
    sim.offline("wrist_roll", False)
    driver.until(lambda w: w.state == "idle", timeout=10)
    assert w.torque == "off"
    assert not any(m.enabled for m in sim.motors.values())   # a reconnect never enables


def test_feedback_loss_aborts_a_recording(driver, cfg):
    w, sim = driver.worker, driver.worker.robot.sim
    w.cfg.reconnect_s = 0.3
    driver.call("record_start", name="gap")
    time.sleep(0.3)
    sim.offline("elbow_flex")
    driver.until(lambda w: w.state == "offline", timeout=5)
    assert w.recorder is None and w.last_recording == {"name": "gap", "saved": False,
                                                       "reason": w.last_recording["reason"]}
    assert "elbow_flex" in w.last_recording["reason"]
    assert not (cfg.trajectories_dir / "gap.json").exists()
    sim.offline("elbow_flex", False)
    driver.until(lambda w: w.state == "idle", timeout=10)


def test_recording_length_is_bounded(driver, cfg):
    driver.worker.cfg.max_recording_s = 0.4
    driver.call("record_start", name="long")
    driver.until(lambda w: w.state == "idle", timeout=5)
    rec = driver.worker.last_recording
    assert rec["saved"] and "limit" in rec["reason"]
    assert (cfg.trajectories_dir / "long.json").exists()


def test_missing_temperature_stops_the_run(driver):
    w = driver.worker
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    real = w.robot.sample

    def no_temp():
        s = real()
        s.temp[2] = math.nan
        return s

    w.robot.sample = no_temp
    driver.until(lambda w: w.state != "running", timeout=10)
    w.robot.sample = real
    driver.until(lambda w: w.state == "idle", timeout=20)
    assert w.last_run["stop_reason"] == "temperature: no fresh reading from elbow_flex"
    assert w.last_run["result"] == "rest"


def test_control_stall_stops_the_run(driver):
    w = driver.worker
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    real = w.robot.tick_age
    w.robot.tick_age = lambda: 1.0
    driver.until(lambda w: w.state != "running", timeout=5)
    assert w.status()["control"]["stalled"].startswith("control loop stalled")
    w.robot.tick_age = real
    driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    assert w.last_run["stop_reason"].startswith("control loop stalled") and w.state == "fault"


def test_run_log_failure_stops_the_run(driver):
    w = driver.worker
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")

    def full(_text):
        raise OSError(28, "No space left on device")

    with driver.lock:
        w.run.log._file.write = full
    driver.until(lambda w: w.state == "idle", timeout=20)
    assert w.last_run["stop_reason"].startswith("run log failed (CSV write")
    assert w.last_run["result"] == "rest" and "No space" in w.last_run["log_error"]


def test_no_run_without_free_disk(driver):
    driver.worker.cfg.min_free_mb = 1e12
    with pytest.raises(CommandFailed) as e:
        driver.call("run", trajectory="short")
    assert e.value.code == 507 and driver.worker.state == "idle"


def _driver_for(cfg, robot):
    w = Worker(cfg, robot)
    w.start()
    return Driver(w)


def test_motors_holding_at_connect_is_recovery(cfg, store):
    robot = maker_arm(cfg.robot)
    for m in robot.sim.motors.values():
        m.enabled = True              # left on by an earlier session
    robot.sim.motor("shoulder_lift").can_timeout = 200 * 20
    d = _driver_for(cfg, robot)
    try:
        d.until(lambda w: w.state == "recovery", timeout=10)
        w = d.worker
        assert w.torque == "on" and not robot.torque_owned and "after connecting" in w.fault_text
        assert w.status()["robot"]["watchdog_ms"]["shoulder_lift"] == 200
        for cmd, args in (("run", {"trajectory": "short"}), ("record_start", {"name": "x"})):
            with pytest.raises(CommandFailed) as e:
                d.call(cmd, **args)
            assert e.value.code == 409
        d.call("release", confirm=True)
        d.until(lambda w: w.state == "fault" and w.torque == "off" and w.op is None)
        d.call("faults_clear")
        d.until(lambda w: w.state == "idle")
    finally:
        d.close()


# ── round 2: recovery, start checks, torque evidence, latched pauses ──
from maker_arm import testing as sdk_testing  # noqa: E402
from maker_arm._sim_motor import feedback_bytes  # noqa: E402
from maker_arm.config import ArmConfig, profile_path  # noqa: E402
from makermods_station import worker as worker_mod  # noqa: E402
from makermods_station.robots.sdk_arm import SdkArm  # noqa: E402


def _set_joint_deg(sim, name, deg):
    j = next(x for x in sim.config.joints if x.label == name)
    sim.motor(name).position = math.radians(deg) * j.direction + j.offset


def _report_mode(sim, joint, mode):
    """Make a simulated motor report ``mode`` in its feedback (1: calibration); returns an undo."""
    m = sim.motor(joint)
    m.feedback = lambda: (m.host_id, feedback_bytes(m.motor_id, m.position, temp=m.temperature, mode=mode,
                                                    params=m.params))
    return lambda: m.__dict__.pop("feedback")


def test_failed_stop_completion_leaves_recovery_with_stop_and_release(driver):
    """An exception in the bookkeeping after a return to rest that left the arm holding: recovery,
    with stop and release still working."""
    w, sim = driver.worker, driver.worker.robot.sim
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")

    def broken(*_a, **_k):
        raise RuntimeError("bookkeeping failed")

    with driver.lock:
        w._finish_run = broken
    sim.fault("wrist_roll")            # the return to rest cannot be verified: the arm holds
    driver.until(lambda w: w.state == "recovery" and w.op is None, timeout=20)
    assert w.robot.torque_owned and w.run is None and "internal error" in w.fault_text
    assert driver.call("stop")["message"] == "retrying the return to rest"
    driver.until(lambda w: w.op is None and w.state == "recovery", timeout=20)
    driver.call("release", confirm=True)
    driver.until(lambda w: w.op is None and w.state == "fault" and w.torque == "off")


def test_run_log_close_failure_still_settles(driver):
    w = driver.worker
    driver.call("run", trajectory="short", loops=1)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")

    def broken(*_a, **_k):
        raise OSError(5, "I/O error")

    with driver.lock:
        w.run.log.close = broken
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=20)
    assert w.last_run["result"] == "rest" and "I/O error" in w.last_run["log_error"]


def test_slow_start_checks_past_the_deadline_are_refused(driver, monkeypatch):
    w = driver.worker
    real = worker_mod.free_bytes
    monkeypatch.setattr(worker_mod, "free_bytes", lambda d: time.sleep(0.5) or real(d))
    with pytest.raises(CommandFailed) as e:
        driver.call("run", trajectory="short", request_id="slow1", deadline=time.monotonic() + 0.3)
    assert e.value.code == 408 and w.state == "idle" and w.run is None and w.op is None
    assert driver.call("request", id="slow1")["code"] == 408
    assert not any(m.enabled for m in w.robot.sim.motors.values())


def test_deadline_is_checked_again_just_before_enable(driver):
    w = driver.worker
    enables = []
    real_read, real_enable = w.robot.read_watchdogs, w.robot.enable
    w.robot.read_watchdogs = lambda: time.sleep(0.6) or real_read()
    w.robot.enable = lambda **k: enables.append(1) or real_enable(**k)
    driver.call("run", trajectory="short", deadline=time.monotonic() + 0.3)
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=10)
    assert enables == [] and w.last_run["result"] == "not started"
    assert "expired before torque came on" in w.last_run["stop_reason"]


def _slow_check_motors(arm, seconds, then=None):
    """Make the SDK's in-enable motor check (after its first cancel check) take ``seconds``."""
    real = arm._check_motors

    def slow(*a, **k):
        time.sleep(seconds)
        if then is not None:
            then()
        return real(*a, **k)

    arm._check_motors = slow


def _enabled(sim) -> list[str]:
    return [n for n, m in sim.motors.items() if m.enabled or m.log.count("enable")]


def test_api_lease_expiring_during_the_sdk_enable_blocks_it(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    w.cfg.api_grace_s = 0.3
    _slow_check_motors(w.robot.arm, 0.5)
    with driver.lock:
        w.api_watchdog = True
        w.api_heartbeat()            # one heartbeat, then silence: the lease runs out inside enable()
    driver.call("run", trajectory="short")
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=10)
    assert w.last_run["result"] == "not started"
    assert w.last_run["stop_reason"].startswith("the API process was silent")
    assert _enabled(sim) == []


def test_deadline_passing_during_the_sdk_enable_blocks_it(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    _slow_check_motors(w.robot.arm, 0.5)
    driver.call("run", trajectory="short", deadline=time.monotonic() + 0.3)
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=10)
    assert w.last_run["result"] == "not started"
    assert "expired before torque came on" in w.last_run["stop_reason"]
    assert _enabled(sim) == []


def test_the_worker_never_renews_the_api_lease_itself(driver):
    w = driver.worker
    w.cfg.api_grace_s = 0.3
    with driver.lock:
        w.api_watchdog = True
        w.api_heartbeat()
    time.sleep(0.5)                  # the API went quiet before the run command arrived
    driver.call("run", trajectory="short")
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=10)
    assert w.last_run["result"] == "not started" and _enabled(w.robot.sim) == []


def test_a_pause_that_ended_still_stops_the_run(driver):
    """The worker loop and the SDK loop both pause; the SDK loop resumes first, so the tick age
    looks healthy. The latched gap must stop the run before another waypoint goes out."""
    w = driver.worker
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    sent = []
    real = w.robot.command
    with driver.lock:                                  # the worker loop is paused
        w.robot.command = lambda q, speed: sent.append(q) or real(q, speed)
        with w.robot._lock:
            w.robot._last_tick = time.perf_counter() - 0.8   # as if the SDK loop had paused 0.8 s
        time.sleep(0.05)                               # it resumes (and latches the gap) first
        assert w.robot.tick_age() < w.robot.tick_stall_s
    driver.until(lambda w: w.state != "running", timeout=5)
    assert sent == []
    driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    assert w.last_run["stop_reason"].startswith("control loop paused") and w.state == "fault"


def test_calibration_mode_is_never_torque_off(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    undo = _report_mode(sim, "elbow_flex", 1)
    driver.until(lambda w: w.state == "recovery", timeout=5)
    assert w.robot.torque_report(1.0)[2] == "mode 1" and w.torque == "unknown"
    with pytest.raises(CommandFailed):
        driver.call("run", trajectory="short")
    undo()
    driver.until(lambda w: w.state == "fault" and w.torque == "off", timeout=5)   # acknowledged, not idle


def _legacy_robot(cfg):
    config = ArmConfig.from_yaml(str(profile_path(cfg.robot.profile, None)))
    arm, sim = sdk_testing.simulated_arm(config, temperature=30.0, params_supported=False)
    return SdkArm(arm, "maker_arm", sim)


def test_legacy_override_needs_an_acknowledged_disable(cfg, store):
    cfg.robot.allow_unreported_torque = True
    robot = _legacy_robot(cfg)
    d = _driver_for(cfg, robot)
    try:
        d.until(lambda w: w.state == "recovery", timeout=10)   # nothing reported, nothing acknowledged yet
        assert d.worker.torque == "unknown" and robot.torque_report(1.0)[0] == "unreported"
        d.call("release", confirm=True)                         # a torque-off the motors acknowledge
        d.until(lambda w: w.op is None and w.state == "fault" and w.torque == "off")
        d.call("faults_clear")
        d.until(lambda w: w.state == "idle")
    finally:
        d.close()


def test_raised_start_is_refused(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    with driver.lock:
        _set_joint_deg(sim, "shoulder_lift", -40)
        _set_joint_deg(sim, "elbow_flex", 50)
    time.sleep(0.1)
    with pytest.raises(CommandFailed, match="not at its rest pose") as e:
        driver.call("run", trajectory="short")
    assert e.value.code == 409 and "shoulder_lift -40.0" in e.value.message and w.state == "idle"
    assert not any(m.enabled for m in sim.motors.values())


def test_rest_pose_is_configurable(cfg, store):
    cfg.robot.rest_pose_deg = {"shoulder_lift": -40, "elbow_flex": 50}
    robot = maker_arm(cfg.robot)
    _set_joint_deg(robot.sim, "shoulder_lift", -40)
    _set_joint_deg(robot.sim, "elbow_flex", 50)
    d = _driver_for(cfg, robot)
    try:
        d.until(lambda w: w.state == "idle")
        d.call("run", trajectory="short", loops=1)
        d.until(lambda w: w.state == "idle" and w.run is None, timeout=20)
        assert d.worker.last_run["result"] == "rest"
    finally:
        d.close()


def test_a_pause_while_recording_discards_it(driver, cfg):
    w = driver.worker
    driver.call("record_start", name="paused")
    time.sleep(0.2)
    with driver.lock:                 # the worker loop stops; readings are fresh again once it resumes
        time.sleep(0.4)
    driver.until(lambda w: w.state == "idle", timeout=5)
    assert w.last_recording["saved"] is False and "no usable sample for" in w.last_recording["reason"]
    assert not (cfg.trajectories_dir / "paused.json").exists()


def test_recovery_survives_silence_and_reconnect(cfg, store):
    robot = maker_arm(cfg.robot)
    for m in robot.sim.motors.values():
        m.enabled = True
    d = _driver_for(cfg, robot)
    w = d.worker
    w.cfg.reconnect_s = 0.3
    try:
        d.until(lambda w: w.state == "recovery", timeout=10)
        robot.sim.offline("wrist_roll")
        d.until(lambda w: w.state == "offline", timeout=5)
        for m in robot.sim.motors.values():
            m.enabled = False           # torque went off (power cycled) while it was silent
        robot.sim.offline("wrist_roll", False)
        d.until(lambda w: w.state != "offline", timeout=10)
        assert w.state == "fault" and "was in recovery" in w.fault_text    # never straight to idle
    finally:
        d.close()


# ── round 3: torque off only verified at the folded rest; enable gate; evidence ──
def test_arm_lifted_during_the_watchdog_reads_is_never_enabled(driver):
    """The preflight saw rest; the arm is raised by hand while the watchdogs are read. The fresh
    reading before the enable refuses it."""
    w, sim = driver.worker, driver.worker.robot.sim
    real = w.robot.read_watchdogs

    def lifted():
        _set_joint_deg(sim, "shoulder_lift", -40)
        _set_joint_deg(sim, "elbow_flex", 50)
        return real()

    w.robot.read_watchdogs = lifted
    driver.call("run", trajectory="short")
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=10)
    assert w.last_run["result"] == "not started" and "left its rest pose" in w.last_run["stop_reason"]
    assert _enabled(sim) == []


def test_arm_lifted_inside_the_sdk_enable_is_never_enabled(driver):
    w, sim = driver.worker, driver.worker.robot.sim
    _slow_check_motors(w.robot.arm, 0.0, then=lambda: _set_joint_deg(sim, "shoulder_lift", -40))
    driver.call("run", trajectory="short")
    driver.until(lambda w: w.state == "idle" and w.run is None, timeout=10)
    assert w.last_run["result"] == "not started" and "shoulder_lift -40" in w.last_run["stop_reason"]
    assert _enabled(sim) == []


def test_an_enable_pose_off_rest_is_brought_to_rest_before_release(driver):
    """The SDK's enable snapshot is checked again after torque comes on."""
    w = driver.worker
    real = type(w.robot).enable_pose.fget
    type(w.robot).enable_pose = property(lambda self: [0.0, -0.7] + real(self)[2:])
    try:
        driver.call("run", trajectory="short")
        driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    finally:
        type(w.robot).enable_pose = property(real)
    assert w.last_run["stop_reason"].startswith("torque came on away from the rest pose (shoulder_lift -40.1")
    assert w.last_run["result"] == "rest" and w.state == "fault" and w.torque == "off"


def test_release_needs_a_fresh_reading_at_rest(driver):
    """The return reports success but the arm is not at rest: it keeps holding in recovery."""
    w, sim = driver.worker, driver.worker.robot.sim
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    w.robot.arm.return_to_rest = lambda rest=None: True      # claims to be there; the arm is raised
    disables = _disables(sim)
    driver.call("stop")
    driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    assert w.state == "recovery" and w.robot.torque_owned and w.torque == "on"
    assert "outside 5° of rest" in w.fault_text and w.last_run["result"] == "holding"
    assert _disables(sim) == disables
    del w.robot.arm.return_to_rest
    driver.call("stop")                                      # an operator retry: a real return this time
    driver.until(lambda w: w.op is None and w.state == "idle", timeout=20)
    assert all(abs(math.degrees(sim.positions[i])) < 5 for i in (1, 2, 3, 4))


def test_stop_returns_to_the_folded_pose_not_the_enable_pose(cfg, store):
    robot = maker_arm(cfg.robot)
    _set_joint_deg(robot.sim, "shoulder_lift", -4.5)     # inside the envelope, not at the folded pose
    _set_joint_deg(robot.sim, "elbow_flex", 4.5)
    d = _driver_for(cfg, robot)
    try:
        d.until(lambda w: w.state == "idle")
        d.call("run", trajectory="short", loops=1)
        d.until(lambda w: w.state == "idle" and w.run is None, timeout=20)
        assert d.worker.last_run["result"] == "rest"
        lift, elbow = (math.degrees(robot.sim.positions[i]) for i in (1, 2))
        assert lift > -3.7 and elbow < 3.3, (lift, elbow)   # at the limits next to 0
    finally:
        d.close()


def test_mode_bits_win_over_the_legacy_override(cfg, store):
    """A failed parameter probe must not hide run or calibration mode bits."""
    cfg.robot.allow_unreported_torque = True
    robot = _legacy_robot(cfg)
    d = _driver_for(cfg, robot)
    try:
        d.until(lambda w: w.state == "recovery", timeout=10)
        d.call("release", confirm=True)
        d.until(lambda w: w.op is None and w.state == "fault" and w.torque == "off")
        for mode, report in ((2, "on"), (1, "mode 1"), (3, "mode 3")):
            undo = _report_mode(robot.sim, "elbow_flex", mode)
            d.until(lambda w: w.robot.torque_report(1.0)[2] == report, timeout=5)
            seen = set()
            for _ in range(30):
                with d.lock:
                    seen.add(d.worker.torque)
                time.sleep(0.01)
            assert "off" not in seen and d.worker.state == "recovery", (mode, seen)
            undo()                    # reset-mode bits again, after this session's acknowledged release
            d.until(lambda w: w.state == "fault" and w.torque == "off")
    finally:
        d.close()


def test_post_connect_failure_is_recovery_with_release(cfg, store):
    robot = maker_arm(cfg.robot)
    for m in robot.sim.motors.values():
        m.enabled = True
    real, calls = robot.sample, []

    def flaky():
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("bad reply")
        return real()

    robot.sample = flaky
    d = _driver_for(cfg, robot)
    try:
        d.until(lambda w: w.state == "recovery", timeout=10)
        assert "after connecting failed (bad reply)" in d.worker.fault_text
        with pytest.raises(CommandFailed, match="does not hold the arm") as e:
            d.call("stop")
        assert e.value.code == 409
        d.call("release", confirm=True)
        d.until(lambda w: w.state == "fault" and w.torque == "off" and w.op is None)
    finally:
        d.close()


def test_a_pause_between_the_check_and_the_waypoint_blocks_it(driver):
    """The control loop latches a pause after the worker's own check: the target is refused."""
    w = driver.worker
    driver.call("run", trajectory="short", loops=None)
    driver.until(lambda w: w.run is not None and w.run.phase == "playing")
    sent = []
    real_move = w.robot.arm.move_to
    with driver.lock:
        w.robot.take_overrun = lambda: 0.0               # the worker's check sees nothing ...
        with w.robot._lock:
            w.robot._overrun = 0.8                       # ... the loop latched a pause just after it
        w.robot.arm.move_to = lambda *a, **k: sent.append(a) or real_move(*a, **k)
    driver.until(lambda w: w.state != "running", timeout=5)
    assert sent == []
    del w.robot.take_overrun
    driver.until(lambda w: w.run is None and w.op is None, timeout=20)
    assert w.last_run["stop_reason"].startswith("control loop paused: 800 ms") and w.state == "fault"


def test_unusable_samples_do_not_keep_a_recording_alive(driver, cfg):
    w = driver.worker
    driver.call("record_start", name="nan")
    time.sleep(0.2)
    real = w.robot.sample

    def nan():
        s = real()
        s.q[2] = math.nan       # fresh replies, but no usable position
        return s

    w.robot.sample = nan
    driver.until(lambda w: w.state == "idle", timeout=5)
    w.robot.sample = real
    assert w.last_recording["saved"] is False and "no usable sample" in w.last_recording["reason"]
    assert not (cfg.trajectories_dir / "nan.json").exists()


def test_a_gap_is_checked_again_when_a_recording_is_saved(driver, cfg):
    driver.call("record_start", name="late")
    time.sleep(0.2)
    with driver.lock:            # the worker loop pauses; the stop arrives before it samples again
        time.sleep(0.35)
        with pytest.raises(CommandFailed, match="nothing saved") as e:
            driver.worker.handle("record_stop", {})
    assert e.value.code == 409 and not (cfg.trajectories_dir / "late.json").exists()
    assert driver.worker.state == "idle"
