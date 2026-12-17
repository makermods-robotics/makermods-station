import math

import numpy as np
import pytest

pytest.importorskip("metal_arm")
from metal_arm.testing import simulated_arm
from metal_arm.trajectory_ik import so3_log

from makermods_station.teleop.ik import StreamIK, layout
from makermods_station.teleop.reach import (NEAR_AXIS_M, NEAR_AXIS_TURN, Reach, Solver, quaternion_matrix,
                                               ready_pose, valid)

READY = [0.0, -1.2, 1.5, 0.0, 0.0, 0.0]
FOLDED = [0.0, -0.2, 0.35, 0.0, 0.0, 0.0]
STILL = (1.0, 0.0, 0.0, 0.0)


@pytest.fixture(scope="module")
def ik():
    return StreamIK.from_config(simulated_arm()[0].config)


def solved(reach, q, move, turn=STILL):
    """Solve until the answer settles, the hand at ``move`` and ``turn`` and the arm standing at ``q``."""
    for _ in range(20):
        reach.want(reach.press, move, turn)
        assert reach.work(lambda: q, 0.0)
    return reach.joints()


def test_the_anchor_is_where_the_arm_stands(ik):
    reach = Reach(ik)
    reach.anchor(3, READY + [0.5])
    assert reach.press == 3 and reach.joints() == READY
    assert not reach.work(lambda: READY, 0.0)


def test_a_hand_motion_moves_the_tool_by_as_much(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    start = ik.chain.fk(np.array(READY))
    turn = (math.cos(0.1), 0.0, 0.0, math.sin(0.1))
    q = solved(reach, READY, (0.05, -0.03, 0.04), turn)
    tool = ik.chain.fk(np.array(q))
    assert np.linalg.norm(tool[:3, 3] - start[:3, 3] - [0.05, -0.03, 0.04]) < 0.005
    assert np.linalg.norm(so3_log(tool[:3, :3] @ (quaternion_matrix(turn) @ start[:3, :3]).T)) < math.radians(1)
    assert not reach.limited


def test_a_request_for_an_old_press_is_ignored(ik):
    reach = Reach(ik)
    reach.anchor(2, READY)
    reach.want(1, (0.1, 0.0, 0.0), STILL)
    assert not reach.work(lambda: READY, 0.0)


def test_a_target_too_far_ahead_is_held_back_and_the_rest_absorbed(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    start = ik.chain.fk(np.array(READY))[:3, 3]
    reach.want(1, (-0.4, 0.0, 0.0), STILL)
    reach.work(lambda: READY, 0.0)
    assert reach.limited == "distance"
    # The arm has not moved: the target was held 0.25 m from it and the other 0.15 m absorbed. Moving the hand
    # back by 0.1 m therefore moves the target back at once.
    reach.want(1, (-0.3, 0.0, 0.0), STILL)
    reach.work(lambda: READY, 0.0)
    assert not reach.limited
    q = solved(reach, READY, (-0.3, 0.0, 0.0))
    assert ik.chain.fk(np.array(q))[0, 3] == pytest.approx(start[0] - 0.15, abs=0.02)


def test_a_turn_too_far_ahead_is_held_back(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    reach.want(1, (0.0, 0.0, 0.0), (math.cos(0.7), 0.0, 0.0, math.sin(0.7)))
    reach.work(lambda: READY, 0.0)
    assert reach.limited == "turn"


def test_a_new_press_while_a_solve_runs_wins(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    reach.want(1, (0.05, 0.0, 0.0), STILL)

    def measured():
        reach.anchor(2, READY)
        return READY
    reach.work(measured, 0.0)
    assert reach.press == 2 and reach.joints() == READY


def test_no_encoder_reading_solves_nothing(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    reach.want(1, (0.05, 0.0, 0.0), STILL)
    assert not reach.work(lambda: [math.nan] * 6, 0.0)
    assert reach.joints() == READY


def test_bad_pose_commands_are_recognised():
    assert valid((0.1, 0.0, 0.0), STILL, 0.5)
    assert not valid((math.nan, 0.0, 0.0), STILL, 0.5)
    assert not valid((5.0, 0.0, 0.0), STILL, 0.5)
    assert not valid((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 0.5)
    assert not valid((0.0, 0.0, 0.0), STILL, math.inf)


def test_the_layout_and_the_joints_place_every_link_and_the_tool(ik):
    from makermods_station.teleop.skeleton import links
    q = [0.3, -1.0, 1.2, 0.4, -0.5, 0.6]
    poses, tool = links(layout(ik.chain), q + [0.5])
    assert len(poses) == ik.n + 1
    assert np.allclose(tool, ik.chain.fk(np.array(q)), atol=1e-9)
    _, pivots, rotations, _, _ = ik.chain._frames(np.array(q))
    assert np.allclose([np.array(p)[:3, 3] for p in poses[1:]], pivots, atol=1e-9)
    assert np.allclose([np.array(p)[:3, :3] for p in poses[1:]], rotations, atol=1e-9)


def test_the_ready_pose_is_a_little_above_rest_and_looks_down(ik):
    q = np.array(ready_pose(ik))
    rest, tool = ik.chain.fk(np.zeros(ik.n)), ik.chain.fk(q)
    assert np.allclose(tool[:3, 3] - rest[:3, 3], [0.10, 0.0, 0.20], atol=0.002)
    down = math.degrees(math.asin(-tool[2, 2]) - math.asin(-rest[2, 2]))
    assert down == pytest.approx(35.0, abs=0.5)
    reach = Reach(ik)
    assert reach._wrist_from_axis(q) > NEAR_AXIS_M + 0.05
    assert np.all(q > ik.lo) and np.all(q < ik.hi)


def test_the_solver_process_gives_the_same_joints_and_its_loss_is_an_error(ik):
    solver = Solver(ik)
    try:
        target = ik.chain.fk(np.array(READY))
        target[2, 3] += 0.02
        assert np.allclose(solver.solve_tick(target, np.array(READY), max_iters=8),
                           ik.solve_tick(target, np.array(READY), max_iters=8))
        solver._process.kill()
        solver._process.join(2.0)
        with pytest.raises((EOFError, OSError)):
            solver.solve_tick(target, np.array(READY))
        assert np.allclose(solver.solve_tick(target, np.array(READY), max_iters=8),
                           ik.solve_tick(target, np.array(READY), max_iters=8))
    finally:
        solver.close()


def test_an_answer_that_comes_too_late_is_never_taken_for_the_next_one(ik):
    solver = Solver(ik)
    try:
        low, high = ik.chain.fk(np.array(READY)), ik.chain.fk(np.array(READY))
        low[2, 3] -= 0.05
        high[2, 3] += 0.05
        solver.solve_tick(low, np.array(READY))
        receive = solver._receive
        solver._receive = lambda timeout: receive(0.0)
        with pytest.raises(TimeoutError):
            solver.solve_tick(low, np.array(READY))
        solver._receive = receive
        assert np.allclose(solver.solve_tick(high, np.array(READY)), ik.solve_tick(high, np.array(READY)))
    finally:
        solver.close()


def led(reach, q, start, end, steps=40):
    """Lead the tool from ``start`` to ``end`` in small steps, as a hand does, the arm taking every solution."""
    for k in range(1, steps + 1):
        reach.want(reach.press, tuple(a + (b - a) * k / steps for a, b in zip(start, end)), STILL)
        reach.work(lambda: q, 0.0)
        q = reach.joints()
    return q


def test_a_folded_arm_does_not_swing_its_shoulder_for_a_sideways_move(ik):
    reach = Reach(ik)
    reach.anchor(1, FOLDED)
    start = ik.chain.fk(np.array(FOLDED))[:3, 3]
    q = led(reach, FOLDED, (0.0, 0.0, 0.0), (0.0, 0.04, 0.0))
    assert abs(q[0]) <= NEAR_AXIS_TURN and max(abs(v) for v in q[3:]) < 0.3 and reach.limited

    # The hand coming back frees it, and up and down is not held back there.
    q = led(reach, q, (0.0, 0.04, 0.0), (0.0, 0.0, 0.0))
    q = led(reach, q, (0.0, 0.0, 0.0), (0.0, 0.0, 0.04))
    assert not reach.limited
    assert np.linalg.norm(ik.chain.fk(np.array(q))[:3, 3] - start - [0.0, 0.0, 0.04]) < 0.005


def test_a_folded_arm_that_lags_behind_its_solution_does_not_swing_its_shoulder_on_the_way_out(ik):
    reach = Reach(ik)
    reach.anchor(1, FOLDED)
    way = [((0.0, 0.0, 0.0), (0.12, 0.0, 0.05)), ((0.12, 0.0, 0.05), (0.12, 0.12, 0.05))]
    for start, end in way:
        for k in range(1, 41):
            reach.want(1, tuple(a + (b - a) * k / 40 for a, b in zip(start, end)), STILL)
            assert reach.work(lambda: FOLDED, 0.0)
            assert abs(reach.joints()[0]) <= NEAR_AXIS_TURN + 1e-6
    assert reach.limited == "folded"
    for _ in range(20):         # the arm is out now: the shoulder may turn
        reach.want(1, (0.12, 0.12, 0.05), STILL)
        q = reach.joints()
        reach.work(lambda: q, 0.0)
    assert not reach.limited and reach.joints()[0] > NEAR_AXIS_TURN


@pytest.mark.parametrize("back", [0.05, 0.12])
def test_an_arm_led_to_fold_while_its_shoulder_turns_does_not_swing_it_there(ik, back):
    from makermods_station.teleop.control import JointsTogether
    start = [0.0, -1.0, 1.25, 0.0, 0.0, 0.0]
    reach, shaper, q, entered = Reach(ik), JointsTogether(start), start, None
    reach.anchor(1, start)
    way = [(0.0, 0.08 * k / 6, 0.0) for k in range(1, 7)] + [
        (-back * k / 5, 0.08 - 0.016 * k / 5, 0.0) for k in range(1, 6)]
    for move in way + [way[-1]] * 100:
        reach.want(1, move, STILL)
        assert reach.work(lambda: q, 0.0)
        q = shaper.step(reach.joints(), 0.01, [3.0] * 6, [25.0] * 6)
        if reach._wrist_from_axis(np.array(q)) < NEAR_AXIS_M:
            entered = q[0] if entered is None else entered
            assert abs(q[0] - entered) < NEAR_AXIS_TURN + 0.05      # and what it needs to slow down
    assert reach.limited == "folded" and abs(q[0]) < 0.3       # 0.7 to follow the hand all the way


def test_a_solve_begun_before_the_arm_was_anchored_again_is_dropped(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    reach.want(1, (0.05, 0.0, 0.0), STILL)

    def measured():
        reach.anchor(1, READY, (0.05, 0.0, 0.0))
        return READY
    reach.work(measured, 0.0)
    assert reach.joints() == READY


def test_a_hand_at_rest_moves_no_joint_of_a_stretched_arm(ik):
    stretched = [0.0, -2.5, 3.0, 0.0, 0.0, 0.0]
    reach = Reach(ik)
    reach.anchor(1, stretched)
    assert solved(reach, stretched, (0.0, 0.0, 0.0)) == pytest.approx(stretched, abs=1e-5)


def test_a_solution_the_hand_has_outrun_is_called_late(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    assert not reach.late(50.0)
    for k in range(20):
        reach.want(1, (0.001 * k, 0.0, 0.0), STILL, 100.0 + 0.01 * k)
    assert not reach.late(100.05) and reach.late(100.15)

    def slow():         # the hand goes on while this one is being solved
        for k in range(20):
            reach.want(1, (0.0, 0.0, 0.0), STILL, 100.2 + 0.01 * k)
        return READY
    reach.work(slow, 0.0)
    assert not reach.late(100.25) and reach.late(100.41)
    reach.work(lambda: READY, 0.0)
    assert not reach.late(100.5)


def test_a_closed_solver_starts_no_new_process(ik):
    solver = Solver(ik)
    solver.close()
    with pytest.raises(RuntimeError, match="closed"):
        solver.solve_tick(ik.chain.fk(np.array(READY)), np.array(READY))
    assert solver._process is None


def test_an_unfolded_arm_moves_sideways_freely(ik):
    reach = Reach(ik)
    reach.anchor(1, READY)
    start = ik.chain.fk(np.array(READY))[:3, 3]
    q = led(reach, READY, (0.0, 0.0, 0.0), (0.0, 0.04, 0.0))
    assert not reach.limited and q[0] > NEAR_AXIS_TURN
    assert np.linalg.norm(ik.chain.fk(np.array(q))[:3, 3] - start - [0.0, 0.04, 0.0]) < 0.005
