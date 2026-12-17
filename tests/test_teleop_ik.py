"""The streaming solver and the drawn layout, against the SDK's own chain."""

import math

import numpy as np
import pytest

pytest.importorskip("metal_arm")
from metal_arm.testing import simulated_arm
from metal_arm.trajectory_ik import so3_exp

from makermods_station.teleop.ik import StreamIK, layout


@pytest.fixture(scope="module")
def ik():
    return StreamIK.from_config(simulated_arm()[0].config)


def test_a_few_iterations_from_the_last_solution_track_a_stream(ik):
    start = ik.chain.fk(ik.rest)
    full = capped = ik.rest
    for u in np.linspace(0, 1, 31)[1:]:
        target = start.copy()
        target[:3, 3] += u * np.array([0.06, -0.04, 0.03])
        target[:3, :3] = so3_exp(u * np.array([0.2, 0.0, 0.1])) @ start[:3, :3]
        full, capped = ik.solve_tick(target, full), ik.solve_tick(target, capped, max_iters=8)
        assert np.abs(capped - full).max() < 1e-3


def test_leaning_toward_the_start_leaves_a_stretched_arm_where_it_is(ik):
    start = np.clip([0.0, -2.5, 3.0, 0.0, 0.0, 0.0], ik.lo, ik.hi)
    q = start
    for _ in range(50):
        q = ik.solve_tick(ik.chain.fk(start), q, rest=start)
    np.testing.assert_allclose(q, start, atol=1e-6)


def test_the_layout_alone_rebuilds_the_tool_pose(ik):
    drawn, q = layout(ik.chain), np.array([0.3, -1.0, 1.2, 0.4, -0.5, 0.6])
    pose = np.array(drawn["mount"])
    for joint, angle in zip(drawn["joints"], q):
        turn = np.eye(4)
        turn[:3, :3] = so3_exp((angle * joint["sign"] + joint["offset"]) * np.array(joint["axis"]))
        pose = pose @ np.array(joint["origin"]) @ turn
    np.testing.assert_allclose(pose @ np.array(drawn["tool"]), ik.chain.fk(q), atol=1e-9)
