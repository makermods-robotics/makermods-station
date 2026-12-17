"""The SDK's trajectory IK for a stream of single tool poses.

``solve_tick`` and ``layout`` read private parts of ``metal_arm``, so ``pyproject.toml`` pins the SDK's commit."""

from __future__ import annotations

import numpy as np

from metal_arm.kinematics import Chain
from metal_arm.trajectory_ik import TrajectoryIK, _levenberg_marquardt, pose_residual


class StreamIK(TrajectoryIK):
    def solve_tick(self, target: np.ndarray, q_prev, lo=None, hi=None, max_iters: int = 100, rest=None) -> np.ndarray:
        """As the SDK's. Warm-started from the last solution it converges in a few iterations, and an unreachable pose
        otherwise runs to ``max_iters``. ``rest``: the pose to lean toward instead of ``self.rest``; with the pose a
        motion starts from, a target that stays there moves no joint."""
        w = self.weights
        rest = self.rest if rest is None else np.asarray(rest, dtype=float)
        q_prev = np.asarray(q_prev, dtype=float)
        if lo is None or hi is None:
            lo, hi = self.bounds(q_prev)
        target = np.asarray(target, dtype=float)[None]
        scale = np.array([w.pos] * 3 + [w.ori] * 3)
        diag = self.rest_weight**2 + w.last_pose**2
        pull = self.rest_weight**2 * rest + w.last_pose**2 * q_prev

        def evaluate(q):
            poses, jacs = self.chain.fk_jacobian_many(q[None])
            r, J = pose_residual(target, poses, jacs)
            r, J = scale * r[0], scale[:, None] * J[0]
            cost = (r @ r + np.sum((self.rest_weight * (q - rest))**2)
                    + np.sum((w.last_pose * (q - q_prev))**2))
            return cost, J.T @ r + diag * q - pull, J.T @ J + np.diag(diag)

        return np.clip(_levenberg_marquardt(q_prev.copy(), evaluate, lo, hi, w.limit, max_iters), lo, hi)


def layout(chain: Chain) -> dict:
    """The chain's geometry as plain lists, for a program that draws it without the SDK: ``mount`` (4x4, world from
    root), per joint its ``origin`` (4x4, in the segment before it), ``axis``, ``sign`` and ``offset`` (the URDF angle
    is ``q * sign + offset``), and ``tool`` (4x4, in the last segment)."""
    joints = []
    for i in range(chain.n):
        origin = np.eye(4)
        origin[:3, :3], origin[:3, 3] = chain._fixed_r[i], chain._fixed_p[i]
        joints.append({"origin": origin.tolist(), "axis": chain._axes[i].tolist(),
                       "sign": float(chain.sign[i]), "offset": float(chain.offset[i])})
    return {"mount": chain.mount.tolist(), "joints": joints, "tool": chain._post.tolist()}
