# SPDX-License-Identifier: Apache-2.0
"""Turns Cartesian pinch poses into joint targets at the physics rate."""
import numpy as np

from . import gripper, ik

STRAIGHT_TOL = 0.002  # m: how far the pinch point may leave a straight segment.


def segment(model, q_from, pose_to, seconds, *, straight=False, start=None):
    """Joint targets, one per physics step, from q_from to the pinch pose pose_to = (position, 3x3 matrix).

    By default the joints move on a smoothstep in joint space.
    With straight=True the pinch point follows the straight line from where it starts, solved by IK at every step,
    and the result is checked against the line; leaving it by more than STRAIGHT_TOL raises ik.Unreachable.
    start, if given, is where the IK for the end pose starts instead of q_from.
    """
    import mujoco

    n = max(1, int(round(seconds / model.opt.timestep)))
    q_from = np.asarray(q_from, dtype=float)
    pos_to, mat_to = np.asarray(pose_to[0], dtype=float), np.asarray(pose_to[1], dtype=float)
    q_to = ik.solve(model, pos_to, mat_to, q_from if start is None else start)
    q_to = nearest_turn(model, q_to, q_from)
    if not straight:
        s = (np.arange(1, n + 1) / n)[:, None]
        return list(q_from + (q_to - q_from) * s * s * (3 - 2 * s))
    data = mujoco.MjData(model)
    site = model.site(gripper.PINCH_SITE).id
    adrs = [model.jnt_qposadr[model.joint(j).id] for j in ik.JOINTS]
    data.qpos[adrs] = q_from
    mujoco.mj_kinematics(model, data)
    pos_from = data.site_xpos[site].copy()
    out, q = [], q_from
    for i in range(1, n + 1):
        s = i / n
        u = s * s * (3 - 2 * s)
        q = ik.solve(model, pos_from + (pos_to - pos_from) * u, mat_to, q)
        data.qpos[adrs] = q
        mujoco.mj_kinematics(model, data)
        off = _distance_to_segment(data.site_xpos[site], pos_from, pos_to)
        if off > STRAIGHT_TOL:
            raise ik.Unreachable(off)
        out.append(q)
    return out


def _distance_to_segment(p, a, b):
    ab = b - a
    t = 0.0 if not ab.any() else np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def nearest_turn(model, q, ref):
    """q with each joint moved by whole turns, inside its range, to the value nearest ref; the pose is unchanged."""
    out = np.array(q, dtype=float)
    for i, joint in enumerate(ik.JOINTS):
        lo, hi = model.joint(joint).range
        for k in (-1, 1):
            moved = out[i] + k * 2 * np.pi
            if lo <= moved <= hi and abs(moved - ref[i]) < abs(out[i] - ref[i]):
                out[i] = moved
    return out
