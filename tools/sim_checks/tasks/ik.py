# SPDX-License-Identifier: Apache-2.0
"""Damped least squares IK for the gripper's pinch site, on the six UR5e joints."""
import numpy as np

from expected import JOINTS

from . import gripper


class Unreachable(Exception):
    """The solver did not reach the target within its iteration cap."""

    def __init__(self, residual):
        super().__init__(f"IK did not converge: residual {residual:.4g}")
        self.residual = residual


def top_down(yaw):
    """The pinch frame pointing straight down, with the jaw's closing axis (the frame's y) at yaw in the table plane."""
    y = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([np.cross(y, z), y, z])


def _rotation_error(current, target):
    """The rotation vector taking current to target, in world coordinates."""
    r = target @ current.T
    angle = np.arccos(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0))
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        # A half turn: any axis of the symmetric part works, take its dominant column.
        sym = (r + np.eye(3)) / 2.0
        axis = sym[:, np.argmax(np.diag(sym))]
        return np.pi * axis / np.linalg.norm(axis)
    return angle * axis / norm


PAN_RESTARTS = (0.0, np.pi / 2, -np.pi / 2, np.pi)  # rad, added to the start's shoulder pan in turn


def solve(model, target_pos, target_mat, q0, *, tol=1e-4, iters=200, damping=1e-3):
    """Returns six joint angles that put the pinch site at target_pos with orientation target_mat.

    It starts from q0 and, if that falls into a local minimum, from q0 with the shoulder pan turned by PAN_RESTARTS.
    It works on its own MjData, so it never touches a running simulation.
    Raises Unreachable with the smallest residual if no start brings the position error (m) plus the orientation
    error (rad) below tol within iters.
    """
    best = np.inf
    for turn in PAN_RESTARTS:
        start = np.array(q0, dtype=float)
        start[0] += turn
        try:
            return _solve_from(model, target_pos, target_mat, start, tol, iters, damping)
        except Unreachable as exc:
            best = min(best, exc.residual)
    raise Unreachable(best)


def _solve_from(model, target_pos, target_mat, q0, tol, iters, damping):
    import mujoco

    data = mujoco.MjData(model)
    dofs = np.array([model.jnt_dofadr[model.joint(j).id] for j in JOINTS])
    adrs = np.array([model.jnt_qposadr[model.joint(j).id] for j in JOINTS])
    lo = np.array([model.jnt_range[model.joint(j).id][0] for j in JOINTS])
    hi = np.array([model.jnt_range[model.joint(j).id][1] for j in JOINTS])
    site = model.site(gripper.PINCH_SITE).id
    q = np.clip(np.array(q0, dtype=float), lo, hi)
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    residual = np.inf
    # One pass more than iters, so the last update is checked before giving up.
    for i in range(iters + 1):
        data.qpos[adrs] = q
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        err = np.concatenate([target_pos - data.site_xpos[site],
                              _rotation_error(data.site_xmat[site].reshape(3, 3), target_mat)])
        residual = np.linalg.norm(err[:3]) + np.linalg.norm(err[3:])
        if residual < tol:
            return q
        if i == iters:
            break
        mujoco.mj_jacSite(model, data, jacp, jacr, site)
        jac = np.vstack([jacp[:, dofs], jacr[:, dofs]])
        step = jac.T @ np.linalg.solve(jac @ jac.T + damping * np.eye(6), err)
        q = np.clip(q + step, lo, hi)
    raise Unreachable(residual)
