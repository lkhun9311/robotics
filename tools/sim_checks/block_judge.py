# SPDX-License-Identifier: Apache-2.0
"""Judge of the block task (#71), from the block's own pose stream only.

The input is a sequence of (t, x, y, z, qw, qx, qy, qz) samples of the block's free joint and the target zone.
Nothing about the arm, the gripper or the script is read, so a verdict cannot come from what the controller meant to do.
The one other input is the harness's count of writes to the block's pose during the run.
A slow write is smooth and cannot be told from motion in the stream, so the harness logs writes itself;
the stream check still catches a jump that the log missed.

PASS needs every condition in CONDITIONS.
INCONCLUSIVE means the stream cannot be judged: samples missing or uneven, values not finite, too short,
or the block not at rest before the motion starts.
FAIL names each condition that did not hold.
"""
from dataclasses import dataclass, field

import numpy as np

LIFT_M = 0.05  # Height above the starting rest height that counts as lifted.
HOLD_S = 0.5  # Shortest continuous time lifted.
SETTLE_S = 0.5  # Window at the end of the stream in which the block must be at rest.
SETTLE_SPEED = 0.005  # m/s, the fastest the block may move inside that window.
SETTLE_TURN = 0.05  # rad/s, the fastest the block may turn inside that window.
REST_Z_TOL = 0.002  # m, how far the final height may be from the starting rest height.
# A block dropped from the highest carry (0.3 m) lands at about 2.4 m/s; a jump faster than this bound is a pose write.
MAX_SPEED = 5.0  # m/s
MAX_TURN = 100.0  # rad/s, the same bound for rotation; a tumbling block stays far below it.
PRE_S = 0.2  # The stream must start with this long at rest, before anything touches the block.
# The block sinks a fraction of a millimetre into its contact in the first steps; more than this is not rest.
PRE_DRIFT = 0.001  # m
PRE_TURN = 0.01  # rad, the most the block may turn in the lead-in.
DT_REL_TOL = 1e-6  # Allowed unevenness of the sample spacing, as a fraction of the spacing.
MAX_DT = 0.01  # s, the coarsest spacing at which the windows above are resolved.
QUAT_NORM_TOL = 1e-6

CONDITIONS = ("lifted", "held", "in_zone", "settled", "no_pose_write")


@dataclass(frozen=True)
class Zone:
    x: float
    y: float
    radius: float


@dataclass
class Verdict:
    verdict: str  # PASS, FAIL or INCONCLUSIVE
    failed: tuple = ()  # Conditions that did not hold, or the reason the stream cannot be judged.
    metrics: dict = field(default_factory=dict)


def _runs(mask):
    """Lengths, in samples, of the runs of True in mask."""
    edges = np.diff(np.concatenate(([0], mask.astype(int), [0])))
    return np.flatnonzero(edges == -1) - np.flatnonzero(edges == 1)


def judge(stream, zone, pose_writes):
    try:
        s = np.asarray(stream, dtype=float)
    except (TypeError, ValueError):  # Ragged rows or values that are not numbers.
        return Verdict("INCONCLUSIVE", ("malformed",))
    if s.ndim != 2 or s.shape[1] != 8 or len(s) < 3:
        return Verdict("INCONCLUSIVE", ("malformed",))
    if not np.isfinite(s).all():
        return Verdict("INCONCLUSIVE", ("not_finite",))
    t, pos, quat = s[:, 0], s[:, 1:4], s[:, 4:8]
    steps = np.diff(t)
    dt = float(steps[0])
    if dt <= 0 or np.abs(steps - dt).max() > DT_REL_TOL * dt:
        return Verdict("INCONCLUSIVE", ("uneven_samples",))
    if dt > MAX_DT:
        return Verdict("INCONCLUSIVE", ("too_coarse",))
    if np.abs(np.linalg.norm(quat, axis=1) - 1.0).max() > QUAT_NORM_TOL:
        return Verdict("INCONCLUSIVE", ("not_unit_quaternion",))
    quat = quat / np.linalg.norm(quat, axis=1, keepdims=True)
    # Windows are rounded up to whole intervals, so each spans at least its stated time.
    pre, settle = int(np.ceil(PRE_S / dt - 1e-9)), int(np.ceil(SETTLE_S / dt - 1e-9))
    if len(s) < pre + 1 + settle + int(round(HOLD_S / dt)):
        return Verdict("INCONCLUSIVE", ("too_short",))
    # The lead-in is the samples from t0 through t0 + PRE_S, both ends included.
    rest_z = float(pos[pre, 2])
    lead_turn = 2.0 * np.arccos(np.clip(np.abs(quat[:pre + 1] @ quat[0]), 0.0, 1.0)).max()
    if np.linalg.norm(pos[:pre + 1] - pos[0], axis=1).max() > PRE_DRIFT or lead_turn > PRE_TURN:
        return Verdict("INCONCLUSIVE", ("not_at_rest_at_start",))

    speed = np.linalg.norm(np.diff(pos, axis=0), axis=1) / dt
    # q and -q are the same rotation, so the angle between samples uses |dot|.
    dots = np.clip(np.abs(np.sum(quat[1:] * quat[:-1], axis=1)), 0.0, 1.0)
    turn = 2.0 * np.arccos(dots) / dt
    # The small allowance keeps a lift of exactly LIFT_M from missing the threshold by rounding.
    lifted_mask = pos[:, 2] >= rest_z + LIFT_M - 1e-9
    # A run of k lifted samples spans (k - 1) sample intervals.
    held_s = (int(_runs(lifted_mask).max()) - 1) * dt if lifted_mask.any() else 0.0
    final = pos[-1]
    dist = float(np.hypot(final[0] - zone.x, final[1] - zone.y))
    tail_speed = float(speed[-settle:].max())
    tail_turn = float(turn[-settle:].max())
    metrics = {
        "max_lift_m": float(pos[:, 2].max() - rest_z),
        "held_s": held_s,
        "final_dist_m": dist,
        "final_dz_m": float(final[2] - rest_z),
        "tail_speed_mps": tail_speed,
        "tail_turn_radps": tail_turn,
        "pose_writes": int(pose_writes),
        "max_speed_mps": float(speed.max()),
        "max_turn_radps": float(turn.max()),
    }
    held = {
        "lifted": bool(lifted_mask.any()),
        "held": held_s >= HOLD_S - 1e-9,
        "in_zone": dist <= zone.radius,
        "settled": tail_speed < SETTLE_SPEED and tail_turn < SETTLE_TURN and abs(final[2] - rest_z) <= REST_Z_TOL,
        "no_pose_write": pose_writes == 0 and float(speed.max()) <= MAX_SPEED and float(turn.max()) <= MAX_TURN,
    }
    failed = tuple(c for c in CONDITIONS if not held[c])
    return Verdict("FAIL" if failed else "PASS", failed, metrics)
