# SPDX-License-Identifier: Apache-2.0
"""Judge of the portafilter lock (#124), from the simulator's state only.

The inputs are the (t, x, y, z, qw, qx, qy, qz) samples of the portafilter's free joint, the contact pairs of each
sample, the gasket's compression, the load the gripper puts on the portafilter and the fixed geometry of the head.
Nothing about the arm's commands or the script is read, so a verdict cannot come from what the controller meant to do.

The portafilter's frame has its origin at the centre of the rim top and its x axis along the handle.
Depth is the rim top's height above the gasket face (negative below it), lateral is its distance from the head axis,
the angle is the handle's yaw and tilt is the angle between the portafilter's z axis and the vertical.

PASS needs every condition in CONDITIONS:
- started_outside: the first sample is well below the head, so a lock cannot be spawned in place;
- inserted: some sample has the rim at the gasket, on the axis and level, at the angle that passes the notches;
- kept_in: from that sample on, the rim never drops so far that the lugs leave the ledges' level, and the
  portafilter stays level, so the turn is a turn and nothing else;
- locked: through the final HOLD_S the rim is pressed into the gasket, on the axis and level, at the lock angle;
- supported: through the final HOLD_S a lug is in contact with a retaining ledge, so it is held and not hanging;
- released: through the final HOLD_S nothing but the head touches the portafilter;
- settled: through the final HOLD_S it stays put, and in the last SETTLE_S it is at rest;
- tight: from the moment it is clamped (or last touched, if it never is) it does not shift, turn or tip;
- clamped: through the final HOLD_S the gasket touches the portafilter and pushes back with at least CLAMP_MIN;
- within_rating: in every sample the gripper's load stays inside what the 2F-85 is rated for.
INCONCLUSIVE means the stream cannot be judged: malformed, not finite, uneven, or shorter than the hold.
FAIL names each condition that did not hold.
"""
from dataclasses import dataclass, field

import numpy as np

HOLD_S = 2.0  # The final window in which the portafilter must stay locked with nothing but the head touching it.
SETTLE_S = 0.5  # The last part of that window, in which it must be at rest.
SETTLE_SPEED = 0.005  # m/s
SETTLE_TURN = 0.05  # rad/s
HOLD_DRIFT = 0.001  # m, how far it may move through the hold.
HOLD_TURN = np.radians(1.0)  # How far it may turn through the hold.
OUTSIDE_BELOW = 0.03  # m, how far below the gasket face the rim must start.
INSERT_DEPTH = 0.003  # m, the deepest the rim may sit below the gasket face and still count as inserted.
INSERT_ANGLE = np.radians(2.0)  # The notch leaves the lugs about 2.4 degrees either way; this keeps them inside.
KEEP_DEPTH = 0.006  # m: below this the lugs are under the ledges' level and the turn no longer holds anything.
# m, the rim's depth range when the ledges clamp it: above the gasket's rest face, so the gasket is squeezed.
LOCK_DEPTH = (0.0005, 0.0012)
LOCK_LATERAL = 0.001  # m, how far off the axis a clamped rim may sit.
LOCK_TILT = np.radians(1.0)  # How far it may tip from the insert on, through the turn and the lock.
# Once clamped, the portafilter neither shifts, turns nor tips, whatever lets go of it or touches it.
TIGHT_SHIFT = 0.0003  # m
TIGHT_TURN = np.radians(0.5)
TIGHT_TILT = np.radians(0.5)
CLAMPED_S = 0.1  # An unbroken clamp this long is a clamp; anything shorter is a brush of the gasket.
# At the lock angle (40 degree turn, 22 degree half notch, 19.6 degree half lug) 96 percent of a lug is on its ledge.
LOCK_ANGLE = np.radians(3.0)
# N: a commercial machine is tightened with 15 to 25 N m (EP 4491071 A1), about 2000 N on the gasket.
CLAMP_MIN = 1500.0
# The 2F-85's limits on an external load: N along each axis and N m about each axis.
RATED_FORCE, RATED_MOMENT = 50.0, 5.0
LATERAL = 0.004  # m: the rim's clearance inside the ledges is under 1 mm.
TILT = np.radians(6.0)
LUG = "lug"  # The name of a portafilter lug geom, after the portafilter prefix.
LEDGE = "ledge"  # The name of a retaining ledge geom, after the head prefix.
GASKET = "gasket"  # The name of the gasket geom, after the head prefix.
DT_REL_TOL = 1e-6
QUAT_NORM_TOL = 1e-6

CONDITIONS = ("started_outside", "inserted", "kept_in", "locked", "supported", "released", "settled", "tight",
              "clamped", "within_rating")


@dataclass(frozen=True)
class Head:
    centre: tuple  # m, the centre of the gasket face.
    insert: float  # rad, the handle yaw at which the lugs pass the notches.
    lock: float  # rad, the handle yaw with the lugs on the ledges.
    prefix: str  # The name prefix of every head geom.
    pf_prefix: str  # The name prefix of every portafilter geom.
    gasket_k: float  # N/m, the gasket's stiffness, which turns its compression into the clamping force.


@dataclass
class Verdict:
    verdict: str  # PASS, FAIL or INCONCLUSIVE
    failed: tuple = ()  # Conditions that did not hold, or the reason the stream cannot be judged.
    metrics: dict = field(default_factory=dict)


def _wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def _frames(quat):
    """The handle yaw and the tilt of each unit quaternion (w, x, y, z)."""
    w, x, y, z = quat.T
    # The first column of the rotation matrix gives the handle direction, the last row's z entry the tilt.
    yaw = np.arctan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z))
    tilt = np.arccos(np.clip(1 - 2 * (x * x + y * y), -1.0, 1.0))
    return yaw, tilt


def _diameter(points):
    """The largest distance between any two of the (n, 3) points, to within 2e-6."""
    p = np.unique(np.round(points, 6), axis=0)
    return max(float(np.sqrt(((p[i:i + 256, None] - p[None]) ** 2).sum(axis=2).max())) for i in range(0, len(p), 256))


def _first_run(flags, n):
    """The start of the first n True values in a row, or None."""
    edges = np.flatnonzero(np.diff(np.concatenate([[0], flags.astype(int), [0]])))
    starts = [a for a, b in zip(edges[::2], edges[1::2]) if b - a >= n]
    return int(starts[0]) if starts else None


def _rotation_vectors(quat):
    """Each orientation as a rotation vector from the first one."""
    w0, v0 = quat[0, 0], quat[0, 1:]
    w, v = quat[:, :1], quat[:, 1:]
    # Each rotation relative to the first one.
    rw = w * w0 + (v @ v0)[:, None]
    rv = w0 * v - w * v0 - np.cross(np.broadcast_to(v0, v.shape), v)
    rv = np.where(rw < 0, -rv, rv)
    size = np.linalg.norm(rv, axis=1, keepdims=True)
    return rv * np.where(size > 1e-12, 2.0 * np.arctan2(size, np.abs(rw)) / np.maximum(size, 1e-12), 2.0)


def _contacts_ok(contacts):
    """True if every sample is a sequence of records that start with two geom names."""
    try:
        return all(
            isinstance(r, (tuple, list)) and len(r) >= 2 and isinstance(r[0], str) and isinstance(r[1], str)
            for sample in contacts
            for r in sample)
    except TypeError:
        return False


def _foreign(sample, head):
    """True if anything other than the head touches the portafilter in this sample's contacts."""
    for a, b, *_ in sample:
        if a.startswith(head.pf_prefix) and not b.startswith(head.prefix):
            return True
        if b.startswith(head.pf_prefix) and not a.startswith(head.prefix):
            return True
    return False


def _touches(sample, one, other):
    """True if a geom whose name starts with one touches a geom whose name starts with other in this sample."""
    return any((a.startswith(one) and b.startswith(other)) or (b.startswith(one) and a.startswith(other))
               for a, b, *_ in sample)


def _supported(sample, head):
    """True if a lug of the portafilter touches a retaining ledge of the head in this sample's contacts."""
    return _touches(sample, head.pf_prefix + LUG, head.prefix + LEDGE)


def _matrix(x, n, width):
    """x as an (n, width) float array of finite numbers, or None."""
    try:
        a = np.ma.filled(np.ma.asarray(x, dtype=float), np.nan)
    except (TypeError, ValueError, OverflowError):
        return None
    return a if a.shape == (n, width) and np.isfinite(a).all() else None


def judge(stream, contacts, gasket, load, head, sample_dt):
    """The verdict; gasket is (t, compression in m) and load is (t, force, moment) along the gripper's own axes."""
    try:
        dt = float(sample_dt)
    except (TypeError, ValueError, OverflowError):
        return Verdict("INCONCLUSIVE", ("bad_interval",))
    if not (np.isfinite(dt) and dt > 0):
        return Verdict("INCONCLUSIVE", ("bad_interval",))
    try:
        s = np.ma.filled(np.ma.asarray(stream, dtype=float), np.nan)
    except (TypeError, ValueError, OverflowError):
        return Verdict("INCONCLUSIVE", ("malformed",))
    if s.ndim != 2 or s.shape[1] != 8 or len(s) < 3 or len(contacts) != len(s):
        return Verdict("INCONCLUSIVE", ("malformed",))
    if not _contacts_ok(contacts):
        return Verdict("INCONCLUSIVE", ("malformed_contacts",))
    if not np.isfinite(s).all():
        return Verdict("INCONCLUSIVE", ("not_finite",))
    t, pos, quat = s[:, 0], s[:, 1:4], s[:, 4:8]
    if np.abs(np.diff(t) - dt).max() > DT_REL_TOL * dt:
        return Verdict("INCONCLUSIVE", ("uneven_samples",))
    gasket, load = _matrix(gasket, len(s), 2), _matrix(load, len(s), 7)
    if gasket is None or load is None:
        return Verdict("INCONCLUSIVE", ("malformed_forces",))
    if not (np.array_equal(gasket[:, 0], t) and np.array_equal(load[:, 0], t)):
        return Verdict("INCONCLUSIVE", ("different_clocks",))
    if np.abs(np.linalg.norm(quat, axis=1) - 1.0).max() > QUAT_NORM_TOL:
        return Verdict("INCONCLUSIVE", ("not_unit_quaternion",))
    quat = quat / np.linalg.norm(quat, axis=1, keepdims=True)
    hold, settle = int(np.ceil(HOLD_S / dt - 1e-9)), int(np.ceil(SETTLE_S / dt - 1e-9))
    if len(s) < hold + 2:
        return Verdict("INCONCLUSIVE", ("too_short",))

    c = np.asarray(head.centre, dtype=float)
    depth = pos[:, 2] - c[2]
    lateral = np.linalg.norm(pos[:, :2] - c[:2], axis=1)
    yaw, tilt = _frames(quat)
    on_axis = (lateral <= LATERAL) & (tilt <= TILT)
    inserted = on_axis & (depth >= -INSERT_DEPTH) & (np.abs(_wrap(yaw - head.insert)) <= INSERT_ANGLE)
    first = int(np.argmax(inserted)) if inserted.any() else None
    locked = (lateral <= LOCK_LATERAL) & (tilt <= LOCK_TILT) & (depth >= LOCK_DEPTH[0]) & (depth <= LOCK_DEPTH[1]) & (
        np.abs(_wrap(yaw - head.lock)) <= LOCK_ANGLE)

    w = slice(len(s) - hold - 1, len(s))  # The hold: HOLD_S of intervals, both ends included.
    steps = np.diff(t[w])
    speed = np.linalg.norm(np.diff(pos[w], axis=0), axis=1) / steps
    dots = np.clip(np.abs(np.sum(quat[w][1:] * quat[w][:-1], axis=1)), 0.0, 1.0)
    turn = 2.0 * np.arccos(dots) / steps
    # The excursion is the diagonal of the box the hold's positions fill, so a swing that returns still counts.
    drift = float(np.linalg.norm(pos[w].max(axis=0) - pos[w].min(axis=0)))
    turned = float((2.0 * np.arccos(np.clip(np.abs(quat[w] @ quat[-1]), 0.0, 1.0))).max())
    touched = [i for i in range(w.start, len(s)) if _foreign(contacts[i], head)]
    unsupported = [i for i in range(w.start, len(s)) if not _supported(contacts[i], head)]
    foreign = [i for i in range(len(s)) if _foreign(contacts[i], head)]
    # The last touched sample is the reference, so a jump as the jaws let go counts.
    # The clamp begins with the first unbroken CLAMPED_S in which the gasket touches the portafilter and pushes with
    # the limit: a brush before that is no start, and nothing that happens later moves the start.
    on_gasket = np.array([_touches(x, head.pf_prefix, head.prefix + GASKET) for x in contacts])
    grip = _first_run(on_gasket & (gasket[:, 1] * head.gasket_k >= CLAMP_MIN), int(np.ceil(CLAMPED_S / dt - 1e-9)) + 1)
    free = slice(min([w.start] + foreign[-1:] + ([] if grip is None else [grip])), len(s))
    # The largest change between any two samples, so a move one way and then the other counts in whole.
    shifted = _diameter(pos[free])
    free_turn = _diameter(_rotation_vectors(quat[free]))
    clamp = gasket[w, 1] * head.gasket_k
    apart = int((~on_gasket[w]).sum())
    metrics = {
        "clamp_force_n": float(clamp.min()),
        "gripper_force_n": float(np.abs(load[:, 1:4]).max()),
        "gripper_moment_nm": float(np.abs(load[:, 4:]).max()),
        "free_shift_m": shifted,
        "free_turn_rad": free_turn,
        "free_tilt_rad": float(tilt[free].max()),
        "start_depth_m": float(depth[0]),
        "first_inserted_s": None if first is None else float(t[first] - t[0]),
        "max_tilt_after_insert_rad": None if first is None else float(tilt[first:].max()),
        "min_depth_after_insert_m": None if first is None else float(depth[first:].min()),
        "final_depth_m": float(depth[-1]),
        "final_lateral_m": float(lateral[-1]),
        "final_lock_error_rad": float(_wrap(yaw[-1] - head.lock)),
        "final_tilt_rad": float(tilt[-1]),
        "hold_drift_m": drift,
        "hold_turn_rad": turned,
        "unsupported_samples": len(unsupported),
        "foreign_contact_samples": len(touched),
        "gasket_apart_samples": apart,
        "tail_speed_mps": float(speed[-settle:].max()),
        "tail_turn_radps": float(turn[-settle:].max()),
    }
    held = {
        "started_outside": bool(depth[0] < -OUTSIDE_BELOW),
        "inserted": first is not None,
        "kept_in": first is not None and bool((depth[first:] >= -KEEP_DEPTH).all())
        and bool((tilt[first:] <= LOCK_TILT).all()),
        "locked": bool(locked[w].all()),
        "supported": not unsupported,
        "released": not touched,
        "settled": drift <= HOLD_DRIFT and turned <= HOLD_TURN and metrics["tail_speed_mps"] < SETTLE_SPEED
        and metrics["tail_turn_radps"] < SETTLE_TURN,
        "tight": shifted <= TIGHT_SHIFT and free_turn <= TIGHT_TURN and metrics["free_tilt_rad"] <= TIGHT_TILT,
        "clamped": bool((clamp >= CLAMP_MIN).all()) and not apart,
        "within_rating": metrics["gripper_force_n"] <= RATED_FORCE and metrics["gripper_moment_nm"] <= RATED_MOMENT,
    }
    failed = tuple(k for k in CONDITIONS if not held[k])
    return Verdict("FAIL" if failed else "PASS", failed, metrics)
