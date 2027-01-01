# SPDX-License-Identifier: Apache-2.0
"""Judge of brew and serve (#126), from the cup's and the shots' pose streams, the button joint and contacts only.

The inputs are the (t, x, y, z, qw, qx, qy, qz) samples of the cup's and each shot's free joint, the (t, position)
samples of the button joint, the contact pairs of each sample and the fixed geometry of the scene.
Nothing about the arm's commands or the script is read, so a verdict cannot come from what the controller meant to do.

The cup's frame has its origin at the centre of the outside of its base and z up.
A shot is in the cup when, in the cup's frame, it is inside the inner radius and between the floor and the rim.
The gripper is any geom whose name starts with "gripper/".

Stages, in order; PASS needs every one:
- started: at the first sample the cup stands upright on its stand, away from the spout, no shot is in it and the
  button is out;
- placed: the cup stood under the spout, upright, on the tray and untouched by the gripper, from before the plate
  first uncovered any of the tube until it covered all of it again;
- pressed: the button travelled far enough to open the gate;
- brewed: when the gripper next touched the cup after the plate closed, at least BREW_MIN of the shots were in it
  that had not been in it before the plate opened.
  One push opens the plate gradually, so a shot that falls while it is partly open is brewed too;
- carried: at least CARRY_MIN of the shots that were in the cup then stay in it at every sample until the end, so a
  shot that leaves the cup and comes back is spilled;
- served: through the final HOLD_S the cup is on the board near its centre, upright, untouched by the gripper and at
  rest, neither sliding nor turning.
INCONCLUSIVE means the streams cannot be judged: malformed, not finite, uneven, on different clocks, with a
quaternion that is not a rotation, with a malformed contact, too coarse to see the settling, or shorter than the
hold.
FAIL names each stage that did not hold.
"""
import numbers
from dataclasses import dataclass, field

import numpy as np

HOLD_S = 2.0
PRE_OPEN_S = 0.2  # How long the cup must stand under the spout before the plate opens.
SETTLE_S = 0.5
SETTLE_SPEED = 0.005  # m/s
SETTLE_TURN = 0.05  # rad/s
HOLD_TURN = np.radians(1.0)  # How far it may turn through the hold.
HOLD_DRIFT = 0.002  # m
UPRIGHT = np.radians(8.0)  # The largest tilt of an upright cup.
PLACE_TOL = 0.012  # m, how far the cup's axis may stand from the spout's.
SERVE_TOL = 0.035  # m, how far the cup's axis may stand from the board's centre.
REST_TOL = 0.004  # m, how far above a surface the cup's base may be and still stand on it.
START_AWAY = 0.10  # m, how far from the spout the cup must start.
START_TOL = 0.01  # m, how far from its stand's centre the cup may start.
BUTTON_OUT = 0.002  # m of travel below which the button counts as out.
BREW_MIN = 0.8
CARRY_MIN = 0.9
GRIPPER = "gripper/"

STAGES = ("started", "placed", "pressed", "brewed", "carried", "served")


@dataclass(frozen=True)
class Geometry:
    spout: tuple  # (x, y) of the tube's axis.
    board: tuple  # (x, y) of the board's centre.
    plat_z: float  # The top of the drip tray.
    board_top: float
    cup_inner_r: float
    cup_floor: float  # The inside floor's height in the cup frame.
    cup_rim: float  # The rim's height in the cup frame.
    cup_prefix: str
    start: tuple  # (x, y) of the cup stand's centre.
    open_travel: float  # Button travel at which the gate no longer covers the tube.
    close_travel: float  # Button travel up to which the gate still covers all of the tube.


@dataclass
class Verdict:
    verdict: str
    failed: list = field(default_factory=list)
    detail: dict = field(default_factory=dict)


def _mat(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(q):
    return float(np.arccos(np.clip(_mat(q)[2, 2], -1.0, 1.0)))


def _inside(cup_row, shot_rows, geo):
    """Per shot, True when it is in the cup at this sample."""
    pos, m = cup_row[1:4], _mat(cup_row[4:8])
    local = (shot_rows[:, 1:4] - pos) @ m
    r = np.hypot(local[:, 0], local[:, 1])
    return (r < geo.cup_inner_r) & (local[:, 2] > geo.cup_floor - 0.001) & (local[:, 2] < geo.cup_rim)


def _contacts_ok(contacts):
    """True when every sample is a sequence of pairs whose first two fields are geom names."""
    for pairs in contacts:
        if not isinstance(pairs, (list, tuple)):
            return False
        for pair in pairs:
            if not isinstance(pair, (list, tuple)) or len(pair) < 2 or not all(isinstance(x, str) for x in pair[:2]):
                return False
    return True


def _gripper_on_cup(pairs, geo):
    for a, b, *_ in pairs:
        if (a.startswith(GRIPPER) and b.startswith(geo.cup_prefix)) or (
                b.startswith(GRIPPER) and a.startswith(geo.cup_prefix)):
            return True
    return False


def _angle(q1, q2):
    """The rotation angle between quaternions, row by row (q2 may be one row), each normalised first."""
    q1 = q1 / np.linalg.norm(q1, axis=1, keepdims=True)
    q2 = q2 / np.linalg.norm(q2, axis=1, keepdims=True)
    dots = np.abs(np.sum(q1 * q2, axis=1))
    return 2 * np.arccos(np.clip(dots, -1.0, 1.0))


def _real(stream):
    """stream as a float array; anything but real numbers is refused, because a conversion could hide it."""
    a = np.asarray(stream)
    if a.dtype.kind not in "fiu":
        raise TypeError(f"a stream of dtype {a.dtype}")
    return a.astype(float)


def _unit(stream):
    """True when every quaternion of a pose stream has a norm near one, so a rotation can be read from it."""
    return bool(np.all(np.abs(np.linalg.norm(stream[:, 4:8], axis=1) - 1.0) < 1e-3))


def _bad(stream, n, width):
    return stream.ndim != 2 or stream.shape != (n, width) or not np.all(np.isfinite(stream))


def judge(cup, shots, button, contacts, geo, dt):
    try:
        cup, button = _real(cup), _real(button)
        shot_list = [_real(s) for _, s in sorted(shots.items())]
        contacts = list(contacts)
    except (TypeError, ValueError, AttributeError, OverflowError):
        return Verdict("INCONCLUSIVE", detail={"reason": "a stream is not an array"})
    try:
        if isinstance(dt, bool) or not isinstance(dt, numbers.Real):
            raise TypeError("not a real number")
        dt = float(dt)
    except (TypeError, ValueError, OverflowError):
        return Verdict("INCONCLUSIVE", detail={"reason": "the sampling interval is not a number"})
    if not (np.isfinite(dt) and dt > 0):
        return Verdict("INCONCLUSIVE", detail={"reason": "the sampling interval is not finite and positive"})
    if cup.ndim != 2 or len(cup) < 2:
        return Verdict("INCONCLUSIVE", detail={"reason": "malformed, uneven or too short"})
    n = len(cup)
    if (SETTLE_S / dt < 1.5 or not _contacts_ok(contacts) or _bad(cup, n, 8)
            or _bad(button, n, 2) or len(contacts) != n
            or not shot_list or any(_bad(s, n, 8) for s in shot_list)
            or not np.allclose(np.diff(cup[:, 0]), dt, atol=dt * 1e-3)
            or not np.array_equal(button[:, 0], cup[:, 0])
            or any(not np.array_equal(s[:, 0], cup[:, 0]) for s in shot_list)
            or not _unit(cup) or any(not _unit(s) for s in shot_list)):
        return Verdict("INCONCLUSIVE", detail={"reason": "malformed, uneven or too short"})
    t = cup[:, 0]
    # The hold starts at the sample at or just before HOLD_S from the end, read from the clock and not from dt.
    hold_i = int(np.searchsorted(t, t[-1] - HOLD_S + 1e-9, side="right")) - 1
    if hold_i < 0:
        return Verdict("INCONCLUSIVE", detail={"reason": "malformed, uneven or too short"})
    shot_rows = np.stack(shot_list, axis=1)  # (n, shots, 8)
    touched = np.array([_gripper_on_cup(c, geo) for c in contacts])
    travel = button[:, 1]
    gate_open = travel >= geo.open_travel
    spout, board, start = np.array(geo.spout), np.array(geo.board), np.array(geo.start)
    failed, detail = [], {}

    # started
    c0 = cup[0]
    ok = (np.linalg.norm(c0[1:3] - start) <= START_TOL and np.linalg.norm(c0[1:3] - spout) >= START_AWAY
          and abs(c0[3] - geo.plat_z) <= REST_TOL and _tilt(c0[4:8]) <= UPRIGHT
          and not _inside(c0, shot_rows[0], geo).any() and travel[0] <= BUTTON_OUT)
    if not ok:
        failed.append("started")

    # pressed
    opened = np.flatnonzero(gate_open)
    detail["max_travel"] = float(travel.max())
    if not len(opened):
        failed.append("pressed")
    # placed: the cup stands under the spout from just before the plate uncovers the tube until it covers it again.
    # The first sample with the tube covered again belongs to the window, so a touch at that instant is not after it.
    early = np.zeros(len(shot_list), dtype=bool)  # Shots seen in the cup before the plate uncovered the tube.
    gap = np.flatnonzero(travel > geo.close_travel)
    if len(opened):
        first, last = int(gap[0]), int(gap[-1]) + 1
        for i in range(first + 1):
            early |= _inside(cup[i], shot_rows[i], geo)
        # The cup must be seen standing there for PRE_OPEN_S before the plate opens, so the run needs that history.
        begin = int(np.searchsorted(t, t[first] - PRE_OPEN_S + 1e-9, side="right")) - 1
        window = slice(max(0, begin), last + 1)
        off = np.linalg.norm(cup[window, 1:3] - spout, axis=1)
        tilt = np.array([_tilt(r[4:8]) for r in cup[window]])
        base = cup[window, 3] - geo.plat_z
        detail["place_offset_max"] = float(off.max())
        if not (begin >= 0 and last < n and off.max() <= PLACE_TOL and tilt.max() <= UPRIGHT
                and np.all(np.abs(base) <= REST_TOL) and not touched[window].any()):
            failed.append("placed")
    else:
        # With no flow there is no window; the cup must still have stood under the spout at some point.
        under = [i for i in range(n) if np.linalg.norm(cup[i, 1:3] - spout) <= PLACE_TOL
                 and abs(cup[i, 3] - geo.plat_z) <= REST_TOL and _tilt(cup[i, 4:8]) <= UPRIGHT and not touched[i]]
        if not under:
            failed.append("placed")
        last = under[-1] if under else n - 1

    # brewed: counted when the gripper next touches the cup after the gate closed (or at the end).
    # With no such touch the cup was never taken from the tray, so nothing was brewed into a cup that was carried.
    after = np.flatnonzero(touched[last + 1:]) if len(opened) else np.array([], dtype=int)
    at = int(last + 1 + after[0]) if len(after) else None
    # A shot that was in the cup before the plate opened was not brewed by this press.
    brewed_in = _inside(cup[at], shot_rows[at], geo) & ~early if at is not None else np.zeros_like(early)
    detail["brewed"] = int(brewed_in.sum())
    if brewed_in.sum() < BREW_MIN * len(shot_list):
        failed.append("brewed")

    # carried: the brewed shots that never leave the cup from the pick-up to the end.
    stayed = brewed_in.copy()
    for i in range(at if at is not None else n, n):
        stayed &= _inside(cup[i], shot_rows[i], geo)
    kept = int(stayed.sum())
    detail["kept"] = kept
    if not brewed_in.any() or kept < CARRY_MIN * brewed_in.sum():
        failed.append("carried")

    # served
    hold = cup[hold_i:]
    off = np.linalg.norm(hold[:, 1:3] - board, axis=1)
    tilt = np.array([_tilt(r[4:8]) for r in hold])
    base = hold[:, 3] - geo.board_top
    drift = np.linalg.norm(hold[:, 1:4] - hold[0, 1:4], axis=1).max()
    # The sliding speed through the whole hold, as for turning, so a cup that wobbles and then stops is not at rest.
    # Each step is divided by its own measured interval, because the clock may differ a little from dt.
    steps = np.diff(hold[:, 0])
    speed = (np.linalg.norm(np.diff(hold[:, 1:4], axis=0), axis=1) / steps).max()
    # The turning rate through the whole hold, so a cup that rocks and then stops is not at rest.
    settle_turn = float((_angle(hold[1:, 4:8], hold[:-1, 4:8]) / steps).max())
    # Through the whole hold, the cup may turn no more than HOLD_TURN from where the hold began.
    hold_turn = float(_angle(hold[:, 4:8], hold[:1, 4:8]).max())
    detail["settle_turn"], detail["hold_turn"] = settle_turn, hold_turn
    detail["serve_offset_max"] = float(off.max())
    if not (off.max() <= SERVE_TOL and tilt.max() <= UPRIGHT and np.all(np.abs(base) <= REST_TOL)
            and not touched[hold_i:].any() and drift <= HOLD_DRIFT and speed <= SETTLE_SPEED
            and settle_turn <= SETTLE_TURN and hold_turn <= HOLD_TURN):
        failed.append("served")

    return Verdict("FAIL" if failed else "PASS", failed, detail)
