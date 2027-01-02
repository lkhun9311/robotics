# SPDX-License-Identifier: Apache-2.0
"""Judge of press brew, from recorded simulator state only.

It reads the cup's pose, the spheres' centres, the button's and the valve's positions, the pinch site's pose, the
load the gripper puts on the scene, the contacts, and the robot's final clearance.
Nothing about the controller's or the machine's commands is read, so a verdict cannot come from what either meant.

Stages; PASS needs every one:
- started: at the first sample the cup stands upright in its place under the spout, the espresso is all above the
  spout, the button is out, the valve is closed and the robot touches nothing;
- pressed: the button passed its switch point exactly once, and from when it first left its rest until then the
  gripper touched it with no gap longer than TOUCH_GAP, pushing at least FORCE_MIN;
  at every touch the gripper points along the button's axis with its pinch site near the cap;
- force: the net force of the gripper on the button never exceeds FORCE_MAX, and its moment never exceeds its rating;
- returned: the gripper touches the button in one go, from before the press until it lets it go for good;
  the button comes to rest only after that, within RETURN_S and moving only outward, and rests to the end;
- opened: the valve was closed until the button passed the switch point, moved only toward open and was open within
  OPEN_S of it, stayed open for the dose within DOSE_TOL, then moved only toward closed, was closed within OPEN_S and
  stays closed from that sample to the end;
- filled: at least FILL_MIN of the spheres came down through the spout's bore after the valve opened, without a jump,
  and each of those stays in the cup from when it first enters it to the end, at least the whole final HOLD_S;
  no sphere passes the spout before the valve opens or later than DRAIN_S after it has closed;
- cup_still: at every sample the cup is within CUP_MOVE of where it started, no more than CUP_TILT off upright and
  turned no more than CUP_TURN from its first pose;
- only_button: at no sample does any part of the robot touch anything but the button, nor any part but the gripper
  touch the button, the two contact records agree, and the gripper carries a force or a moment only in
  a step that starts with a touch;
- ended: through the final HOLD_S the gripper is still and the robot touches nothing, and it ends CLEAR or more from
  the machine and the cup, with the pinch site as far from the button.
INCONCLUSIVE means the recording cannot be judged: malformed, not finite, uneven, on different clocks, without the
right joints or with one outside its range, without every sphere or with one recorded twice, too coarse to see a touch
end, not the whole run from its start to its planned end, or shorter than the hold.
"""
from dataclasses import dataclass

import numpy as np

from .serve_judge import GRIPPER, Verdict, _angle, _bad, _contacts_ok, _mat, _real, _unit

BUTTON_JOINT, VALVE_JOINT = "brew_button", "valve"
HOLD_S = 2.0
PLACE_TOL = 0.010  # m, how far from its place the cup may start.
REST_TOL = 0.002  # m, how far from the tray's top the cup's underside may be.
CUP_MOVE, CUP_TILT, CUP_TURN = 0.001, np.radians(1.0), np.radians(1.0)
TOUCH_GAP = 0.01  # s a light cap may run ahead of the fingertips as they meet.
BUTTON_OUT = 0.0002  # m of travel below which the button counts as out.
AT_REST = 5e-5  # m from its stop within which the button rests; it is recorded 6e-6 m from it.
FORCE_MIN, FORCE_MAX = 3.0, 10.0  # N; the upper limit, above the 6 N of a stiff button, is our assumption.
RATED_MOMENT = (5.0, 5.0, 3.0)  # N m about each axis of the gripper; its rated 50 N per axis is above FORCE_MAX.
RETURN_S, OPEN_S, DOSE_TOL = 0.5, 0.3, 0.3  # s
DRAIN_S = 0.2  # s for what is below the closed valve to leave the spout.
RANGE_TOL = 5e-4  # m past its range that a joint may be read, because its stop gives a little.
PINCH_NEAR, PRESS_ANGLE = 0.025, np.radians(3.0)  # Of the pinch site from the cap, and of the gripper from its axis.
FALL_MAX = 2.0  # m/s; a fall from the store to the cup's floor ends at 1.8.
# s, the rounding of the clock: a run's clock, a sum of steps, is up to 2e-12 s off.
# Every comparison with a deadline allows for it, and for no more.
ROUND_S = 1e-11
FILL_MIN = 0.95
STILL_MOVE, STILL_TURN = 0.001, np.radians(0.5)
CLEAR = 0.05  # m

STAGES = ("started", "pressed", "force", "returned", "opened", "filled", "cup_still", "only_button", "ended")


@dataclass(frozen=True)
class Geometry:
    cup: tuple  # The centre of the cup's underside in its place.
    cup_floor: float  # The inside floor's height in the cup frame.
    cup_rim: float
    cup_r_floor: float  # The inner radius at the floor; it grows linearly to cup_r_rim.
    cup_r_rim: float
    cup_prefix: str
    spout_z: float  # The height of the spout's tip.
    button_geom: str
    switch_at: float  # Button travel at the switch point.
    valve_open: float  # Valve travel at which it covers none of the bore.
    valve_closed: float  # Valve travel up to which it covers all of the bore.
    dose_s: float
    shots: int  # How many spheres the espresso has.
    shot_r: float
    spout: tuple  # (x, y) of the spout's axis.
    bore: float  # Half the width of the spout's bore.
    button: tuple  # The centre of the cap's face with the button out.
    button_axis: tuple  # The unit vector along which the button goes in.
    button_travel: float  # The joints' ranges, from zero.
    valve_travel: float


def _inside(cup_row, shots, geo):
    """Per sphere, True when its centre is inside the cup at this sample."""
    local = (shots - cup_row[1:4]) @ _mat(cup_row[4:8])
    part = (local[:, 2] - geo.cup_floor) / (geo.cup_rim - geo.cup_floor)
    radius = geo.cup_r_floor + (geo.cup_r_rim - geo.cup_r_floor) * part
    return (part > 0.0) & (part < 1.0) & (np.hypot(local[:, 0], local[:, 1]) < radius)


def _closest(points):
    """The smallest distance between two of the points."""
    gaps = np.linalg.norm(points[:, None] - points[None], axis=2)
    return float(gaps[~np.eye(len(points), dtype=bool)].min(initial=np.inf))


def _touched_by_gripper(pairs):
    """The geoms or bodies other than the gripper's that the gripper touches in one sample of contacts."""
    return {b if a.startswith(GRIPPER) else a for a, b, *_ in pairs if a.startswith(GRIPPER) != b.startswith(GRIPPER)}


def _scalar(x):
    """x as a float; only a single real number is accepted."""
    a = _real(x)
    if a.ndim:
        raise TypeError("not a single number")
    return float(a)


def _read(cup, shots, joints, pinch, load, contacts, touches, clearance, geo, dt, seconds):
    """The inputs as arrays, or the reason they cannot be judged."""
    try:
        if set(joints) != {BUTTON_JOINT, VALVE_JOINT}:
            return "not the button's and the valve's joints"
        button, valve = joints[BUTTON_JOINT], joints[VALVE_JOINT]
        cup, button, valve, pinch, load = (_real(s) for s in (cup, button, valve, pinch, load))
        shots, contacts, touches = _real(shots), list(contacts), list(touches)
        dt, clearance, seconds = (_scalar(x) for x in (dt, clearance, seconds))
    except (TypeError, ValueError, OverflowError, AttributeError, KeyError, IndexError):
        return "an input is not made of numbers"
    n = len(cup) if cup.ndim == 2 else 0
    if n < 2 or not (np.all(np.isfinite([dt, clearance, seconds])) and dt > 0):
        return "no samples, no interval, no clearance or no length"
    if (_bad(cup, n, 8) or _bad(button, n, 2) or _bad(valve, n, 2) or _bad(pinch, n, 8) or _bad(load, n, 7)
            or shots.ndim != 3 or shots.shape[0] != n or shots.shape[1] != geo.shots or geo.shots < 1
            or shots.shape[2] != 3
            or not np.all(np.isfinite(shots)) or len(contacts) != n or len(touches) != n
            or not _contacts_ok(contacts) or not _contacts_ok(touches) or not _unit(cup) or not _unit(pinch)):
        return "a malformed input"
    if dt > TOUCH_GAP + ROUND_S:
        return "too coarse to see a touch end"
    for stream, travel in ((button, geo.button_travel), (valve, geo.valve_travel)):
        if stream[:, 1].min() < -RANGE_TOL or stream[:, 1].max() > travel + RANGE_TOL:
            return "a joint outside its range"
    # Two spheres in one place are one sphere recorded twice.
    if any(_closest(shots[i]) < geo.shot_r for i in (0, -1)):
        return "spheres inside each other"
    t = cup[:, 0]
    if not np.allclose(np.diff(t), dt, rtol=0, atol=dt * 1e-3):
        return "uneven samples"
    if any(not np.array_equal(s[:, 0], t) for s in (button, valve, pinch, load)):
        return "the streams run on different clocks"
    # A record that lacks its start or its end could hide what happened there.
    if abs(t[0]) >= dt / 2 or n - 1 != round(seconds / dt):
        return "not the whole run"
    if t[-1] - t[0] < HOLD_S - ROUND_S:
        return "shorter than the hold"
    return cup, shots, button[:, 1], valve[:, 1], pinch, load, contacts, touches, clearance


def judge(cup, shots, joints, pinch, load, contacts, touches, clearance, geo, dt, seconds):
    """The verdict on one run.

    joints maps BUTTON_JOINT and VALVE_JOINT, and nothing else, to (N, 2) arrays of t and position.
    touches holds (robot body, scene geom) pairs for the whole robot, per sample.
    seconds is how long the whole run lasts; a record that stops earlier or later is not judged.
    """
    read = _read(cup, shots, joints, pinch, load, contacts, touches, clearance, geo, dt, seconds)
    if isinstance(read, str):
        return Verdict("INCONCLUSIVE", detail={"reason": read})
    cup, shots, button, valve, pinch, load, contacts, touches, clearance = read
    t, n = cup[:, 0], len(cup)
    hold = int(np.searchsorted(t, t[-1] - HOLD_S + ROUND_S, side="right")) - 1
    by_contacts = [_touched_by_gripper(pairs) for pairs in contacts]
    on_button = np.array([geo.button_geom in names for names in by_contacts])
    # Only the gripper may touch, and only the button, in either record.
    strays = set().union(*by_contacts) - {geo.button_geom}
    strays |= {g if g != geo.button_geom else f"{g} by {body}" for pairs in touches for body, g, *_ in pairs
               if g != geo.button_geom or not body.startswith(GRIPPER)}
    agree = all(names == _touched_by_gripper(pairs) for names, pairs in zip(by_contacts, touches))
    touching = np.array([bool(p) for p in touches]) | on_button
    place = np.array(geo.cup)
    moved = np.linalg.norm(cup[:, 1:4] - place, axis=1)
    from_start = np.linalg.norm(cup[:, 1:4] - cup[0, 1:4], axis=1)
    tilt = np.array([np.arccos(np.clip(_mat(q)[2, 2], -1.0, 1.0)) for q in cup[:, 4:8]])
    is_open, is_closed = valve >= geo.valve_open, valve <= geo.valve_closed
    past = button >= geo.switch_at
    made = np.flatnonzero(past & ~np.concatenate([[False], past[:-1]]))
    ok = dict.fromkeys(STAGES, False)
    detail = {"presses": len(made), "travel_max_mm": 1e3 * float(button.max())}

    ok["started"] = bool(np.linalg.norm(cup[0, 1:3] - place[:2]) <= PLACE_TOL and abs(cup[0, 3] - place[2]) <= REST_TOL
                         and tilt[0] <= CUP_TILT and np.all(shots[0, :, 2] > geo.spout_z)
                         and button[0] <= BUTTON_OUT and is_closed[0] and not touching[0])

    force = np.linalg.norm(load[:, 1:4], axis=1)
    detail["force_max_n"] = float(force.max())
    moved_in = np.flatnonzero(button > BUTTON_OUT)
    # A button never seen at rest before it passed the switch point was not seen being pressed.
    if len(made) == 1 and moved_in[0] > 0:
        at, left = int(made[0]), int(moved_in[0])
        seen = np.concatenate([[left - 1], left + np.flatnonzero(on_button[left:at + 1])])
        gap = float(np.diff(t[seen]).max(initial=0.0))
        push = float(load[left:at + 1, 3].max())
        reach = np.linalg.norm(pinch[on_button, 1:4] - np.array(geo.button), axis=1)
        aim = np.array([_mat(q)[:, 2] @ np.array(geo.button_axis) for q in pinch[on_button, 4:8]])
        detail["touch_gap_max_s"], detail["push_n"] = gap, push
        ok["pressed"] = bool(on_button[at] and gap <= TOUCH_GAP + ROUND_S and push >= FORCE_MIN
                             and reach.max() <= PINCH_NEAR and aim.min() >= np.cos(PRESS_ANGLE))

    ok["force"] = bool(FORCE_MIN <= load[:, 3].max() and force.max() <= FORCE_MAX
                       and np.all(np.abs(load[:, 4:7]).max(axis=0) <= RATED_MOMENT))

    # The gripper lets go at its last touch in the whole record, and the button rests from the first sample after which
    # it never leaves its stop again.
    touched, away_from_stop = np.flatnonzero(on_button), np.flatnonzero(np.abs(button) > AT_REST)
    rests = int(away_from_stop[-1]) + 1 if len(away_from_stop) else 0
    if len(made) and len(touched) and made[-1] <= touched[-1] < rests < n:
        let_go = int(touched[-1])
        detail["return_s"] = float(t[rests] - t[let_go])
        # Recorded releases show no inward motion at all until the button is out, so none is allowed.
        inward = (np.diff(button[let_go:]) > 0) & (button[let_go + 1:] > AT_REST)
        ok["returned"] = bool(np.diff(t[touched]).max(initial=0.0) <= TOUCH_GAP + ROUND_S and not inward.any()
                              and t[rests] - t[let_go] <= RETURN_S + ROUND_S)

    opened = np.flatnonzero(is_open)
    shut = opened[-1] + np.flatnonzero(is_closed[opened[-1]:]) if len(opened) else ()
    if len(opened):
        first, last = int(opened[0]), int(opened[-1])
        detail["valve_open_s"] = float(t[last] - t[first])
        detail["open_delay_s"] = float(t[first] - t[made[0]]) if len(made) else None
    if len(shut) and len(made):
        at, shut = int(made[0]), int(shut[0])
        # Between closed and open the valve moves one way only; its recorded ramps show no noise at all.
        ok["opened"] = bool(is_closed[:at + 1].all() and at < first and t[first] - t[at] <= OPEN_S + ROUND_S
                            and np.diff(valve[at:first + 1]).min() >= 0 and is_open[first:last + 1].all()
                            and abs(t[last] - t[first] - geo.dose_s) <= DOSE_TOL + ROUND_S
                            and np.diff(valve[last:shut + 1]).max() <= 0
                            and t[shut] - t[last] <= OPEN_S + ROUND_S and is_closed[shut:].all())

    below = shots[:, :, 2] < geo.spout_z
    down = ~below[:-1] & below[1:]  # Per step and sphere, whether it passes the spout's tip.
    beside = np.hypot(shots[1:, :, 0] - geo.spout[0], shots[1:, :, 1] - geo.spout[1]) > geo.bore
    jumped = (np.linalg.norm(np.diff(shots, axis=0), axis=2) > FALL_MAX * np.diff(t)[:, None]).any(axis=0)
    poured = down.any(axis=0) & ~(down & beside).any(axis=0) & ~jumped
    # The same spheres must stay in the cup, from when each first enters it and through the hold.
    inside = np.array([_inside(cup[i], shots[i], geo) for i in range(n)])
    kept = poured & inside[hold:].all(axis=0) & (np.diff(inside.astype(int), axis=0) >= 0).all(axis=0)
    detail["in_cup"], detail["shots"] = int(kept.sum()), shots.shape[1]
    if len(opened):
        late = t[1:] - (t[shut] if isinstance(shut, int) else np.inf) > DRAIN_S + ROUND_S
        ok["filled"] = bool(kept.sum() >= FILL_MIN * shots.shape[1] and not below[:opened[0] + 1].any()
                            and not down[late].any())

    detail["cup_moved_mm"], detail["cup_tilt_deg"] = 1e3 * float(from_start.max()), float(np.degrees(tilt.max()))
    spun = float(_angle(cup[:, 4:8], cup[:1, 4:8]).max())
    detail["cup_turn_deg"] = float(np.degrees(spun))
    ok["cup_still"] = bool(from_start.max() <= CUP_MOVE and moved.max() <= PLACE_TOL + CUP_MOVE
                           and tilt.max() <= CUP_TILT and spun <= CUP_TURN)

    detail["touched"] = sorted(strays)
    # A sample's load is that of the step that ends there, so the touch that carries it is in the sample before.
    loaded = np.any(load[:, 1:7] != 0.0, axis=1)
    unseen = loaded[0] or np.any(loaded[1:] & ~on_button[:-1])
    detail["contacts_agree"] = agree
    ok["only_button"] = bool(not strays and agree and not unseen)

    rest = pinch[hold:]
    drift = float(np.linalg.norm(rest[:, 1:4] - rest[0, 1:4], axis=1).max())
    turn = float(_angle(rest[:, 4:8], rest[:1, 4:8]).max())
    away = float(np.linalg.norm(rest[:, 1:4] - np.array(geo.button), axis=1).min())
    detail["clearance_mm"], detail["hold_drift_mm"] = 1e3 * clearance, 1e3 * drift
    ok["ended"] = bool(drift <= STILL_MOVE and turn <= STILL_TURN and not touching[hold:].any()
                       and min(clearance, away) >= CLEAR)

    failed = [s for s in STAGES if not ok[s]]
    return Verdict("FAIL" if failed else "PASS", failed, detail)
