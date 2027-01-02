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
  until the first touch the button stays within AT_REST of its stop, and until the switch point never beyond that;
  at every touch the gripper points along the button's axis with its pinch site near the cap;
- force: the net force of the gripper on the button never exceeds FORCE_MAX, its moment never exceeds its rating, and
  from the switch point on the gripper pushes at least FORCE_MIN on average while it holds the button in;
- returned: the gripper touches the button in one go, from before the press until it lets it go for good;
  after the last sample at or past the switch point the button moves only outward until it reaches its stop,
  touched or not, and from then to the end it stays within AT_REST of it,
  so no overshoot and no later excursion to either side is allowed;
  it first comes to rest, within SETTLED of its stop and slower than REST_SPEED, only after the gripper has let go,
  within RETURN_S of that and within SETTLE_S of reaching the stop, and never leaves SETTLED again;
- opened: the valve was closed until the button passed the switch point, moved only toward open and was open within
  OPEN_S of it, stayed open for the dose within DOSE_TOL, then moved only toward closed, was closed within OPEN_S and
  stays closed from that sample to the end, still through the final HOLD_S;
- filled: at least FILL_MIN of the spheres came down through the spout's bore after the valve opened, without a jump,
  were inside the bore both before and after they passed its tip, and went into the cup through its mouth;
  each of those stays in the cup from when it first enters it to the end, at least the whole final HOLD_S,
  through which it is wholly below the rim and moves no more than SHOT_MOVE;
  no sphere passes the spout before the valve opens or later than DRAIN_S after it has closed;
- cup_still: at every sample the cup stands on the tray, touches it from LAND_S after the start, is no more than
  CUP_TILT off upright and touches nothing but the tray and the espresso;
  between any two samples it moved no more than CUP_MOVE and turned no more than CUP_TURN about any axis;
- only_button: at no sample does any part of the robot touch anything but the button, nor any part but the gripper
  touch the button, the two contact records agree, and the gripper carries a force or a moment only in
  a step that starts with a touch;
- ended: between any two samples of the final HOLD_S the gripper is still, and the robot touches nothing;
  it ends CLEAR or more from the machine and the cup, with the pinch site as far from the button and the cup.
INCONCLUSIVE means the recording cannot be judged: malformed, not finite, uneven, on different clocks, without the
right joints or with one outside its range, without every sphere or with two in one place at any sample, too coarse to
see a touch end, not the whole run from its start to its planned end, or shorter than the hold.
"""
from dataclasses import dataclass

import numpy as np

from .record import final, on_grid
from .serve_judge import GRIPPER, Verdict, _bad, _contacts_ok, _mat, _real, _unit

BUTTON_JOINT, VALVE_JOINT = "brew_button", "valve"
HOLD_S = 2.0
PLACE_TOL = 0.010  # m, how far from its place the cup may start.
REST_TOL = 0.002  # m, how far from the tray's top the cup's underside may be.
LAND_S = 0.01  # s for the cup to settle the last 0.2 mm onto the tray; it is recorded to take 0.006 s.
CUP_MOVE, CUP_TILT, CUP_TURN = 0.001, np.radians(1.0), np.radians(1.0)
TOUCH_GAP = 0.01  # s a light cap may run ahead of the fingertips as they meet.
BUTTON_OUT = 0.0002  # m of travel below which the button counts as out.
# m from its stop: within AT_REST the button has reached it, and within SETTLED for good it is at rest.
# Recorded releases pass the stop by up to 4.6e-5 m and rest 1e-8 m from it.
AT_REST, SETTLED = 5e-5, 1e-5
REST_SPEED = 0.001  # m/s below which the button within SETTLED is at rest; it passes through that band at 0.004.
SETTLE_S = 0.15  # s from reaching the stop to rest; recorded releases take 0.09.
FORCE_MIN, FORCE_MAX = 3.0, 10.0  # N; the upper limit, above the 6 N of a stiff button, is our assumption.
RATED_MOMENT = (5.0, 5.0, 3.0)  # N m about each axis of the gripper; its rated 50 N per axis is above FORCE_MAX.
RETURN_S, OPEN_S, DOSE_TOL = 0.5, 0.3, 0.3  # s
DRAIN_S = 0.2  # s for what is below the closed valve to leave the spout.
RANGE_TOL = 5e-4  # m past its range that a joint may be read, because its stop gives a little.
PINCH_NEAR, PRESS_ANGLE = 0.025, np.radians(3.0)  # Of the pinch site from the cap, and of the gripper from its axis.
FALL_SPARE = 1.1  # How much faster than a free fall from the store to the cup's floor a sphere may be recorded.
# s, more than the rounding of a time on the grid and less than any step.
# Every comparison with a deadline allows for it, and for no more.
ROUND_S = 1e-11
FILL_MIN = 0.95
STILL_MOVE, STILL_TURN = 0.001, np.radians(0.5)
SHOT_MOVE = 0.001  # m a sphere in the cup may move through the hold.
VALVE_STILL = 1e-4  # m the closed valve may move through the hold.
SAME = 1e-9  # m or rad.
BATCH = 200  # Samples compared at once, so that the distances between all spheres fit in memory.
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
    tray_geom: str
    shot_prefix: str
    spout_z: float  # The height of the spout's tip.
    store_z: float  # The height of the spheres' centres in the store.
    button_geom: str
    switch_at: float  # Button travel at the switch point.
    valve_open: float  # Valve travel at which it covers none of the bore.
    valve_closed: float  # Valve travel up to which it covers all of the bore.
    dose_s: float
    shots: int  # How many spheres the espresso has.
    shot_r: float
    spout: tuple  # (x, y) of the spout's axis.
    bore: float  # Half the width of the spout's square bore, whose sides lie along and across button_axis.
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


def _over_mouth(cup_row, shots, geo):
    """Per sphere, True when its centre is at or above the cup's rim and within the mouth at this sample."""
    local = (shots - cup_row[1:4]) @ _mat(cup_row[4:8])
    return (local[:, 2] >= geo.cup_rim) & (np.hypot(local[:, 0], local[:, 1]) < geo.cup_r_rim)


def _closest(shots):
    """The smallest distance between two spheres over all samples, batch by batch."""
    a, b = np.triu_indices(shots.shape[1], 1)
    return min(float(np.linalg.norm(part[:, a] - part[:, b], axis=2).min(initial=np.inf))
               for part in (shots[i:i + BATCH] for i in range(0, len(shots), BATCH)))


def _spread(points):
    """The largest distance between two of the points, never above it and at most 3 * SAME below it.

    A move of exactly a limit is within it, so SAME is taken off for the rounding of the recorded places.
    Points within SAME of each other count as one, so a body at rest costs one point and not one for each sample.
    Of the rest, only a point whose farthest corner of their box is beyond the best distance so far can improve it.
    """
    p = points[np.unique(np.round((points - points[0]) / SAME), axis=0, return_index=True)[1]]
    best, far = 0.0, p[0]
    for _ in range(3):
        gaps = np.linalg.norm(p - far, axis=1)
        best, far = max(best, float(gaps.max())), p[np.argmax(gaps)]
    p = p[np.linalg.norm(np.maximum(p - p.min(axis=0), p.max(axis=0) - p), axis=1) > best]
    for i in range(0, len(p), BATCH):
        best = max(best, float(np.linalg.norm(p[i:i + BATCH, None] - p[None, i:], axis=2).max()))
    return max(0.0, best - SAME)


def _turned(quats):
    """How far apart two of the orientations are at most, from their rotation vectors off the first one, as _spread."""
    q = quats / np.linalg.norm(quats, axis=1, keepdims=True)
    w = q @ q[0]
    v = q[0, 0] * q[:, 1:] - q[:, :1] * q[0, 1:] - np.cross(q[0, 1:], q[:, 1:])
    v = np.where(w[:, None] < 0.0, -v, v)
    sine = np.linalg.norm(v, axis=1)
    scale = np.divide(2 * np.arctan2(sine, np.abs(w)), sine, out=np.full_like(sine, 2.0), where=sine > 1e-12)
    return _spread(v * scale[:, None])


def _array(x):
    """x as floats; only an array is taken, because building one from a list would hide a flag among numbers."""
    if not isinstance(x, np.ndarray):
        raise TypeError("not an array")
    return _real(x)


def _samples(x):
    if not isinstance(x, (list, tuple)):
        raise TypeError("not a list of samples")
    return x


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
        cup, button, valve, pinch, load = (_array(s) for s in (cup, button, valve, pinch, load))
        shots, contacts, touches = _array(shots), _samples(contacts), _samples(touches)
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
    if _closest(shots) < geo.shot_r:
        return "spheres inside each other"
    t = cup[:, 0]
    if any(not np.array_equal(s[:, 0], t) for s in (button, valve, pinch, load)):
        return "the streams run on different clocks"
    # A record that lacks its start or its end could hide what happened there.
    if not on_grid(t, dt, seconds):
        return "uneven samples, or not the whole run"
    if (n - 1) * dt < HOLD_S - ROUND_S:
        return "shorter than the hold"
    return cup, shots, button[:, 1], valve[:, 1], pinch, load, contacts, touches, clearance, dt


def judge(cup, shots, joints, pinch, load, contacts, touches, clearance, geo, dt, seconds):
    """The verdict on one run.

    joints maps BUTTON_JOINT and VALVE_JOINT, and nothing else, to (N, 2) arrays of t and position.
    touches holds (robot body, scene geom) pairs for the whole robot, per sample.
    seconds is how long the whole run lasts; a record that stops earlier or later is not judged.
    """
    read = _read(cup, shots, joints, pinch, load, contacts, touches, clearance, geo, dt, seconds)
    if isinstance(read, str):
        return Verdict("INCONCLUSIVE", detail={"reason": read})
    cup, shots, button, valve, pinch, load, contacts, touches, clearance, dt = read
    # Every time below is a place on the grid, because the recorded ones may each be a little off it.
    n = len(cup)
    t, hold = np.arange(n) * dt, final(n, HOLD_S, dt).start
    by_contacts = [_touched_by_gripper(pairs) for pairs in contacts]
    on_button = np.array([geo.button_geom in names for names in by_contacts])
    # Only the gripper may touch, and only the button, in either record.
    strays = set().union(*by_contacts) - {geo.button_geom}
    strays |= {g if g != geo.button_geom else f"{g} by {body}" for pairs in touches for body, g, *_ in pairs
               if g != geo.button_geom or not body.startswith(GRIPPER)}
    agree = all(names == _touched_by_gripper(pairs) for names, pairs in zip(by_contacts, touches))
    touching = np.array([bool(p) for p in touches]) | on_button
    place = np.array(geo.cup)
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
    if len(made) == 1 and moved_in[0] > 0 and on_button.any():
        at, left = int(made[0]), int(moved_in[0])
        seen = np.concatenate([[left - 1], left + np.flatnonzero(on_button[left:at + 1])])
        gap = float(np.diff(t[seen]).max(initial=0.0))
        push = float(load[left:at + 1, 3].max())
        reach = np.linalg.norm(pinch[on_button, 1:4] - np.array(geo.button), axis=1)
        aim = np.array([_mat(q)[:, 2] @ np.array(geo.button_axis) for q in pinch[on_button, 4:8]])
        detail["touch_gap_max_s"], detail["push_n"] = gap, push
        untouched = button[:int(np.argmax(on_button))]
        ok["pressed"] = bool(on_button[at] and gap <= TOUCH_GAP + ROUND_S and push >= FORCE_MIN
                             and reach.max() <= PINCH_NEAR and aim.min() >= np.cos(PRESS_ANGLE)
                             and np.abs(untouched).max(initial=0.0) <= AT_REST and button[:at].min() >= -AT_REST)

    # The button's spring pushes back all the way out, so a hand that holds the button in carries that push.
    hand = on_button & (button > BUTTON_OUT) & (np.arange(n) >= (made[0] if len(made) else n))
    held_in = load[1:, 3][hand[:-1]]
    detail["push_mean_n"] = float(held_in.mean()) if len(held_in) else 0.0
    ok["force"] = bool(len(held_in) and held_in.mean() >= FORCE_MIN and force.max() <= FORCE_MAX
                       and np.all(np.abs(load[:, 4:7]).max(axis=0) <= RATED_MOMENT))

    # The gripper lets go at its last touch in the whole record.
    touched = np.flatnonzero(on_button)
    stop = made[-1] + np.flatnonzero(button[made[-1]:] <= AT_REST) if len(made) else ()
    # The return is dated by the button's first rest, and not by the last time it stirs.
    still = (np.abs(button[:-1]) <= SETTLED) & (np.abs(np.diff(button)) <= REST_SPEED * dt)
    rests = stop[0] + np.flatnonzero(still[stop[0]:]) if len(stop) else ()
    if len(rests) and len(touched) and made[-1] <= touched[-1] < rests[0]:
        let_go, stop, settled = int(touched[-1]), int(stop[0]), int(rests[0])
        detail["return_s"], detail["settle_s"] = float(t[settled] - t[let_go]), float(t[settled] - t[stop])
        detail["overshoot_mm"] = -1e3 * float(button[stop:].min())
        # The return begins at the last sample at or past the switch point, or at the last touch if that is earlier.
        # Recorded returns show no inward motion at all, so none is allowed.
        begins = min(let_go, int(np.flatnonzero(past)[-1]))
        ok["returned"] = bool(np.diff(t[touched]).max(initial=0.0) <= TOUCH_GAP + ROUND_S
                              and np.diff(button[begins:stop + 1]).max(initial=0.0) <= 0
                              and np.all(np.abs(button[stop:]) <= AT_REST)
                              and np.all(np.abs(button[settled:]) <= SETTLED)
                              and t[settled] - t[let_go] <= RETURN_S + ROUND_S
                              and t[settled] - t[stop] <= SETTLE_S + ROUND_S)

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
                            and t[shut] - t[last] <= OPEN_S + ROUND_S and is_closed[shut:].all()
                            and np.ptp(valve[hold:]) <= VALVE_STILL)

    below = shots[:, :, 2] < geo.spout_z
    down = ~below[:-1] & below[1:]  # Per step and sphere, whether it passes the spout's tip.
    # The bore is square and turned with the machine, whose front the button goes into.
    into, aside = np.array(geo.button_axis[:2]), np.array([-geo.button_axis[1], geo.button_axis[0]])
    off_axis = np.abs((shots[:, :, :2] - np.array(geo.spout)) @ np.stack([into, aside], 1)).max(axis=2) > geo.bore
    beside = off_axis[:-1] | off_axis[1:]  # In either of the two samples around the passing.
    fastest = FALL_SPARE * np.sqrt(2 * 9.81 * (geo.store_z - place[2] - geo.cup_floor))
    jumped = (np.linalg.norm(np.diff(shots, axis=0), axis=2) > fastest * np.diff(t)[:, None]).any(axis=0)
    poured = down.any(axis=0) & ~(down & beside).any(axis=0) & ~jumped
    # The same spheres must stay in the cup, from when each first enters it and through the hold.
    inside = np.array([_inside(cup[i], shots[i], geo) for i in range(n)])
    # A sphere that goes in must have been over the mouth in the sample before, and not beside the wall.
    enters = ~inside[:-1] & inside[1:]
    through_wall = np.zeros(shots.shape[1], dtype=bool)
    for i in np.flatnonzero(enters.any(axis=1)):
        through_wall |= enters[i] & ~_over_mouth(cup[i], shots[i], geo)
    kept = poured & ~through_wall & inside[hold:].all(axis=0) & (np.diff(inside.astype(int), axis=0) >= 0).all(axis=0)
    axes = np.array([_mat(q)[:, 2] for q in cup[hold:, 4:8]])
    up = np.einsum("nj,npj->np", axes, shots[hold:] - cup[hold:, None, 1:4])
    kept &= up.max(axis=0) + geo.shot_r <= geo.cup_rim
    kept &= np.array([_spread(shots[hold:, k]) for k in range(shots.shape[1])]) <= SHOT_MOVE
    detail["in_cup"], detail["shots"] = int(kept.sum()), shots.shape[1]
    if len(opened):
        late = t[1:] - (t[shut] if isinstance(shut, int) else np.inf) > DRAIN_S + ROUND_S
        ok["filled"] = bool(kept.sum() >= FILL_MIN * shots.shape[1] and not below[:opened[0] + 1].any()
                            and not down[late].any())

    slid, spun = _spread(cup[:, 1:4]), _turned(cup[:, 4:8])
    detail["cup_moved_mm"], detail["cup_tilt_deg"] = 1e3 * slid, float(np.degrees(tilt.max()))
    detail["cup_turn_deg"] = float(np.degrees(spun))
    on_cup = {q for pairs in contacts for a, b, *_ in pairs for p, q in ((a, b), (b, a))
              if p.startswith(geo.cup_prefix) and q != geo.tray_geom and not q.startswith(geo.shot_prefix)}
    on_tray = np.array([any(geo.tray_geom in (a, b) and (a + " " + b).count(geo.cup_prefix) for a, b, *_ in pairs)
                        for pairs in contacts])
    # The gripper on the cup is a stray touch of the robot, which only_button judges.
    ok["cup_still"] = bool(slid <= CUP_MOVE and spun <= CUP_TURN and tilt.max() <= CUP_TILT
                           and np.abs(cup[:, 3] - place[2]).max() <= REST_TOL
                           and on_tray[t - t[0] > LAND_S + ROUND_S].all()
                           and all(q.startswith(GRIPPER) for q in on_cup))

    detail["touched"] = sorted(strays)
    # A sample's load is that of the step that ends there, so the touch that carries it is in the sample before.
    loaded = np.any(load[:, 1:7] != 0.0, axis=1)
    unseen = loaded[0] or np.any(loaded[1:] & ~on_button[:-1])
    detail["contacts_agree"] = agree
    ok["only_button"] = bool(not strays and agree and not unseen)

    rest = pinch[hold:]
    drift, turn = _spread(rest[:, 1:4]), _turned(rest[:, 4:8])
    away = min(float(np.linalg.norm(rest[:, 1:4] - np.array(at), axis=1).min()) for at in (geo.button, geo.cup))
    detail["clearance_mm"], detail["hold_drift_mm"] = 1e3 * clearance, 1e3 * drift
    ok["ended"] = bool(drift <= STILL_MOVE and turn <= STILL_TURN and not touching[hold:].any()
                       and min(clearance, away) >= CLEAR)

    failed = [s for s in STAGES if not ok[s]]
    return Verdict("FAIL" if failed else "PASS", failed, detail)
