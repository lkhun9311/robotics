# SPDX-License-Identifier: Apache-2.0
"""Judge of press brew, from recorded simulator state only.

It reads the cup's pose, the spheres' centres, the button's and the valve's positions, the pinch site's pose, the
load the gripper puts on the scene, the contacts, and the robot's final clearance.
Nothing about the controller's or the machine's commands is read, so a verdict cannot come from what either meant.

Stages; PASS needs every one:
- started: at the first sample the cup stands upright in its place under the spout, the espresso is all above the
  spout, the button is out, the valve is closed and the robot touches nothing;
- pressed: the button passed its switch point exactly once, and the gripper touched it then and, with no gap longer
  than TOUCH_GAP, from when it left its rest;
- force: the largest push on the button along the approach is between FORCE_MIN and FORCE_MAX, and the gripper's load
  never exceeds its rating;
- returned: the button is out again within RETURN_S of the last touch and stays out to the end;
- opened: the valve was closed until the button passed the switch point, opened within OPEN_S of it, stayed open
  for the dose within DOSE_TOL, and is closed from then to the end;
- filled: through the final HOLD_S at least FILL_MIN of the spheres are in the cup, and none had left the spout
  before the valve opened;
- cup_still: at every sample the cup is within CUP_MOVE of where it started, no more than CUP_TILT off upright and
  turned no more than CUP_TURN from its first pose;
- only_button: at no sample does any part of the robot touch anything but the button;
- ended: through the final HOLD_S the gripper is still and the robot touches nothing, and it ends CLEAR or more from
  the machine and the cup.
INCONCLUSIVE means the recording cannot be judged: malformed, not finite, uneven, on different clocks, without the
right joints, without every sphere, not the whole run from its start to its planned end, or shorter than the hold.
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
FORCE_MIN, FORCE_MAX = 3.0, 10.0  # N; the upper limit, above the 6 N of a stiff button, is our assumption.
RATED_FORCE, RATED_MOMENT = 50.0, (5.0, 5.0, 3.0)  # N per axis and N m about each axis of the gripper.
RETURN_S, OPEN_S, DOSE_TOL = 0.5, 0.3, 0.3  # s
ROUND_S = 1e-9  # s, so that rounding of the clock never drops the sample exactly at the end of an interval.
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


def _inside(cup_row, shots, geo):
    """Per sphere, True when its centre is inside the cup at this sample."""
    local = (shots - cup_row[1:4]) @ _mat(cup_row[4:8])
    part = (local[:, 2] - geo.cup_floor) / (geo.cup_rim - geo.cup_floor)
    radius = geo.cup_r_floor + (geo.cup_r_rim - geo.cup_r_floor) * part
    return (part > 0.0) & (part < 1.0) & (np.hypot(local[:, 0], local[:, 1]) < radius)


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
    t = cup[:, 0]
    if not np.allclose(np.diff(t), dt, rtol=0, atol=dt * 1e-3):
        return "uneven samples"
    if any(not np.array_equal(s[:, 0], t) for s in (button, valve, pinch, load)):
        return "the streams run on different clocks"
    # A record that lacks its start or its end could hide what happened there.
    if abs(t[0]) >= dt / 2 or n - 1 != round(seconds / dt):
        return "not the whole run"
    if t[-1] - t[0] < HOLD_S:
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
    on_button = np.array([any({a, b} & {geo.button_geom} and (a + b).count(GRIPPER) for a, b, *_ in pairs)
                          for pairs in contacts])
    # The harness' contacts show the gripper on the cup or on anything else, whatever the touches say.
    strays = {pair[1] for pairs in touches for pair in pairs} - {geo.button_geom}
    for pairs in contacts:
        for a, b, *_ in pairs:
            if a.startswith(GRIPPER) != b.startswith(GRIPPER):
                strays |= {b if a.startswith(GRIPPER) else a} - {geo.button_geom}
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

    # A button never seen at rest before it passed the switch point was not seen being pressed.
    at_rest = np.flatnonzero(button[:made[0]] <= BUTTON_OUT) if len(made) == 1 else ()
    if len(at_rest):
        left_rest = int(at_rest[-1]) + 1
        seen = np.concatenate([[left_rest - 1], left_rest + np.flatnonzero(on_button[left_rest:made[0] + 1])])
        gaps = np.diff(t[seen])
        ok["pressed"] = bool(on_button[made[0]] and gaps.max() <= TOUCH_GAP + ROUND_S)
        detail["touch_gap_max_s"] = float(gaps.max()) if len(gaps) else None

    push = float(load[:, 3].max())
    detail["push_max_n"] = push
    rated = np.abs(load[:, 1:4]).max() <= RATED_FORCE and np.all(np.abs(load[:, 4:7]).max(axis=0) <= RATED_MOMENT)
    ok["force"] = bool(FORCE_MIN <= push <= FORCE_MAX and rated)

    last_touch = int(np.flatnonzero(on_button)[-1]) if on_button.any() else 0
    out_by = int(np.searchsorted(t, t[last_touch] + RETURN_S - ROUND_S))
    # A button that never moved has not returned from anything.
    ok["returned"] = bool(len(made) and made[-1] < out_by < n and np.all(button[out_by:] <= BUTTON_OUT))

    opened = np.flatnonzero(is_open)
    if len(opened):
        first, last = int(opened[0]), int(opened[-1])
        detail["valve_open_s"] = float(t[last] - t[first])
        # Before the valve opens it may be on its way, but only once the button has passed the switch point.
        shut = int(np.searchsorted(t, t[last] + OPEN_S - ROUND_S))
        ok["opened"] = bool(len(made) and is_closed[:made[0] + 1].all() and made[0] < first
                            and t[first] - t[made[0]] <= OPEN_S and is_open[first:last + 1].all()
                            and abs(t[last] - t[first] - geo.dose_s) <= DOSE_TOL
                            and shut < n and is_closed[shut:].all())
        detail["open_delay_s"] = float(t[first] - t[made[0]]) if len(made) else None

    held = min(int(_inside(cup[i], shots[i], geo).sum()) for i in range(hold, n))
    detail["in_cup"], detail["shots"] = held, shots.shape[1]
    early = np.any(shots[:int(opened[0]) + 1, :, 2] < geo.spout_z) if len(opened) else True
    ok["filled"] = bool(held >= FILL_MIN * shots.shape[1] and not early)

    detail["cup_moved_mm"], detail["cup_tilt_deg"] = 1e3 * float(from_start.max()), float(np.degrees(tilt.max()))
    spun = float(_angle(cup[:, 4:8], cup[:1, 4:8]).max())
    detail["cup_turn_deg"] = float(np.degrees(spun))
    ok["cup_still"] = bool(from_start.max() <= CUP_MOVE and moved.max() <= PLACE_TOL + CUP_MOVE
                           and tilt.max() <= CUP_TILT and spun <= CUP_TURN)

    detail["touched"] = sorted(strays)
    ok["only_button"] = not strays

    rest = pinch[hold:]
    drift = float(np.linalg.norm(rest[:, 1:4] - rest[0, 1:4], axis=1).max())
    turn = float(_angle(rest[:, 4:8], rest[:1, 4:8]).max())
    detail["clearance_mm"], detail["hold_drift_mm"] = 1e3 * clearance, 1e3 * drift
    ok["ended"] = bool(drift <= STILL_MOVE and turn <= STILL_TURN and not touching[hold:].any() and clearance >= CLEAR)

    failed = [s for s in STAGES if not ok[s]]
    return Verdict("FAIL" if failed else "PASS", failed, detail)
