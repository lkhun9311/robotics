# SPDX-License-Identifier: Apache-2.0
"""Judges the ice task from recorded poses, contacts and the gripper's load only.

It never sees the controller, so a run passes by what happened to the cubes and the glass.
"""
from dataclasses import dataclass, field

import numpy as np

from . import serve_judge

GRIPPER, GLASS_GEOM, BIN, ICE, BOARD = "gripper/", "glass_", "bin_", "ice_", "serving_board"
SIDES = ("gripper/left_", "gripper/right_")
STILL_S = 1.0  # s at the end over which everything must rest.
STILL_M, STILL_TURN = 0.001, np.radians(1.0)  # How far a body at rest may move, and turn from its last pose.
# s a pad may leave a cube: contact flickers for single steps, and a cube let go falls 2 mm in this time.
LAPSE_S = 0.02
LIFTED, NUDGED = 0.002, 0.010  # m a cube may rise or slide in the bin while the jaws close on it.
GLASS_SHIFT, GLASS_TILT = 0.003, np.radians(2.0)
RATED_FORCE, RATED_MOMENTS = 50.0, (5.0, 5.0, 3.0)  # The 2F-85's rating: N per axis, and N m about x, y and z.


@dataclass(frozen=True)
class Geometry:
    glass: tuple  # (x, y) where the glass must stand.
    glass_base: float  # World height of the glass's base.
    rim_r: float  # Inner radii at the rim and the base, and the glass's height and floor thickness.
    base_r: float
    height: float
    floor: float
    cubes: tuple
    cube_half: tuple  # The half sizes of a cube.


@dataclass
class Verdict:
    outcome: str
    failed: list = field(default_factory=list)
    detail: dict = field(default_factory=dict)


def _matrices(q):
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], 1)


def _inside(cube, glass, geo):
    """Per sample, whether the cube's centre is within the glass's inner cone, in the glass's own frame."""
    local = np.einsum("nji,nj->ni", _matrices(glass[:, 4:8]), cube[:, 1:4] - glass[:, 1:4])
    r = geo.base_r + (geo.rim_r - geo.base_r) * np.clip(local[:, 2] / geo.height, 0, 1)
    return (np.hypot(local[:, 0], local[:, 1]) < r) & (local[:, 2] > geo.floor) & (local[:, 2] < geo.height)


def _top(cube, glass, geo):
    """Per sample, the height of the cube's highest corner above the glass's base, along the glass's axis."""
    up = _matrices(glass[:, 4:8])[:, :, 2]
    centre = np.einsum("ni,ni->n", up, cube[:, 1:4] - glass[:, 1:4])
    return centre + np.abs(np.einsum("ni,nij->nj", up, _matrices(cube[:, 4:8]))) @ np.array(geo.cube_half)


def _longest_gap(flags):
    """The longest run of False, in samples."""
    edges = np.flatnonzero(np.diff(np.concatenate([[1], flags.astype(int), [1]])))
    return int(np.diff(edges)[::2].max()) if len(edges) else 0


def _rest(stream, n):
    """Over the last n samples the body neither moves nor turns."""
    tail = stream[-n:]
    return bool(np.ptp(tail[:, 1:4], axis=0).max() < STILL_M
                and serve_judge._angle(tail[:, 4:8], tail[-1:, 4:8]).max() < STILL_TURN)


def _bottom(cube, glass, geo):
    """Per sample, the height of the cube's lowest corner above the glass's base, along the glass's axis."""
    up = _matrices(glass[:, 4:8])[:, :, 2]
    return 2 * np.einsum("ni,ni->n", up, cube[:, 1:4] - glass[:, 1:4]) - _top(cube, glass, geo)


def _over_mouth(cube, glass, geo):
    """Per sample, whether the cube's centre is within the rim's circle, seen along the glass's axis."""
    local = np.einsum("nji,nj->ni", _matrices(glass[:, 4:8]), cube[:, 1:4] - glass[:, 1:4])
    return np.hypot(local[:, 0], local[:, 1]) < geo.rim_r


def judge(streams, contacts, load, geo, dt, seconds):
    """streams maps the cubes and "glass" to (N, 8) arrays of t and pose.

    seconds is how long the whole run lasts; a record that stops earlier or later is not judged.
    """
    try:
        names = (*geo.cubes, "glass")
        # Every number must be a real one, because a conversion would hide an imaginary part, a flag or a text.
        dt, seconds = (float(serve_judge._real(x)) for x in (dt, seconds))
        s = {k: serve_judge._real(streams[k]) for k in names}
        load = serve_judge._real(load)
        n, still = len(s["glass"]), int(round(STILL_S / dt)) + 1  # Both ends of the interval count.
        contacts = list(contacts)
        good = (n > 2 * still > 0 and n == int(round(seconds / dt)) + 1
                and len(contacts) == n and serve_judge._contacts_ok(contacts) and load.shape == (n, 7)
                and np.all(np.isfinite(load))
                # One clock for every record, without a gap, so that no stretch of the run can be left out.
                and all(a.shape == (n, 8) and np.array_equal(a[:, 0], load[:, 0]) for a in s.values())
                and np.all(np.abs(np.diff(load[:, 0]) - dt) < 1e-3 * dt) and abs(load[0, 0]) < dt / 2
                and abs(load[-1, 0] - seconds) < dt / 2
                and all(np.all(np.isfinite(a)) for a in s.values())
                and all(np.all(np.abs(np.linalg.norm(a[:, 4:8], axis=1) - 1) < 1e-3) for a in s.values()))
    except (KeyError, IndexError, TypeError, ValueError, AttributeError, ZeroDivisionError, OverflowError):
        good = False
    if not good:
        return Verdict("INCONCLUSIVE", detail={"reason": "a stream is missing, uneven, too short or not finite"})

    touched = np.zeros(n, dtype=bool)  # The gripper touches anything but itself.
    stray = set()
    gripped = {k: np.zeros(n, dtype=bool) for k in geo.cubes}  # Both fingers touch the cube.
    for i, pairs in enumerate(contacts):
        fingers = set()
        for a, b, *_ in pairs:
            for p, q in ((a, b), (b, a)):
                if p.startswith(GRIPPER) and not q.startswith(GRIPPER):
                    touched[i] = True
                    if q in gripped:
                        fingers |= {(q, side) for side in SIDES if p.startswith(side)}
                    elif not q.startswith(ICE):
                        stray.add((p, q))
                if p.startswith(ICE) and not q.startswith((ICE, BIN, GRIPPER, GLASS_GEOM)):
                    stray.add((p, q))
                if p.startswith(GLASS_GEOM) and not q.startswith((GLASS_GEOM, ICE, BOARD)):
                    stray.add((p, q))
        for k in gripped:
            gripped[k][i] = sum(name == k for name, _ in fingers) == 2

    glass = s["glass"]
    inside = {k: _inside(s[k], glass, geo) for k in geo.cubes}
    left = {k: np.linalg.norm(s[k][:, 1:4] - s[k][0, 1:4], axis=1) > 0.05 for k in geo.cubes}
    # A cube on its way is one that is off the bin's floor or pushed along it, and not yet in the glass's mouth.
    off = {k: (s[k][:, 3] > s[k][0, 3] + LIFTED) | (np.linalg.norm(s[k][:, 1:3] - s[k][0, 1:3], axis=1) > NUDGED)
           for k in geo.cubes}
    mouth = {k: _over_mouth(s[k], glass, geo) & (_bottom(s[k], glass, geo) < geo.height) for k in geo.cubes}
    lapse = max(_longest_gap(gripped[k] | ~off[k] | mouth[k]) for k in geo.cubes) * dt
    top = max(float(_top(s[k], glass, geo)[-still:].max()) for k in geo.cubes)
    shift = float(np.linalg.norm(glass[:, 1:4] - np.array([*geo.glass, geo.glass_base]), axis=1).max())
    tilt = float(np.arccos(np.clip(_matrices(glass[:, 4:8])[:, 2, 2], -1, 1)).max())
    peak = np.abs(load[:, 1:]).max(axis=0)
    checks = {
        "delivered": all(inside[k][-1] and _rest(s[k], still) for k in geo.cubes) and top < geo.height,
        # Once in the glass a cube stays there.
        "kept": all(inside[k].any() and inside[k][np.argmax(inside[k]):].all() for k in geo.cubes),
        "taken": all(left[k].any() for k in geo.cubes),
        "carried": lapse <= LAPSE_S,
        "let_go": not touched[-still:].any(),
        "glass_still": shift < GLASS_SHIFT and tilt < GLASS_TILT and _rest(glass, still),
        "no_stray_contact": not stray,
        "within_rating": bool(peak[:3].max() <= RATED_FORCE and np.all(peak[3:] <= RATED_MOMENTS)),
    }
    detail = {"in_glass": sum(bool(v[-1]) for v in inside.values()), "glass_shift_mm": shift * 1000,
              "glass_tilt_deg": float(np.degrees(tilt)), "force_n": float(peak[:3].max()),
              "moment_nm": peak[3:].round(2).tolist(), "cube_lapse_s": lapse,
              "top_below_rim_mm": (geo.height - top) * 1000, "stray": sorted(stray)[:6]}
    failed = [k for k, ok in checks.items() if not ok]
    return Verdict("FAIL" if failed else "PASS", failed, detail)
