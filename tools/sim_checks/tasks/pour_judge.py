# SPDX-License-Identifier: Apache-2.0
"""Judge of pouring a drink into a glass of ice, from recorded simulator state and contacts only.

Every record has one row per physics step, on one clock that starts at zero and has no gap.
The contact lists carry no time of their own, so they are matched to the clock by their length alone.
The inputs are the (t, x, y, z, qw, qx, qy, qz) samples of the vessel, the glass and each ice cube, the positions of
the liquid particles, the contact pairs, the gripper load and the pinch-site pose of each sample, and the fixed
geometry of the scene.
Nothing about the arm's commands or the script is read, so a verdict cannot come from what the controller meant to do.

The frames of the vessel and the glass have their origin at the centre of the outside of the base and z up.
A point is in one of them when, in its frame, it is above the inside floor, below the rim and inside the inner radius.
The vessel is over the glass while all of its mouth is above the glass's rim, by no more than a level vessel needs to
clear it, and the two openings overlap seen from above.
Each opening is taken as it lies, so the mouth of a vessel on its side is a line from above and not a circle.
A particle is spilled once it is outside both and below the glass's rim, or outside both when the run ends.
The stream falls from above the rim, so a particle on its way into the glass is never counted.

Checks; PASS needs every one:
- started: at the first sample the vessel stands upright on its spot with all the liquid in it, the glass stands
  upright on its place with all its contents in it, and the gripper touches nothing;
- carried: while the vessel is not over the glass it stays within CARRY_TILT of upright and nothing leaves it, and what
  leaves it does so between two samples at which it is over the glass;
- held: whenever the vessel is off what it stands on, above it, below it or beside it, both fingers touch it, but for
  LAPSE_S in all, and as long as the gripper does not touch it, at any time of the run, it neither moves more than
  LOOSE_MOVE nor turns more than LOOSE_TURN;
- poured: through the final hold at least POUR_MIN of the planned liquid is in the glass;
- aimed: through the final hold at least POUR_MIN of the liquid that ever left the vessel is in the glass;
- spill_within_limit: over the whole run at most SPILL_MAX of the planned liquid was spilled;
- glass_still: in every sample the glass is upright and within REST_TOL of what it stands on, and between any two
  samples it neither slid more than GLASS_SLIDE nor turned more than GLASS_TILT about any axis;
- contents_stayed: in every sample every ice cube, and any drink poured earlier, is in the glass, no corner of a cube
  is above the rim, and every particle that is poured stays in the glass from the first sample it is in it;
- returned: through the final hold the vessel is upright at rest on its spot;
- only_the_vessel: the gripper touched nothing but the vessel, the vessel nothing but the gripper, the liquid and
  what it stands on, and the glass nothing but its contents, the liquid and what it stands on;
- arm_free: the links of the arm touched nothing;
- let_go: through the final hold no part of the gripper touches any part of the vessel;
- clear: through the final hold the pinch point is CLEAR away from the vessel and the glass, and the hand is
  still, in place and in turn;
- at_rest: over the last REST_S, the sample exactly that long before the end included, the vessel, the glass and every
  cube neither move more than REST_MOVE nor turn more than REST_TURN about any axis;
- within_rating: in every sample the gripper's load stays inside what the 2F-85 is rated for.
INCONCLUSIVE means the records cannot be judged: missing, malformed, not finite, uneven, of different lengths, on
different clocks, without a cube or a particle that should be there, or not as long as the run was planned to be.
They cannot be judged either when they contradict each other, as a record of one thing under the name of another does:
at any sample, two cubes or two particles in the same place, a hand that touches the vessel from elsewhere, that carries
it without any load or that has a load while it touches nothing; and over the carry, a load that is on average less than
the weight of the empty vessel.
"""
import numbers
from dataclasses import dataclass, field

import numpy as np

HOLD_S = 2.0
POUR_MIN = 0.95
SPILL_MAX = 0.02  # Of the planned liquid.
OFF_COUNTER, LAPSE_S = 0.005, 0.02  # m from which the vessel is off the counter, and s a finger may leave it then.
OFF_SPOT = 0.02  # m from its spot at which the vessel is off the counter too, unless it touches what it stands on.
# While both fingers touch the vessel the pinch point, the middle of the 22 mm wide and 37 mm long pads, is at most
# PINCH_NEAR from the vessel's axis and at most PINCH_PAST below its base or above its rim.
PINCH_NEAR, PINCH_PAST = 0.05, 0.011  # m
HAND_REACH = 0.20  # m from the pinch point to the middle of the vessel while any part of the gripper touches it.
OVER_ROOM = 0.04  # m: the mouth may be as far above the glass's rim as the vessel is high, and this much more.
LOOSE_MOVE, LOOSE_TURN = 0.003, np.radians(3.0)  # How far the vessel may move and turn while the gripper is off it.
CARRY_TILT = np.radians(12.0)
UPRIGHT = np.radians(3.0)
START_TOL = 0.005  # m, how far from its spot the vessel and from its place the glass may start.
RETURN_TOL = 0.010  # m, how far from its spot the vessel may end.
REST_TOL = 0.002  # m, how far from the counter a base may be and still stand on it.
GLASS_SLIDE = 0.003  # m
GLASS_TILT = np.radians(2.0)
DRIFT = 0.001  # m the vessel may move through the hold.
TURN = np.radians(1.0)  # How far the vessel may turn through the hold.
REST_S = 1.0
REST_MOVE = 0.001  # m
REST_TURN = np.radians(1.0)
CLEAR = 0.08  # m from the pinch point to the vessel's and the glass's axes.
PINCH_DRIFT, PINCH_TURN = 0.002, np.radians(1.0)  # How far the hand may move and turn through the hold.
# The 2F-85's limits on an external load: N along each axis and N m about its own x, y and z axes.
RATED_FORCE, RATED_MOMENT = 50.0, (5.0, 5.0, 3.0)
BATCH = 1000  # Samples.
GRIPPER, VESSEL, GLASS, ICE, LIQUID = "gripper/", "vessel_", "glass_", "ice_", "liquid_"
FINGERS = (GRIPPER + "left_", GRIPPER + "right_")

CHECKS = ("started", "carried", "held", "poured", "aimed", "spill_within_limit", "glass_still", "contents_stayed",
          "returned", "only_the_vessel", "arm_free", "let_go", "clear", "at_rest", "within_rating")


@dataclass(frozen=True)
class Hollow:
    """A tapered round container, in its own frame."""
    r_floor: float  # The inner radius at the inside floor.
    r_rim: float  # The inner radius at the rim.
    floor: float  # The inside floor's height.
    rim: float  # The rim's height.


@dataclass(frozen=True)
class Geometry:
    vessel: Hollow
    glass: Hollow
    spot: tuple  # (x, y, z) where the middle of the vessel's base starts and has to end.
    place: tuple  # (x, y, z) where the middle of the glass's base stands.
    spot_on: str  # The name of the geom the vessel stands on.
    glass_on: str  # The name of the geom the glass stands on.
    planned: int  # How many of the particles, the first ones, are the liquid to pour; the rest start in the glass.
    particles: int  # How many particles there are in all.
    cubes: tuple  # The names of the ice cubes.
    cube_half: tuple  # Their half sizes, in their own frames.
    vessel_weight: float  # N, of the empty vessel.


@dataclass
class Verdict:
    verdict: str
    failed: list = field(default_factory=list)
    detail: dict = field(default_factory=dict)


def _mats(q):
    """(n, 4) quaternions to (n, 3, 3) matrices."""
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], 1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], 1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)], 1)


def _batches(n):
    """Slices that cover n samples, so that no step needs all particles of a run in memory several times over."""
    return [slice(k, k + BATCH) for k in range(0, n, BATCH)]


def _tilts(mats):
    return np.arccos(np.clip(mats[:, 2, 2], -1.0, 1.0))


def _locals(stream, mats, points):
    """Batch by batch, the slice and the (batch, p, 3) points in the body's own frame."""
    for part in _batches(len(stream)):
        yield part, np.einsum("nji,npj->npi", mats[part], points[part] - stream[part, None, 1:4])


def _inside(stream, mats, points, hollow):
    """(n, p) booleans: which of the (n, p, 3) points are in the container at each sample."""
    found = np.zeros(points.shape[:2], dtype=bool)
    for part, local in _locals(stream, mats, points):
        z = local[..., 2]
        s = (z - hollow.floor) / (hollow.rim - hollow.floor)
        r = hollow.r_floor + s * (hollow.r_rim - hollow.r_floor)
        found[part] = (np.hypot(local[..., 0], local[..., 1]) < r) & (z > hollow.floor) & (z < hollow.rim)
    return found


def _over_floor(stream, mats, points, hollow):
    """m from the inside floor up to the lowest point within the walls, over all samples; below zero is in the floor."""
    lowest = np.inf
    for _, local in _locals(stream, mats, points):
        up = local[..., 2] - hollow.floor
        low = (np.hypot(local[..., 0], local[..., 1]) < hollow.r_floor) & (np.abs(up) < 0.02)
        lowest = min(lowest, float(up[low].min(initial=np.inf)))
    return lowest


def _numbers(a, shape):
    """a as a finite float array of shape, or None; None in shape matches any length.

    Only an array of real numbers is taken, because a conversion would hide a flag, a text or an imaginary part.
    """
    if not isinstance(a, np.ndarray):
        return None
    fits = a.ndim == len(shape) and all(want in (None, got) for want, got in zip(shape, a.shape))
    if a.dtype.kind not in "fiu" or not fits:
        return None
    a = a.astype(float)
    return a if np.all(np.isfinite(a)) else None


def _positive(x):
    """x as a finite float above zero, or nan for anything else, a flag and a text included."""
    if isinstance(x, (bool, np.bool_)) or not isinstance(x, numbers.Real):
        return np.nan
    try:
        x = float(x)
    except OverflowError:
        return np.nan
    return x if np.isfinite(x) and x > 0 else np.nan


def _overlap(at, mats, r, other_at, other_mats, other_r):
    """Per sample, whether two discs about their own z axes overlap seen from above.

    Seen from above each disc is an ellipse, which is flat when the disc stands on edge.
    Two such shapes are apart when along some horizontal direction the gap between their middles exceeds both reaches.
    Between two of the directions tried that excess changes by at most slack, so shapes that overlap by less than it
    are taken as apart, and shapes that are apart never as overlapping.
    """
    step = np.pi / 360
    a = step * np.arange(360)
    ways = np.stack([np.cos(a), np.sin(a)])
    found = np.zeros(len(at), dtype=bool)
    for part in _batches(len(at)):
        gap = np.abs((at - other_at)[part, :2] @ ways)
        for m, radius in ((mats[part], r), (other_mats[part], other_r)):
            gap -= radius * np.hypot(m[:, :2, 0] @ ways, m[:, :2, 1] @ ways)
        # Turned by an angle, a direction changes the distance along it and each reach by at most their size times it.
        slack = (np.linalg.norm((at - other_at)[part, :2], axis=1) + r + other_r) * step / 2
        found[part] = gap.max(axis=1) < -slack
    return found


def _axis_distance(points, stream, mats):
    """Per sample, m from the point to the body's own z axis, taken as endless.

    It is never more than the distance to the body's real axis, so a hand has to keep at least that far away.
    """
    return np.linalg.norm(np.cross(points[:, 1:4] - stream[:, 1:4], mats[:, :, 2]), axis=1)


def _coincide(points):
    """Whether at any of the samples two of the (n, p, 3) points are at exactly the same place."""
    for part in _batches(len(points)):
        # Equal points have equal sums, so only the samples with two equal sums need the exact comparison.
        sums = np.sort(points[part] @ np.array([1.0, np.sqrt(2.0), np.pi]), axis=1)
        for row in points[part][(np.diff(sums, axis=1) == 0.0).any(axis=1)]:
            if len(np.unique(row, axis=0)) < len(row):
                return True
    return False


def _contradiction(vessel, vm, cubes, liquid, pinch, load, gripper_on, held, both, off_counter, geo):
    """What in the records cannot be true at once, or None."""
    carried = both & off_counter
    middles = np.stack([c[:, 1:4] for c in cubes], 1)
    for i in range(len(cubes)):
        for j in range(i):
            # Two cubes cannot be closer than twice their smallest half size; a tenth is left for the soft contact.
            if np.linalg.norm(middles[:, i] - middles[:, j], axis=1).min() < 1.8 * min(geo.cube_half):
                return "two cubes are in the same place"
    if _coincide(liquid):
        return "two particles are in the same place"
    local = np.einsum("nji,nj->ni", vm, pinch[:, 1:4] - vessel[:, 1:4])
    beside = np.hypot(local[:, 0], local[:, 1]) > PINCH_NEAR
    beyond = np.abs(local[:, 2] - geo.vessel.rim / 2) > geo.vessel.rim / 2 + PINCH_PAST
    far = np.linalg.norm(local - np.array([0.0, 0.0, geo.vessel.rim / 2]), axis=1) > HAND_REACH
    if (both & (beside | beyond)).any() or (held & far).any():
        return "the hand is not where it touches the vessel"
    # The load of a sample is that of the step before it, so a contact at either end of the step explains it.
    # The first sample has no step before it, so nothing explains a load there.
    if load[0, 1:].any() or (load[1:, 1:].any(axis=1) & ~gripper_on[1:] & ~gripper_on[:-1]).any():
        return "the hand has a load and touches nothing"
    if carried.any():
        force = np.linalg.norm(load[carried, 1:4], axis=1)
        if force.min() == 0.0:
            return "the hand carries the vessel without any load"
        if force.mean() < geo.vessel_weight:
            return "the load is less than the vessel weighs"
    return None


def _pairs(samples, n):
    """samples as n lists of geom name pairs, or None when one is missing or anything else than that."""
    if not isinstance(samples, (list, tuple)) or len(samples) != n:
        return None
    for pairs in samples:
        if not isinstance(pairs, (list, tuple)):
            return None
        for pair in pairs:
            if not isinstance(pair, (list, tuple)) or len(pair) < 2 or not all(isinstance(x, str) for x in pair[:2]):
                return None
    return samples


def _since(t, seconds):
    """The index of the sample exactly seconds before the last one, or of the one just before that."""
    return int(np.searchsorted(t, t[-1] - seconds + 1e-6, side="right")) - 1


def _spread(points):
    """A length no two of the points are farther apart than: the diagonal of the box that holds them all.

    It is never less than the largest distance between two points, so it can only make a limit stricter.
    """
    return float(np.linalg.norm(np.ptp(points, axis=0)))


def _moved(stream):
    """(m, rad): how far apart any two poses of a stream are at most, in place and about any axis.

    The turns are taken as rotation vectors from the first pose.
    Two rotations are never farther apart than their rotation vectors are, so this bound is on the strict side too.
    """
    q = stream[:, 4:8] / np.linalg.norm(stream[:, 4:8], axis=1, keepdims=True)
    w0, v0 = q[0, 0], q[0, 1:]
    w = q[:, 0] * w0 + q[:, 1:] @ v0
    v = w0 * q[:, 1:] - q[:, :1] * v0 - np.cross(v0, q[:, 1:])
    v = np.where(w[:, None] < 0.0, -v, v)
    sine = np.linalg.norm(v, axis=1)
    turn = 2 * np.arctan2(sine, np.abs(w))
    scale = np.divide(turn, sine, out=np.full_like(sine, 2.0), where=sine > 1e-12)
    return _spread(stream[:, 1:4]), _spread(v * scale[:, None])


def _runs(flags):
    """(first, last + 1) of every run of True."""
    edges = np.flatnonzero(np.diff(np.concatenate([[0], flags.astype(int), [0]])))
    return list(zip(edges[::2], edges[1::2]))


def _touches(contacts, glass_contacts, geo):
    """What touched something it may not, and four flags per sample.

    They say whether the gripper touched anything, whether it touched the vessel, whether both fingers did, and whether
    the vessel touched what it stands on.
    """
    gripper_on, held, both, standing = (np.zeros(len(contacts), dtype=bool) for _ in range(4))
    foreign = set()
    for i, pairs in enumerate(contacts):
        fingers = set()
        for pair in (*pairs, *glass_contacts[i]):
            a, b = pair[0], pair[1]
            standing[i] |= geo.spot_on in (a, b) and (a.startswith(VESSEL) or b.startswith(VESSEL))
            for one, other in ((a, b), (b, a)):
                if one.startswith(GRIPPER) and not other.startswith(GRIPPER):
                    gripper_on[i] = True
                    if other.startswith(VESSEL):
                        held[i] = True
                        fingers.add(next((f for f in FINGERS if one.startswith(f)), None))
                    else:
                        foreign.add((one, other))
                if one.startswith(GLASS) and not other.startswith((ICE, LIQUID)) and other != geo.glass_on:
                    foreign.add((one, other))
                if one.startswith(VESSEL) and not other.startswith((GRIPPER, LIQUID)) and other != geo.spot_on:
                    foreign.add((one, other))
        both[i] = fingers.issuperset(FINGERS)
    return gripper_on, held, both, standing, foreign


def judge(vessel, glass, ice, liquid, liquid_t, contacts, glass_contacts, load, pinch, arm, geo, dt, seconds):
    """The verdict; ice is {name: stream}, liquid (n, particles, 3) and load (t, force, moment) in the pinch frame.

    contacts, glass_contacts and arm hold, for each sample, the geom name pairs of the contacts of the gripper and the
    vessel, of the glass, and of the arm's links; a sample without any is an empty list.
    seconds is how long the whole run was planned to last.
    """
    vessel = _numbers(vessel, (None, 8))
    n = 0 if vessel is None else len(vessel)
    others = {"glass": _numbers(glass, (n, 8)), "load": _numbers(load, (n, 7)), "pinch": _numbers(pinch, (n, 8))}
    named = isinstance(ice, dict) and set(ice) == set(geo.cubes)
    cubes = [_numbers(ice[k], (n, 8)) for k in geo.cubes] if named else [None]
    liquid = _numbers(liquid, (n, geo.particles, 3))
    liquid_t = _numbers(liquid_t, (n,))
    contacts, glass_contacts, arm = (_pairs(x, n) for x in (contacts, glass_contacts, arm))
    dt, seconds = _positive(dt), _positive(seconds)
    if n < 2 or any(s is None for s in [contacts, glass_contacts, arm, liquid, liquid_t, *others.values(), *cubes]):
        return Verdict("INCONCLUSIVE", detail={"reason": "a stream is malformed or not finite"})
    glass, load, pinch = others["glass"], others["load"], others["pinch"]
    t = vessel[:, 0]
    poses = [vessel, glass, pinch, *cubes]
    if (not (1e-5 <= dt <= 0.02 and np.isfinite(seconds)) or not abs((n - 1) * dt - seconds) < dt / 2
            # Every sample is held to its own place on the clock, so small errors cannot add up to a short record.
            or not np.allclose(t, np.arange(n) * dt, rtol=0.0, atol=dt * 1e-3) or not np.array_equal(liquid_t, t)
            or any(not np.array_equal(s[:, 0], t) for s in [glass, load, pinch, *cubes])
            or any(np.any(np.abs(np.linalg.norm(s[:, 4:8], axis=1) - 1.0) > 1e-3) for s in poses)
            or t[-1] - t[0] < HOLD_S + 1.0):
        return Verdict("INCONCLUSIVE", detail={"reason": "uneven, on different clocks, or too short"})

    hold, rest = slice(_since(t, HOLD_S), None), slice(_since(t, REST_S), None)
    vm, gm = _mats(vessel[:, 4:8]), _mats(glass[:, 4:8])
    v_tilt, g_tilt = _tilts(vm), _tilts(gm)
    planned = liquid[:, :geo.planned]
    in_vessel = _inside(vessel, vm, planned, geo.vessel)
    in_glass = _inside(glass, gm, planned, geo.glass)
    contents = np.concatenate([np.stack([c[:, 1:4] for c in cubes], 1), liquid[:, geo.planned:]], 1)
    contents_in = _inside(glass, gm, contents, geo.glass)
    # How far each cube's highest corner is above its middle, in the glass's frame.
    tops = np.stack([np.abs(np.einsum("nj,njk->nk", gm[:, :, 2], _mats(c[:, 4:8]))) @ geo.cube_half for c in cubes], 1)
    middles = np.einsum("nj,npj->np", gm[:, :, 2], contents[:, :len(cubes)] - glass[:, None, 1:4])
    ice_top = (middles + tops).max(axis=1)
    gripper_on, held, both, standing, foreign = _touches(contacts, glass_contacts, geo)

    def off(stream, at):
        return np.linalg.norm(stream[:, 1:3] - np.array(at[:2]), axis=1)

    off_counter = (np.abs(vessel[:, 3] - geo.spot[2]) > OFF_COUNTER) | (~standing & (off(vessel, geo.spot) > OFF_SPOT))
    wrong = _contradiction(vessel, vm, cubes, liquid, pinch, load, gripper_on, held, both, off_counter, geo)
    if wrong:
        return Verdict("INCONCLUSIVE", detail={"reason": wrong})
    # All lapses are added up, because a vessel juggled from touch to touch is not held.
    lapse = float((off_counter & ~both).sum() * dt)
    # Each stretch without the gripper takes in the sample before it and after it, so no step is left unmeasured.
    loose = [_moved(vessel[max(0, a - 1):b + 1]) for a, b in _runs(~held)]
    still = {name: _moved(s[rest]) for name, s in (("vessel", vessel), ("glass", glass),
                                                   *((f"cube {k}", c) for k, c in enumerate(cubes)))}

    mouth = vessel[:, 1:4] + vm[:, :, 2] * geo.vessel.rim
    opening = glass[:, 1:4] + gm[:, :, 2] * geo.glass.rim
    lowest = mouth[:, 2] - geo.vessel.r_rim * np.sin(v_tilt)
    highest = opening[:, 2] + geo.glass.r_rim * np.sin(g_tilt)
    near = lowest - highest < geo.vessel.rim + OVER_ROOM
    over = (lowest > highest) & near & _overlap(mouth, vm, geo.vessel.r_rim, opening, gm, geo.glass.r_rim)
    left = in_vessel[:-1] & ~in_vessel[1:]  # Particles that leave the vessel in the step that ends at each sample.
    lost = int(left[~(over[:-1] & over[1:])].any(axis=0).sum())
    outside = ~in_vessel & ~in_glass
    # A particle beside the glass has missed it once it is under the plane of the rim, which tilts with the glass.
    under_rim = np.zeros_like(outside)
    for part, local in _locals(glass, gm, planned):
        under_rim[part] = local[..., 2] < geo.glass.rim
    spilled = (outside & under_rim).any(axis=0) | outside[-1]
    gone = left.any(axis=0)
    back_out = (in_glass[:-1] & ~in_glass[1:]).any(axis=0)  # Particles that were in the glass and left it again.
    kept = in_glass[hold].all(axis=0)

    v_hold, p_hold = vessel[hold], pinch[hold]
    (v_drift, v_turn), (p_drift, p_turn) = _moved(v_hold), _moved(p_hold)
    spread = {  # m from the pinch point to each axis, the closest in the hold.
        name: float(_axis_distance(p_hold, s[hold], m[hold]).min())
        for name, s, m in (("vessel", vessel, vm), ("glass", glass, gm))}
    d = {
        "in_glass": int(kept.sum()),
        "left_vessel": int(gone.sum()),
        "planned": geo.planned,
        "spilled": int(spilled.sum()),
        "lost_while_carrying": lost,
        "carry_tilt_deg": float(np.degrees(v_tilt[~over].max(initial=0.0))),
        "lapse_s": lapse,
        "loose_move_mm": 1e3 * max((m for m, _ in loose), default=0.0),
        "loose_turn_deg": float(np.degrees(max((a for _, a in loose), default=0.0))),
        "max_tilt_deg": float(np.degrees(v_tilt.max())),
        "glass_slide_mm": 1e3 * _spread(glass[:, 1:3]),
        "glass_tilt_deg": float(np.degrees(g_tilt.max())),
        "glass_turn_deg": float(np.degrees(_moved(glass)[1])),
        "over_floor_mm": [1e3 * _over_floor(vessel, vm, planned, geo.vessel),
                          1e3 * _over_floor(glass, gm, liquid, geo.glass)],
        "poured_back_out": int(back_out.sum()),
        "contents_out": int((~contents_in).any(axis=0).sum()),
        "ice_below_rim_mm": float(1e3 * (geo.glass.rim - ice_top.max())),
        "rest_move_mm": 1e3 * max(m for m, _ in still.values()),
        "rest_turn_deg": float(np.degrees(max(a for _, a in still.values()))),
        "return_offset_mm": float(1e3 * off(v_hold, geo.spot).max()),
        "return_tilt_deg": float(np.degrees(v_tilt[hold].max())),
        "gripper_force_n": float(np.abs(load[:, 1:4]).max()),
        "gripper_moment_nm": [float(x) for x in np.abs(load[:, 4:]).max(axis=0)],
        "pinch_to_vessel_mm": 1e3 * spread["vessel"],
        "pinch_to_glass_mm": 1e3 * spread["glass"],
        "foreign_contacts": sorted(foreign)[:6],
        "arm_contacts": sorted({tuple(p[:2]) for pairs in arm for p in pairs})[:3],
    }
    ok = {
        "started": (off(vessel[:1], geo.spot)[0] <= START_TOL and off(glass[:1], geo.place)[0] <= START_TOL
                    and v_tilt[0] <= UPRIGHT and g_tilt[0] <= UPRIGHT and abs(vessel[0, 3] - geo.spot[2]) <= REST_TOL
                    and abs(glass[0, 3] - geo.place[2]) <= REST_TOL and in_vessel[0].all() and contents_in[0].all()
                    and ice_top[0] <= geo.glass.rim
                    and not gripper_on[0]),
        "carried": over.any() and lost == 0 and v_tilt[~over].max(initial=0.0) <= CARRY_TILT,
        "held": lapse <= LAPSE_S and all(m <= LOOSE_MOVE and a <= LOOSE_TURN for m, a in loose),
        "poured": kept.sum() >= POUR_MIN * geo.planned,
        "aimed": gone.any() and (kept & gone).sum() >= POUR_MIN * gone.sum(),
        "spill_within_limit": spilled.sum() <= SPILL_MAX * geo.planned,
        "glass_still": (1e-3 * d["glass_slide_mm"] <= GLASS_SLIDE and g_tilt.max() <= GLASS_TILT
                        and _moved(glass)[1] <= GLASS_TILT
                        and np.abs(glass[:, 3] - geo.place[2]).max() <= REST_TOL),
        "contents_stayed": contents_in.all() and ice_top.max() <= geo.glass.rim and not back_out.any(),
        "returned": (off(v_hold, geo.spot).max() <= RETURN_TOL and v_tilt[hold].max() <= UPRIGHT
                     and np.abs(v_hold[:, 3] - geo.spot[2]).max() <= REST_TOL
                     and v_drift <= DRIFT and v_turn <= TURN),
        "only_the_vessel": not foreign,
        "arm_free": not any(arm),
        "let_go": not held[hold].any(),
        "clear": min(spread.values()) >= CLEAR and p_drift <= PINCH_DRIFT and p_turn <= PINCH_TURN,
        "at_rest": all(m <= REST_MOVE and a <= REST_TURN for m, a in still.values()),
        "within_rating": (d["gripper_force_n"] <= RATED_FORCE
                          and all(m <= r for m, r in zip(d["gripper_moment_nm"], RATED_MOMENT))),
    }
    failed = [name for name in CHECKS if not ok[name]]
    return Verdict("FAIL" if failed else "PASS", failed, d)
