# SPDX-License-Identifier: Apache-2.0
"""Judge of standing a paper straw in a glass of ice, from recorded simulator state and contacts only.

Every record has one row per physics step, on one clock that starts at zero and has no gap.
The contact lists carry no time of their own, so they are matched to the clock by their length alone.
The inputs are the (t, x, y, z, qw, qx, qy, qz) samples of the straw, the glass and each ice cube, the contact pairs,
the gripper load and the pinch-site pose of each sample, and the fixed geometry of the scene.
Nothing about the arm's commands or the script is read, so a verdict cannot come from what the controller meant to do.

The straw's frame has its origin in its middle and z along it, toward the end that is up at the end of the run.
The glass's frame has its origin at the centre of the outside of its base and z up.
The straw is in the glass while its lower end is above the inside floor, below the rim and within the walls, and it
comes out through the opening: where its axis meets the rim's plane it is within the walls too.
The straw's own thickness counts, and it may be SINK into the floor or a wall, as the soft contact lets it.

Checks; PASS needs every one:
- started: at the first sample the straw lies flat on the napkin at its place and in its direction, the glass stands
  upright on its place with every cube in it, and the gripper touches nothing;
- held: whenever the straw is off the napkin and not in the glass both fingers touch it with some force, but for LAPSE_S
  in all, and as long as the gripper does not touch it and it is not in the glass, at any time of the run, it neither
  moves more than LOOSE_MOVE nor turns more than LOOSE_TURN;
- stays_in: from the first sample the straw is in the glass it is in it at every sample;
- stands: through the final hold the straw's lower end is at most DEEP above the inside floor, its upper end is at least
  SHOWS above the rim, and it leans no more than LEAN;
- glass_still: in every sample the glass is upright and within REST_TOL of what it stands on, and between any two
  samples it neither slid more than GLASS_SLIDE nor turned more than GLASS_TILT about any axis;
- ice_stayed: in every sample every corner of every cube is in the glass, at most SINK into the floor or the wall and
  not above the rim;
- only_the_straw: the gripper touched nothing but the straw, the straw nothing but the gripper, the napkin, the glass
  and the ice, the glass nothing but the straw, the ice and what it stands on, and the ice nothing but itself, the straw
  and the glass;
- outside_the_glass: in no sample does the box that holds the pads at any opening reach over the glass with a corner of
  it below the rim;
- arm_free: the links of the arm touched nothing;
- let_go: through the final hold no part of the gripper touches the straw;
- clear: through the final hold the pinch point is CLEAR away from the straw and the glass, and the hand is still, in
  place and in turn;
- at_rest: over the last REST_S, the sample exactly that long before the end included, the straw, the glass and every
  cube neither move more than REST_MOVE nor turn more than REST_TURN about any axis;
- within_rating: in every sample the gripper's load stays inside what the 2F-85 is rated for.
INCONCLUSIVE means the records cannot be judged: missing, malformed, not finite, uneven, of different lengths, on
different clocks, under other names, or not as long as the run was planned to be.
They cannot be judged either when they contradict each other: at any sample, two cubes in the same place, a hand that
touches the straw from elsewhere, that carries it without any load but for the moment of letting go, or that has a load
while it touches nothing; and over the carry, a load that is on average more than 1 percent less than the straw weighs.
"""
import itertools
import numbers
from dataclasses import dataclass, field

import numpy as np

HOLD_S = 2.0
LAPSE_S = 0.02  # s the fingers may leave the straw while only they can hold it.
OFF_NAPKIN, OFF_PLACE = 0.005, 0.02  # m up, and m sideways unless it touches the napkin, at which it is off the napkin.
LOOSE_MOVE, LOOSE_TURN = 0.003, np.radians(3.0)
START_TOL = 0.005  # m, how far from their places the straw and the glass may start.
FLAT, UPRIGHT = np.radians(3.0), np.radians(3.0)
REST_TOL = 0.002  # m, how far from what it stands on a body may be and still stand on it.
SINK = 0.002  # m
DEEP, SHOWS, LEAN = 0.010, 0.030, np.radians(30.0)
GLASS_SLIDE, GLASS_TILT = 0.003, np.radians(2.0)
REST_S, REST_MOVE, REST_TURN = 1.0, 0.001, np.radians(1.0)
CLEAR = 0.08  # m from the pinch point to the straw's and the glass's axes.
PINCH_DRIFT, PINCH_TURN = 0.002, np.radians(1.0)
PINCH_NEAR = 0.03  # m from the pinch point to the straw while both fingers touch it: the pads end 18 mm beyond it.
HAND_REACH = 0.20  # m from the pinch point to the straw while any part of the gripper touches it.
# The box that holds the pads at any opening, in the pinch frame, as a grid of points that includes its corners.
# The pads are 22 mm wide, end 18 mm beyond the pinch point and are up to 85 mm apart.
# No point of the box is farther than PAD_GRID from the nearest of these points.
PADS = np.array([(x, y, z) for x in (-0.011, 0.011) for y in (-0.050, -0.025, 0.0, 0.025, 0.050)
                 for z in (-0.020, 0.0, 0.018)])
PAD_GRID = 0.020  # m
# The 2F-85's limits on an external load: N along each axis and N m about its own x, y and z axes.
RATED_FORCE, RATED_MOMENT = 50.0, (5.0, 5.0, 3.0)
GRIPPER, STRAW, GLASS, ICE, NAPKIN = "gripper/", "straw", "glass_", "ice_", "napkin"
FINGERS = (GRIPPER + "left_", GRIPPER + "right_")

CHECKS = ("started", "held", "stays_in", "stands", "glass_still", "ice_stayed", "only_the_straw", "outside_the_glass",
          "arm_free", "let_go", "clear", "at_rest", "within_rating")


@dataclass(frozen=True)
class Geometry:
    glass_r_base: float  # The glass's inner radius at the height of its base.
    glass_r_out: float  # Its outer radius at the rim.
    glass_lean: float  # How much wider the glass gets per m of height.
    glass_floor: float  # The inside floor's height in the glass's frame.
    glass_rim: float
    place: tuple  # (x, y, z) where the middle of the glass's base stands.
    glass_on: str  # The name of the geom the glass stands on.
    straw_at: tuple  # (x, y, z) of the middle of the straw on the napkin.
    straw_dir: tuple  # The unit vector along it there, toward the end that is up at the end of the run.
    straw_len: float
    straw_r: float
    straw_weight: float  # N
    cubes: tuple  # The names of the ice cubes.
    cube_half: tuple  # Their half sizes, in their own frames.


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


def _tilts(mats):
    return np.arccos(np.clip(mats[:, 2, 2], -1.0, 1.0))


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


def _last(n, seconds, dt):
    """The last of n samples, from the one exactly seconds before the end on, or from the one just before that.

    It is counted on the grid of samples, because the recorded times may each be a little off it.
    """
    return slice(n - 1 - int(np.ceil(seconds / dt - 1e-6)), None)


def _runs(flags):
    """(first, last + 1) of every run of True."""
    edges = np.flatnonzero(np.diff(np.concatenate([[0], flags.astype(int), [0]])))
    return list(zip(edges[::2], edges[1::2]))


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


def _axis_distance(points, stream, mats):
    """Per sample, m from the point to the body's own z axis, taken as endless.

    It is never more than the distance to the body itself, so a hand has to keep at least that far away.
    """
    return np.linalg.norm(np.cross(points[:, 1:4] - stream[:, 1:4], mats[:, :, 2]), axis=1)


def _into(mats, stream, points):
    """The (n, 3) points in the frame of a body."""
    return np.einsum("nji,nj->ni", mats, points - stream[:, 1:4])


def _pair_kind(a, b, geo):
    """(gripper touches something, it touches the straw, with which finger, straw on napkin, what it may not touch)."""
    gripper_on, held, finger, foreign = False, False, None, []
    for one, other in ((a, b), (b, a)):
        if one.startswith(GRIPPER) and not other.startswith(GRIPPER):
            gripper_on = True
            if other == STRAW:
                held, finger = True, next((f for f in FINGERS if one.startswith(f)), None)
            else:
                foreign.append((one, other))
        if one == STRAW and other != NAPKIN and not other.startswith((GRIPPER, GLASS, ICE)):
            foreign.append((one, other))
        if one.startswith(GLASS) and other not in (STRAW, geo.glass_on) and not other.startswith(ICE):
            foreign.append((one, other))
        if one.startswith(ICE) and other != STRAW and not other.startswith((GLASS, ICE)):
            foreign.append((one, other))
    return gripper_on, held, finger, {a, b} == {STRAW, NAPKIN}, foreign


def _touches(contacts, geo):
    """What touched something it may not, and four flags per sample.

    They say whether the gripper touched anything, whether it touched the straw, whether both fingers did, and whether
    the straw touched the napkin.
    """
    gripper_on, held, both, lying = (np.zeros(len(contacts), dtype=bool) for _ in range(4))
    foreign, kinds = set(), {}  # The same few pairs of names come back in every sample.
    for i, pairs in enumerate(contacts):
        fingers = set()
        for a, b in {(pair[0], pair[1]) for pair in pairs}:
            if (a, b) not in kinds:
                kinds[a, b] = _pair_kind(a, b, geo)
                foreign.update(kinds[a, b][4])
            touches, holds, finger, lies, _ = kinds[a, b]
            gripper_on[i] |= touches
            held[i] |= holds
            lying[i] |= lies
            fingers.add(finger)
        both[i] = fingers.issuperset(FINGERS)
    return gripper_on, held, both, lying, foreign


def _contradiction(straw, sm, cubes, pinch, load, gripper_on, held, both, carried, geo, dt):
    """What in the records cannot be true at once, or None."""
    for i in range(len(cubes)):
        for j in range(i):
            # Two cubes cannot be closer than twice their smallest half size; a tenth is left for the soft contact.
            if np.linalg.norm(cubes[i][:, 1:4] - cubes[j][:, 1:4], axis=1).min() < 1.8 * min(geo.cube_half):
                return "two cubes are in the same place"
    local = _into(sm, straw, pinch[:, 1:4])
    past = np.maximum(np.abs(local[:, 2]) - geo.straw_len / 2, 0.0)
    away = np.linalg.norm(np.column_stack([local[:, :2], past]), axis=1)
    if (both & (away > PINCH_NEAR)).any() or (held & (away > HAND_REACH)).any():
        return "the hand is not where it touches the straw"
    # The load of a sample is solved from the contacts the step before it began with, which are the last sample's.
    # The first sample has no step before it, so nothing explains a load there.
    if load[0, 1:].any() or (load[1:, 1:].any(axis=1) & ~gripper_on[:-1]).any():
        return "the hand has a load and touches nothing"
    if (carried & both).any():
        # Pads that open still touch the straw for a sample or two after their force is gone.
        # The first sample of a touch has no load either, because its step began without one.
        # Any other sample without a load is one the straw cannot have been carried in.
        began_touching = np.r_[False, gripper_on[:-1]]
        for a, b in _runs(carried & both & began_touching & ~load[:, 1:4].any(axis=1)):
            if (b - a) * dt > LAPSE_S or b == len(both) or both[b]:
                return "the hand carries the straw without any load"
        force = np.linalg.norm(load[carried & both, 1:4], axis=1)
        # Over the carry the mean is the weight but for the speed the straw gains or loses, which was 0.3 percent here.
        if force.mean() < 0.99 * geo.straw_weight:
            return "the load is less than the straw weighs"
    return None


def judge(streams, contacts, arm, load, pinch, geo, dt, seconds):
    """The verdict; streams maps "straw", "glass" and the cubes to pose streams, load is (t, force, moment).

    contacts and arm hold, for each sample, the geom name pairs of the contacts of the gripper, the straw, the glass and
    the ice, and of the arm's links; a sample without any is an empty list.
    seconds is how long the whole run was planned to last.
    """
    names = ("straw", "glass", *geo.cubes)
    if not isinstance(streams, dict) or set(streams) != set(names):
        return Verdict("INCONCLUSIVE", detail={"reason": "a stream is missing or under another name"})
    straw = _numbers(streams["straw"], (None, 8))
    n = 0 if straw is None else len(straw)
    glass, *cubes = (_numbers(streams[k], (n, 8)) for k in names[1:])
    load, pinch = _numbers(load, (n, 7)), _numbers(pinch, (n, 8))
    contacts, arm = _pairs(contacts, n), _pairs(arm, n)
    dt, seconds = _positive(dt), _positive(seconds)
    if n < 2 or any(s is None for s in (glass, *cubes, load, pinch, contacts, arm)):
        return Verdict("INCONCLUSIVE", detail={"reason": "a record is malformed or not finite"})
    t = straw[:, 0]
    poses = [straw, glass, pinch, *cubes]
    if (not (1e-5 <= dt <= 0.02 and np.isfinite(seconds)) or not abs((n - 1) * dt - seconds) < dt / 2
            # Every sample is held to its own place on the clock, so small errors cannot add up to a short record.
            or not np.allclose(t, np.arange(n) * dt, rtol=0.0, atol=dt * 1e-3)
            or any(not np.array_equal(s[:, 0], t) for s in [load, *poses])
            or any(np.any(np.abs(np.linalg.norm(s[:, 4:8], axis=1) - 1.0) > 1e-3) for s in poses)
            or (n - 1) * dt < HOLD_S + 1.0):
        return Verdict("INCONCLUSIVE", detail={"reason": "uneven, on different clocks, or too short"})

    hold, rest = _last(n, HOLD_S, dt), _last(n, REST_S, dt)
    sm, gm = _mats(straw[:, 4:8]), _mats(glass[:, 4:8])
    s_tilt, g_tilt = _tilts(sm), _tilts(gm)
    gripper_on, held, both, lying, foreign = _touches(contacts, geo)

    def radius(z):
        return geo.glass_r_base + geo.glass_lean * z

    half = geo.straw_len / 2 - geo.straw_r
    low = _into(gm, glass, straw[:, 1:4] - half * sm[:, :, 2])
    high = _into(gm, glass, straw[:, 1:4] + half * sm[:, :, 2])
    # Where the straw's axis meets the rim's plane, or its lower end when it does not reach that far up.
    rise = high[:, 2] - low[:, 2]
    along = np.clip((geo.glass_rim - low[:, 2]) / np.where(rise > 0.0, rise, np.inf), 0.0, 1.0)
    cross = low + along[:, None] * (high - low)
    play = geo.straw_r - SINK
    inside = ((low[:, 2] > geo.glass_floor + play) & (low[:, 2] < geo.glass_rim) & (high[:, 2] > geo.glass_rim)
              & (np.hypot(low[:, 0], low[:, 1]) < radius(low[:, 2]) - play)
              & (np.hypot(cross[:, 0], cross[:, 1]) < radius(geo.glass_rim) - play))
    at = np.array(geo.straw_at)
    off_napkin = (np.abs(straw[:, 3] - at[2]) > OFF_NAPKIN) | (
        ~lying & (np.linalg.norm(straw[:, 1:3] - at[:2], axis=1) > OFF_PLACE))
    carried = off_napkin & ~inside
    wrong = _contradiction(straw, sm, cubes, pinch, load, gripper_on, held, both, carried, geo, dt)
    if wrong:
        return Verdict("INCONCLUSIVE", detail={"reason": wrong})
    # All lapses are added up, because a straw juggled from touch to touch is not held.
    # A sample in which the fingers touch it without any force is a lapse too.
    lapse = float((carried & ~(both & load[:, 1:4].any(axis=1))).sum() * dt)
    # Each stretch without the gripper takes in the sample before it and after it, so no step is left unmeasured.
    loose = [_moved(straw[max(0, a - 1):b + 1]) for a, b in _runs(~held & ~inside)]
    stays = bool(inside.any() and inside[inside.argmax():].all())

    corners = np.array(list(itertools.product((-1.0, 1.0), repeat=3))) * geo.cube_half

    def cube_room(c):
        """Per sample, m from the cube's corners to the walls and the floor, and from the highest one up to the rim.

        The glass is round and widens upward, so a cube whose corners are all in it is in it as a whole.
        """
        at, room, up = _mats(c[:, 4:8]), np.full(n, np.inf), np.full(n, np.inf)
        for corner in corners:
            local = _into(gm, glass, c[:, 1:4] + at @ corner)
            room = np.minimum(room, radius(local[:, 2]) - np.hypot(local[:, 0], local[:, 1]))
            room = np.minimum(room, local[:, 2] - geo.glass_floor)
            up = np.minimum(up, geo.glass_rim - local[:, 2])
        return room, up

    rooms = [cube_room(c) for c in cubes]
    cubes_in = np.all([(room >= -SINK) & (up >= 0.0) for room, up in rooms], axis=0)
    pm = _mats(pinch[:, 4:8])
    pads = np.stack([_into(gm, glass, pinch[:, 1:4] + pm @ point) for point in PADS], 1)
    # Both halves err on the strict side: any point may be near enough, and any corner low enough.
    over = np.hypot(pads[..., 0], pads[..., 1]).min(axis=1) < geo.glass_r_out + PAD_GRID
    pad_room = np.where(over, pads[..., 2].min(axis=1) - geo.glass_rim, np.inf)
    still = [_moved(s[rest]) for s in (straw, glass, *cubes)]
    p_drift, p_turn = _moved(pinch[hold])
    apart = min(float(_axis_distance(pinch[hold], s[hold], m[hold]).min()) for s, m in ((straw, sm), (glass, gm)))
    slide, turn = _spread(glass[:, 1:3]), _moved(glass)[1]
    d = {
        "low_end_over_floor_mm": float(1e3 * (low[hold][:, 2] - geo.glass_floor - geo.straw_r).max()),
        "shows_mm": float(1e3 * (high[hold][:, 2] - geo.glass_rim).min()),
        "lean_deg": float(np.degrees(s_tilt[hold].max())),
        "lapse_s": lapse,
        "loose_move_mm": 1e3 * max((m for m, _ in loose), default=0.0),
        "glass_slide_mm": 1e3 * slide,
        "glass_tilt_deg": float(np.degrees(g_tilt.max())),
        "glass_turn_deg": float(np.degrees(turn)),
        "ice_below_rim_mm": float(1e3 * min(up.min() for _, up in rooms)),
        "ice_in_glass_mm": float(1e3 * min(room.min() for room, _ in rooms)),
        "pads_over_rim_mm": float(1e3 * pad_room.min()),
        "rest_move_mm": 1e3 * max(m for m, _ in still),
        "rest_turn_deg": float(np.degrees(max(a for _, a in still))),
        "gripper_force_n": float(np.abs(load[:, 1:4]).max()),
        "gripper_moment_nm": [float(x) for x in np.abs(load[:, 4:]).max(axis=0)],
        "pinch_clear_mm": 1e3 * apart,
        "foreign_contacts": sorted(foreign)[:6],
        "arm_contacts": sorted({tuple(p[:2]) for pairs in arm for p in pairs})[:3],
    }
    ok = {
        "started": (np.linalg.norm(straw[0, 1:4] - at) <= START_TOL and abs(straw[0, 3] - at[2]) <= REST_TOL
                    and abs(s_tilt[0] - np.pi / 2) <= FLAT
                    and np.arccos(np.clip(sm[0, :, 2] @ np.array(geo.straw_dir), -1.0, 1.0)) <= FLAT
                    and g_tilt[0] <= UPRIGHT and cubes_in[0]
                    and np.linalg.norm(glass[0, 1:3] - np.array(geo.place[:2])) <= START_TOL
                    and abs(glass[0, 3] - geo.place[2]) <= REST_TOL and not gripper_on[0]),
        "held": lapse <= LAPSE_S and carried.any() and all(m <= LOOSE_MOVE and a <= LOOSE_TURN for m, a in loose),
        "stays_in": stays,
        "stands": (inside[hold].all() and 1e-3 * d["low_end_over_floor_mm"] <= DEEP and 1e-3 * d["shows_mm"] >= SHOWS
                   and s_tilt[hold].max() <= LEAN),
        "glass_still": (slide <= GLASS_SLIDE and g_tilt.max() <= GLASS_TILT and turn <= GLASS_TILT
                        and np.abs(glass[:, 3] - geo.place[2]).max() <= REST_TOL),
        "ice_stayed": cubes_in.all(),
        "only_the_straw": not foreign,
        "outside_the_glass": pad_room.min() >= 0.0,
        "arm_free": not any(arm),
        "let_go": not held[hold].any(),
        "clear": apart >= CLEAR and p_drift <= PINCH_DRIFT and p_turn <= PINCH_TURN,
        "at_rest": all(m <= REST_MOVE and a <= REST_TURN for m, a in still),
        "within_rating": (d["gripper_force_n"] <= RATED_FORCE
                          and all(m <= r for m, r in zip(d["gripper_moment_nm"], RATED_MOMENT))),
    }
    failed = [name for name in CHECKS if not ok[name]]
    return Verdict("FAIL" if failed else "PASS", failed, d)
