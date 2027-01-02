# SPDX-License-Identifier: Apache-2.0
"""Serve: the UR5e's stock 2F-85 takes the paper straw off the napkin, stands it in the drink and backs away.

The glass of ice already stands on the serving board in front of the guest.
Only the pads' friction holds the straw, which is a free capsule with the mass and the inertia of a paper tube.

The grasp: the hand comes straight down and closes across the straw near the end that is farther from the robot.
The straw is 6.6 mm thick and lies on the napkin, so the last few millimetres of the pads hold it, just off the paper.
Turning the hand about the jaws' closing axis from pointing down to pointing away from the robot brings that end up.
The straw then hangs down in front of the hand, which stays outside the glass and above its rim.

The expert looks at the ice once before it goes in and picks the straight way down with the most room between the
cubes and the wall, as it would with a camera above the glass.
It lowers the straw along that line, lets it go a little above the bottom, and the straw slides down and leans on the
glass as a real one does.

The liquid is a fixed mass in the glass and nothing else.
It gives the glass its weight, but it does not push on the straw, slow it down or make the ice float.
"""
import functools
import itertools
from dataclasses import dataclass, replace

import numpy as np

from expected import JOINTS

from . import espresso_lock as el
from . import gripper, harness, ice, ik, pour, straw_judge

STRAW, GLASS = "straw", ice.GLASS
# The straw's outside and its mass are the sourced ones; the wall of 0.45 mm is ours and only sets the inertia.
STRAW_R, STRAW_LEN, STRAW_MASS, STRAW_WALL = 0.0033, 0.192, 0.0013, 0.00045
STRAW_FRICTION = [0.3, 0.0005, 0.0001]  # Of paper on glass and on the napkin; ours.
LIQUID_MASS, LIQUID_TOP = 0.176, 0.105  # kg, 140 g of water and 36 g of espresso, and how high it stands in the glass.
BOARD_TOP, NAPKIN_TOP = ice.BOARD_TOP, 0.024
RIM = ice.GLASS_H  # m, in the glass's own frame as every height below.


@dataclass(frozen=True)
class Seed:
    """One layout in the counter plane."""
    straw: tuple = (0.68, 0.36)  # The straw's middle.
    angle_deg: float = 12.0  # Its direction from the x axis.
    glass: tuple = (0.55, 0.24)
    ice: int = 0  # Seeds how the ice fell into the glass.
    turn_deg: float = -30.0  # The heading of the hand at the glass from the glass's bearing.
    cafe: bool = False  # True puts the furniture of the rendered café around the robot.


SEEDS = (Seed(),
         Seed(straw=(0.66, 0.40), angle_deg=25.0, glass=(0.53, 0.26), ice=1),
         Seed(straw=(0.70, 0.33), angle_deg=3.0, glass=(0.56, 0.21), ice=2))
# In the café the hand stands the straw in from behind the glass as the guest sees it, which also takes the wrist past
# the pitcher with room to spare.
CAFE = Seed(straw=(0.711, 0.363), angle_deg=12.0, glass=(0.562, 0.238), turn_deg=-50.0, cafe=True)


def unit(a):
    return np.array([np.cos(a), np.sin(a), 0.0])


def far_end(seed):
    """The unit vector along the straw toward the end that is farther from the robot."""
    u = unit(np.radians(seed.angle_deg))
    return u if u[:2] @ np.array(seed.straw) > 0 else -u


def heading(seed):
    """Where the hand points while it stands the straw in the glass."""
    return unit(np.arctan2(seed.glass[1], seed.glass[0]) + np.radians(seed.turn_deg))


def _axis_to(z):
    """A rotation whose z axis is z."""
    x = np.cross([0.0, 1.0, 0.0] if abs(z[1]) < 0.9 else [1.0, 0.0, 0.0], z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def _add_straw(world, at, axis):
    import mujoco

    body = world.add_body(name=STRAW, pos=list(at), quat=el.quat_of(_axis_to(axis)).tolist())
    body.add_freejoint(name=STRAW)
    inner = STRAW_R - STRAW_WALL
    square = STRAW_R ** 2 + inner ** 2
    across, along = STRAW_MASS * (3 * square + STRAW_LEN ** 2) / 12, STRAW_MASS * square / 2
    body.mass, body.inertia, body.explicitinertial = STRAW_MASS, [across, across, along], True
    # Left out, these two would be taken from where the body stands in the world.
    body.ipos, body.iquat = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]
    body.add_geom(name="straw", type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[STRAW_R, STRAW_LEN / 2 - STRAW_R, 0],
                  friction=STRAW_FRICTION, condim=6, solref=ice.HARD, rgba=[0.93, 0.9, 0.82, 1.0])


def _add_ice(world, poses):
    import mujoco

    for name, pose in zip(ice.ice_names(), poses):
        cube = world.add_body(name=name, pos=list(pose[:3]), quat=list(pose[3:]))
        cube.add_freejoint(name=name)
        cube.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(ice.ICE_HALF), mass=ice.ICE_MASS,
                      priority=1, condim=4, solref=ice.HARD, friction=[ice.ICE_FRICTION, 0.0005, 0.00001],
                      rgba=[0.8, 0.9, 1.0, 0.6])


@functools.lru_cache(maxsize=None)
def settled_ice(seed):
    """The cubes' poses in the glass's frame after they fell in through a chute and were shaken down."""
    import mujoco

    rng = np.random.default_rng(seed)
    spec = mujoco.MjSpec()
    spec.option.timestep = 0.002
    ice._glass(spec, ice.Seed(glass=(0.0, 0.0)))
    glass = spec.body(GLASS)
    glass.pos = [0.0, 0.0, 0.0]
    spec.delete(spec.joint(GLASS))
    drop = []
    for k in range(ice.CUBES):
        turn = rng.normal(size=4)
        drop.append((*rng.uniform(-0.004, 0.004, 2), 0.045 + 0.055 * k, *(turn / np.linalg.norm(turn))))
    _add_ice(spec.worldbody, drop)
    for k in range(8):
        a = k * np.pi / 4
        spec.worldbody.add_geom(name=f"chute{k}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.003, 0.02, 0.15],
                                pos=[0.038 * np.cos(a), 0.038 * np.sin(a), RIM + 0.15],
                                quat=el.quat_of(el.rot_z(a)).tolist(), solref=ice.HARD)
    model = spec.compile()
    data = mujoco.MjData(model)
    dt, shake = model.opt.timestep, 4.0
    for i in range(int((shake + 2.0) / dt)):
        lean, w = 0.5 * float(np.clip(shake - i * dt, 0.0, 1.0)), 6 * np.pi * i * dt
        jolt = 1 + 0.8 * np.sin(5 * w) * (lean > 0.3)
        model.opt.gravity[:] = 9.81 * np.array([np.sin(lean) * np.cos(w), np.sin(lean) * np.sin(w),
                                                -np.cos(lean) * jolt])
        mujoco.mj_step(model, data)
    poses = np.array([data.qpos[model.jnt_qposadr[model.joint(n).id]:][:7] for n in ice.ice_names()])
    if max(p[2] + np.abs(el.mat_of(p[3:])[2]) @ ice.ICE_HALF for p in poses) >= RIM:
        raise RuntimeError(f"ice seed {seed} leaves a cube above the rim")
    return poses


# The café's furniture as boxes, from the scene the clips are rendered in.
# They are given in the machine's frame: its origin is on the counter under the group head, its first axis runs along
# the machine's front and its second one back into the machine.
CAFE_AT, CAFE_YAW = (0.0, 0.55), np.radians(40.0)
CAFE_BOXES = {
    # name: (from, to) along the front, back and up, in m.
    "cafe_grate": ((-0.160, 0.160), (-0.127, 0.104), (0.0, 0.0445)),
    "cafe_machine": ((-0.250, 0.250), (0.070, 0.450), (0.020, 0.550)),
    "cafe_board": ((0.115, 0.525), (-0.705, -0.495), (0.0, BOARD_TOP)),
    "cafe_tray": ((0.070, 0.570), (-0.730, -0.470), (-0.002, 0.0015)),
    # The guard runs at a slant across the counter and is open in front of the board.
    "cafe_guard_l": ((-1.360, 0.080), (-0.767, -0.743), (0.0, 0.408)),
    "cafe_guard_r": ((0.600, 1.020), (-0.767, -0.743), (0.0, 0.408)),
    "cafe_guard_lamp": ((0.063, 0.097), (-0.772, -0.738), (0.408, 0.482)),
}
# The ice bin as the ice task turns it in the café, across and along its bearing.
BIN_AT, BIN_HALF, BIN_RIM = (0.42, 0.58), (0.0705, 0.122), 0.065
NAPKIN = ((0.608, 0.815), (0.263, 0.464), (BOARD_TOP, NAPKIN_TOP))  # Along the world's axes.


def _add_cafe(world):
    import mujoco

    box, turn = mujoco.mjtGeom.mjGEOM_BOX, el.rot_z(CAFE_YAW)
    grey = [0.45, 0.45, 0.47, 1.0]
    for name, spans in CAFE_BOXES.items():
        middle = turn @ np.mean(spans, axis=1) + np.array([*CAFE_AT, 0.0])
        world.add_geom(name=name, type=box, size=(np.ptp(spans, axis=1) / 2).tolist(), pos=middle.tolist(),
                       quat=el.quat_of(turn).tolist(), rgba=[0.9, 0.95, 1.0, 0.2] if "guard" in name else grey)
    world.add_geom(name="cafe_head", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.066, 0, 0],
                   fromto=[0.0, 0.55, 0.202, 0.0, 0.55, 0.387], rgba=grey)
    bearing = el.rot_z(float(np.arctan2(BIN_AT[1], BIN_AT[0])) - np.pi / 2)
    # The pitcher and the empty espresso cup stand where the pour left them, each as a cylinder of its widest radius.
    for vessel in pour.VESSELS:
        c, at = pour.VESSELS[vessel].body, pour.spot_of(pour.CAFE[vessel])
        world.add_geom(name="cafe_" + vessel, type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                       size=[max(c.r_base, c.r_top), c.height / 2, 0], pos=(at + [0, 0, c.height / 2]).tolist(),
                       rgba=list(c.rgba))
    world.add_geom(name="cafe_bin", type=box, size=[*BIN_HALF, BIN_RIM / 2], pos=[*BIN_AT, BIN_RIM / 2],
                   quat=el.quat_of(bearing).tolist(), rgba=grey)


def build(seed=Seed()):
    """The compiled scene."""
    import mujoco

    spec = gripper.task_spec()
    # The gripper's collision meshes have no names, and the judge tells geoms apart by name.
    for body in spec.bodies:
        if body.name.startswith(gripper.PREFIX):
            for k, g in enumerate(body.geoms):
                g.name = g.name or f"{body.name}_geom{k}"
    world, box = spec.worldbody, mujoco.mjtGeom.mjGEOM_BOX
    ice._glass(spec, ice.Seed(glass=seed.glass))
    spec.body(GLASS).add_geom(name="glass_drink", type=mujoco.mjtGeom.mjGEOM_CYLINDER, mass=LIQUID_MASS,
                              size=[ice.GLASS_BASE_R - ice.GLASS_WALL, (LIQUID_TOP - ice.GLASS_BASE) / 2, 0],
                              pos=[0, 0, (LIQUID_TOP + ice.GLASS_BASE) / 2], contype=0, conaffinity=0,
                              rgba=[0.35, 0.18, 0.08, 0.35])
    if seed.cafe:
        _add_cafe(world)
        world.add_geom(name="napkin", type=box, size=(np.ptp(NAPKIN, axis=1) / 2).tolist(),
                       pos=np.mean(NAPKIN, axis=1).tolist(), rgba=[0.9, 0.9, 0.85, 1.0])
    else:
        world.add_geom(name="serving_board", type=box, size=[0.06, 0.06, BOARD_TOP / 2],
                       pos=[*seed.glass, BOARD_TOP / 2], rgba=[0.3, 0.18, 0.1, 1])
        world.add_geom(name="napkin", type=box, size=[0.105, 0.03, NAPKIN_TOP / 2],
                       pos=[*seed.straw, NAPKIN_TOP / 2],
                       quat=el.quat_of(el.rot_z(np.radians(seed.angle_deg))).tolist(), rgba=[0.9, 0.9, 0.85, 1.0])
    base = np.array([*seed.glass, BOARD_TOP + 0.0002])
    _add_ice(world, [(*(p[:3] + base), *p[3:]) for p in settled_ice(seed.ice)])
    _add_straw(world, [*seed.straw, NAPKIN_TOP + STRAW_R + 0.0001], far_end(seed))
    return spec.compile()


# -- the expert
GRASP = 0.035  # m from the far end of the straw to where the pads hold it.
PAD_END = 0.0178  # m from the pinch point to the end of the pads when they are nearly closed.
PAD_OFF = 0.0012  # m the pads' ends stay above the napkin.
OPEN, SQUEEZE = 150.0, 240.0  # Gripper commands: around the straw, and past its width to press on it.
LIFT = 0.03
OVER = 0.025  # m from the rim up to the straw's lower end before it goes in.
LET_GO = 0.008  # m from the glass's inside floor up to the straw's lower end where it is let go.
ROOM = 0.0015  # m the straw needs on its way down to every cube and to the wall.
RETREAT = 0.12  # m the hand backs away level.
SETTLE_S, HOLD_S = 0.4, 3.0
SLIDE_S = 1.5  # How long the straw is given to slide down and lean before the hand backs away.
KNOT = 5  # Physics steps between two IK solutions; the joints move linearly in between.
LIMIT_ROOM = 0.15  # rad
ARM_ROOM = 0.02  # m the arm's links keep from everything that does not move.


@dataclass(frozen=True)
class Variant:
    """A change to the expert, for the negative controls."""
    squeeze: float = SQUEEZE
    drop: bool = False  # Opens the jaws on the way to the glass.
    aside: float = 0.0  # m across the hand's heading from the glass where the straw is lowered.
    low: float = 0.0  # m lower than planned the hand goes.
    drag: float = 0.0  # m the hand moves sideways with the straw in the glass before it lets go.
    let_go: bool = True
    retreat: float = RETREAT


def way_in(poses, point, room=ROOM):
    """(lower end, upper point at the rim's height, least room) of a free way down, in the glass's frame.

    It tries lines between a grid of points at the rim and one near the floor.
    Lines that lean back against point, the way the hand points, are left out: the hand is square to the straw, so it
    would point upward and bring the wrist down to the counter.
    Of those with enough room to the cubes and the wall it takes the one that comes out nearest the rim, because the
    straw then has the least left to lean over once it is let go.
    If none has enough all the way down, the lower end is raised until one does.
    """
    def ring(r_max, n):
        out = [(0.0, 0.0)]
        for r in np.linspace(r_max / n, r_max, n):
            k = max(6, int(round(2 * np.pi * r / 0.0035)))
            out += [(r * np.cos(a), r * np.sin(a)) for a in 2 * np.pi * np.arange(k) / k]
        return np.array(out)

    lean = (ice.GLASS_TOP_R - ice.GLASS_BASE_R) / RIM
    inner = ice.GLASS_BASE_R - ice.GLASS_WALL
    low = ice.GLASS_BASE + STRAW_R
    tops, ends = ring(inner + lean * RIM - STRAW_R - room, 8), ring(inner + lean * low - STRAW_R - room, 5)
    a, b = np.repeat(ends, len(tops), axis=0), np.tile(tops, (len(ends), 1))
    z = np.linspace(low, RIM, 46)
    s = ((z - low) / (RIM - low))[None, :, None]
    xy = a[:, None] * (1 - s) + b[:, None] * s
    free = inner + lean * z[None] - np.linalg.norm(xy, axis=2) - STRAW_R
    points = np.concatenate([xy, np.broadcast_to(z[None, :, None], (*xy.shape[:2], 1))], axis=2)
    for p in poses:
        away = np.abs((points - p[:3]) @ el.mat_of(p[3:])) - np.array(ice.ICE_HALF)
        free = np.minimum(free, np.linalg.norm(np.maximum(away, 0.0), axis=2) + np.minimum(away.max(axis=2), 0.0)
                          - STRAW_R)
    free[(b - a) @ point[:2] < 0.0] = -np.inf
    for k in range(len(z) - 5):
        least = free[:, k:].min(axis=1)
        if least.max() >= room:
            out = np.linalg.norm(b, axis=1)
            good = (least >= room) & (out > out[least >= room].max() - 0.002)
            i = int(np.where(good, least, -np.inf).argmax())
            return points[i, k], points[i, -1], float(least[i])
    raise ik.Unreachable(float(room))


def hand(axis, point):
    """The pinch frame of a hand that points along point, with the straw's gripped end toward axis."""
    z = point - (point @ axis) * axis
    z /= np.linalg.norm(z)
    y = np.cross(axis, z)
    return np.column_stack([np.cross(y, z), y, z])


class Expert:
    """Privileged scripted controller: pick the straw up, turn it upright, lower it in, let go, back away, hold."""

    def __init__(self, model, seed=Seed(), variant=Variant()):
        self.kin = el._Kinematics(model)
        self.seed, self.variant = seed, variant

    # -- plan helpers
    def _path(self, pose, seconds):
        n = max(1, int(round(seconds / self.kin.dt / KNOT)))
        for i in range(1, n + 1):
            s = i / n
            q = self.kin._step(self.q, self.kin.solve(*pose(s * s * (3 - 2 * s)), self.q))
            self.plan += [(self.q + (q - self.q) * j / KNOT, self.g) for j in range(1, KNOT + 1)]
            self.q = q

    def _hold(self, seconds):
        self.plan += [(self.q, self.g)] * int(round(seconds / self.kin.dt))

    def _grip(self, to, seconds):
        n = int(round(seconds / self.kin.dt))
        self.plan += [(self.q, self.g + (to - self.g) * (i + 1) / n) for i in range(n)]
        self.g = to

    def _line(self, pos, mat, seconds):
        p0, m0 = self.kin.fk(self.q)
        pos, rv = np.asarray(pos, dtype=float), ik._rotation_error(m0, mat)
        self._path(lambda u: (p0 + (pos - p0) * u, rotvec(rv * u) @ m0), seconds)

    def _measure(self, snap):
        """How the straw sits in the hand: its middle and its axis toward the gripped end, in the pinch frame."""
        s = snap.objects[STRAW]
        p, m = self.kin.fk(snap.q)
        self.middle, self.axis = m.T @ (s[:3] - p), m.T @ el.mat_of(s[3:])[:, 2]
        self.q = np.array(snap.q)

    def _pinch_for(self, middle, axis, point):
        """The pinch pose that puts the straw's middle at middle and its gripped end toward axis."""
        def frame(a, z):
            n = z - (z @ a) * a
            n /= np.linalg.norm(n)
            return np.column_stack([a, n, np.cross(a, n)])

        mat = frame(axis, point) @ frame(self.axis, np.array([0.0, 0.0, 1.0])).T
        return middle - mat @ self.middle, mat

    # -- phases
    def reset(self, snap):
        self.integ, self.plan, self.q, self.last = np.zeros(6), [], np.array(snap.q), np.array(snap.q)
        self.g = OPEN
        down = pick_pose(self.seed)
        self._hold(0.3)
        self._line(down[0] + [0, 0, 0.06], down[1], 0.8)
        self._line(down[0] + [0, 0, 0.012], down[1], 0.8)
        self._hold(SETTLE_S)
        self._line(*down, 0.5)
        self._hold(SETTLE_S)
        self._grip(self.variant.squeeze, 0.8)
        self._hold(0.3)
        self._line(down[0] + [0, 0, LIFT], down[1], 0.6)
        self._hold(0.2)
        self.plan.append(self._stand_up)

    def _stand_up(self, snap):
        self._measure(snap)
        base = snap.objects[GLASS][:3]
        point, up = heading(self.seed), np.array([0.0, 0.0, 1.0])
        ends = way_in([(*(snap.objects[n][:3] - base), *snap.objects[n][3:]) for n in ice.ice_names()], point)
        low, top = base + ends[0], base + ends[1]
        axis = (top - low) / np.linalg.norm(top - low)
        half, v = STRAW_LEN / 2, self.variant
        across = np.cross(up, point)
        low, top = low + v.aside * across, top + v.aside * across
        over = top + axis * (OVER / axis[2] + half)
        # Upright first, beside the glass on the straw's own side, and high enough to come in over the rim.
        first = np.array([*(0.5 * (np.array(self.seed.straw) + np.array(self.seed.glass))), over[2] + 0.01])
        self._line(*self._pinch_for(first, up, far_end(self.seed)), 2.2)
        if v.drop:
            self.g = OPEN
        self._line(*self._pinch_for(over, axis, point), 1.8)
        self._hold(SETTLE_S)
        # low is the middle of the straw's round end, one radius above the end itself.
        into = low + axis * (LET_GO - STRAW_R + half) - v.low * up
        self._line(*self._pinch_for(into, axis, point), 2.0)
        if v.drag:
            self._line(*self._pinch_for(into + v.drag * across, axis, point), 1.0)
        self._hold(SETTLE_S)
        if v.let_go:
            self._grip(OPEN, 0.6)
            self._hold(SLIDE_S)
            p, m = self.kin.fk(self.q)
            self._line(p - m[:, 2] * v.retreat, m, 1.4)
        self._hold(HOLD_S)

    def act(self, snap):
        while self.plan and callable(self.plan[0]):
            self.plan.pop(0)(snap)
        if not self.plan:
            return None
        q, grip = self.plan.pop(0)
        # The servo trails a moving target by its lag, so the target is led by as much.
        lead, self.last = self.kin.lag * (q - self.last) / self.kin.dt, q
        self.integ = np.clip(self.integ + (q - snap.q) * self.kin.dt * el.KI, -el.INTEGRAL_MAX, el.INTEGRAL_MAX)
        return q + lead + self.kin.gravity(q) / self.kin.kp + self.integ, grip


def rotvec(rv):
    import mujoco

    a = float(np.linalg.norm(rv))
    if a < 1e-12:
        return np.eye(3)
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, np.asarray(rv) / a, a)
    return el.mat_of(quat)


def pick_pose(seed):
    """The pinch pose that holds the straw on the napkin with the pads' ends just above the paper."""
    far = far_end(seed)
    at = np.array([*seed.straw, NAPKIN_TOP + PAD_OFF + PAD_END]) + far * (STRAW_LEN / 2 - GRASP)
    return at, hand(far, np.array([0.0, 0.0, -1.0]))


def arm_room(model, q):
    """m from the arm's links to everything that does not move, or 0 when they or the gripper touch something.

    The jaws are taken as open, so at the grasp they are on either side of the straw.
    """
    import mujoco

    data = mujoco.MjData(model)
    data.qpos[[model.jnt_qposadr[model.joint(j).id] for j in JOINTS]] = q
    mujoco.mj_kinematics(model, data)
    mujoco.mj_collision(model, data)
    names = [model.body(b).name for b in model.geom_bodyid]
    links = [g for g, n in enumerate(names) if n in el.ROBOT_BODIES[2:] and model.geom_contype[g]]
    robot = set(links) | {g for g in range(model.ngeom) if gripper.is_gripper_geom(model, g)}
    for one, other in data.contact.geom:
        # The gripper's own linkage and the loose bodies on what they stand on touch all the time.
        if (one in robot) != (other in robot) or one in links or other in links:
            return 0.0
    still = [g for g, n in enumerate(names) if n == "world" and model.geom_contype[g]]
    return min(mujoco.mj_geomDistance(model, data, a, b, 0.1, None) for a in links for b in still)


def start_q(model, seed=Seed()):
    """A posture above the straw from which the whole way to the glass stays well conditioned and touches nothing."""
    import mujoco

    kin = el._Kinematics(model)
    at, down = pick_pose(seed)
    far, point, up = far_end(seed), heading(seed), np.array([0.0, 0.0, 1.0])
    # The pinch poses of the plan with the straw held as planned.
    reach = PAD_END + PAD_OFF - STRAW_R
    hung = STRAW_LEN - GRASP
    side = np.array([*(0.5 * (np.array(seed.straw) + np.array(seed.glass))), 0.0])
    low, top, _ = way_in(settled_ice(seed.ice), point)
    axis = (top - low) / np.linalg.norm(top - low)
    low, top = low + [*seed.glass, BOARD_TOP], top + [*seed.glass, BOARD_TOP]
    keys = [(at + [0, 0, 0.08], down), (at, down), (at + [0, 0, LIFT], down)]
    for end, along, to in ((side + [0, 0, BOARD_TOP + RIM + OVER + 0.01], up, far),
                           (top + axis * OVER / axis[2], axis, point), (low + axis * (LET_GO - STRAW_R), axis, point)):
        mat = hand(along, to)
        keys.append((end + along * hung - mat[:, 2] * reach, mat))
    keys.append((keys[-1][0] - keys[-1][1][:, 2] * RETREAT, keys[-1][1]))
    poses = [keys[0]]
    for (p0, m0), (p1, m1) in zip(keys, keys[1:]):
        rv = ik._rotation_error(m0, m1)
        poses += [(p0 + (p1 - p0) * u, rotvec(rv * u) @ m0) for u in (0.25, 0.5, 0.75, 1.0)]
    limits = np.array([model.jnt_range[model.joint(j).id] for j in JOINTS])
    pan, best, tried = np.arctan2(at[1], at[0]), None, []
    for turn, lift, elbow, w1, w2, w3 in itertools.product((-np.pi, 0.0), (-2.0, -1.0), (1.6, -1.6),
                                                           (-3.1, -1.5, 0.0, 1.5), (-1.57, 1.57), (0.0, np.pi)):
        try:
            q = ik.solve(model, *poses[0], np.array([pan + turn, lift, elbow, w1, w2, w3]))
            if any(np.abs(q - o).max() < 0.05 for o in tried):
                continue
            tried.append(q)
            qs, least = [], np.inf
            for pose in poses:
                new = kin.solve(*pose, qs[-1] if qs else q)
                if (qs and np.abs(new - qs[-1]).max() > 0.9) or (new - limits[:, 0]).min() < LIMIT_ROOM or (
                        limits[:, 1] - new).min() < LIMIT_ROOM:
                    raise ik.Unreachable(0.0)
                qs.append(new)
                kin.fk(new)
                mujoco.mj_comPos(model, kin.data)
                jac = np.zeros((6, model.nv))
                mujoco.mj_jacSite(model, kin.data, jac[:3], jac[3:], kin.site)
                least = min(least, np.linalg.svd(jac[:, kin.dofs], compute_uv=False).min())
        except ik.Unreachable:
            continue
        if (best is None or least > best[0]) and all(arm_room(model, x) >= ARM_ROOM for x in qs):
            best = (least, qs[0])
    if best is None:
        raise ik.Unreachable(np.inf)
    return best[1]


SECONDS = 30.0  # Longer than the expert's plan, which ends the run when it is done.


def plan_seconds(variant=Variant()):
    """How long the whole run of a variant lasts, so the judge can tell a record that was cut short."""
    pick = 0.3 + 0.8 + 0.8 + SETTLE_S + 0.5 + SETTLE_S + 0.8 + 0.3 + 0.6 + 0.2
    place = 2.2 + 1.8 + SETTLE_S + 2.0 + (1.0 if variant.drag else 0.0) + SETTLE_S
    return pick + place + (0.6 + SLIDE_S + 1.4 if variant.let_go else 0.0) + HOLD_S


def geometry(seed=Seed()):
    """The fixed geometry the judge needs."""
    return straw_judge.Geometry(
        glass_r_base=ice.GLASS_BASE_R - ice.GLASS_WALL, glass_r_out=ice.GLASS_TOP_R,
        glass_lean=(ice.GLASS_TOP_R - ice.GLASS_BASE_R) / RIM, glass_floor=ice.GLASS_BASE, glass_rim=RIM,
        place=(*seed.glass, BOARD_TOP), glass_on="cafe_board" if seed.cafe else "serving_board",
        straw_at=(*seed.straw, NAPKIN_TOP + STRAW_R), straw_dir=tuple(far_end(seed)),
        straw_len=STRAW_LEN, straw_r=STRAW_R,
        straw_weight=STRAW_MASS * 9.81, cubes=tuple(ice.ice_names()), cube_half=ice.ICE_HALF)


@dataclass
class Run:
    """What the judge reads."""
    episode: harness.Episode
    arm: list  # Per sample, the (name, name) pairs of what the arm's links touched.


def run(seed=Seed(), variant=Variant(), *, observe=None, seconds=SECONDS):
    """Builds the scene and runs the expert through harness.run; returns (model, Run).

    observe(t, qpos, ctrl) gets every sample, the start at t = 0 included, and frame() turns a qpos into poses.
    """
    import mujoco

    model = build(seed)
    look, arm = mujoco.MjData(model), []
    on_arm = np.array([model.body(b).name in el.ROBOT_BODIES for b in model.geom_bodyid])

    def part(g):
        # The arm's own geoms have no names, so their link's name stands for them.
        return model.geom(g).name or model.body(model.geom_bodyid[g]).name

    def watch(t, qpos, ctrl):
        # The harness records the contacts of the gripper and the loose bodies, but not of the arm's links.
        look.qpos[:] = qpos
        mujoco.mj_fwdPosition(model, look)
        one, other = look.contact.geom.T
        arm.append([(part(a), part(b)) for a, b in look.contact.geom[on_arm[one] | on_arm[other]]])
        if observe is not None:
            observe(t, qpos, ctrl)

    # The harness reports every sample but the first, which is the model's own start state with the arm at q0.
    q0 = start_q(model, seed)
    first, ctrl = model.qpos0.copy(), np.zeros(model.nu)
    first[[model.jnt_qposadr[model.joint(j).id] for j in JOINTS]] = q0
    ctrl[[model.actuator(a).id for a in harness.ARM_ACTUATORS]] = q0
    ctrl[model.actuator(gripper.ACTUATOR).id] = gripper.OPEN
    watch(0.0, first, ctrl)
    episode = harness.run(model, Expert(model, seed, variant), objects=[STRAW, GLASS, *ice.ice_names()],
                          seconds=seconds, start_q=q0, observe=watch)
    return model, Run(episode, arm)


def frame(model, qpos):
    """{"straw", "glass", "ice_0", ...: (x, y, z, qw, qx, qy, qz)} in the world from one observed qpos, for a renderer.

    The straw's origin is its middle and its z axis runs along it to the end that is up in the glass.
    The glass's origin is the middle of its base, and a cube's its centre.
    """
    return {n: qpos[model.jnt_qposadr[model.joint(n).id]:][:7].copy() for n in (STRAW, GLASS, *ice.ice_names())}


def verdict(seed, result, variant=Variant()):
    """The judge's verdict, or FAIL with "integrity" when the run ended in an error or its audit is not clean."""
    e = result.episode
    if e.error is not None or not e.audit.clean():
        return straw_judge.Verdict("FAIL", ["integrity"], {"error": e.error, "audit": str(e.audit)})
    return straw_judge.judge(e.stream, e.contacts, result.arm, e.load, e.pinch, geometry(seed), e.dt,
                             plan_seconds(variant))


# name: (variant, the checks that must be among the failed ones)
CONTROLS = {
    "not_gripped": (Variant(squeeze=OPEN), {"held", "stays_in", "stands"}),
    "dropped_on_the_way": (Variant(drop=True), {"held", "stands"}),
    "lowered_beside_the_glass": (Variant(aside=0.060), {"stays_in", "stands"}),
    "hand_too_low": (Variant(low=0.030), {"outside_the_glass", "only_the_straw"}),
    "dragged_before_letting_go": (Variant(drag=0.050), {"glass_still"}),
    "never_let_go": (Variant(let_go=False), {"let_go", "clear"}),
    "stayed_too_near": (Variant(retreat=0.030), {"clear"}),
}


def control(name, seed=Seed()):
    """Runs one negative control; returns (Run, verdict)."""
    variant = CONTROLS[name][0]
    _, result = run(seed, variant)
    return result, verdict(seed, result, variant)
