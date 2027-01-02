# SPDX-License-Identifier: Apache-2.0
"""Ice by hand: the UR5e's stock 2F-85 picks ice cubes out of a bin from above and lets them go in a glass's mouth.

Only the pads' friction holds a cube, and ice is slippery, so the jaws are commanded well past the cube's width.
The fingers never enter the glass: a cube is let go with its lower edge just inside the rim.
"""
import itertools
from dataclasses import dataclass

import numpy as np

from . import espresso_lock as el
from . import espresso_serve as es
from . import gripper, harness, ice_judge, ik

GLASS, ICE_PREFIX = "glass", "ice_"
ICE_HALF, ICE_MASS, ICE_FRICTION = (0.014, 0.014, 0.016), 0.023, 0.04
CUBES = 4  # With a fifth of this size, the corners of the top cubes stand above the rim of this glass.
# The bin: inner half sizes along the jaws' closing axis and along the approach, and heights.
BIN_HALF, BIN_RIM, BIN_FLOOR, BIN_WALL = (0.120, 0.0685), 0.065, 0.020, 0.002
ICE_PITCH = (0.065, 0.060)
# The 12oz glass: outer radii at the rim and base, height, wall and base thickness.
GLASS_TOP_R, GLASS_BASE_R, GLASS_H, GLASS_WALL, GLASS_BASE = 0.0395, 0.0285, 0.146, 0.004, 0.010
GLASS_MASS, GLASS_SEGMENTS = 0.360, 20
BOARD_TOP = 0.016
HARD = [0.004, 1.0]
# Where each cube is let go, m from the glass's axis along the approach.
# The glass is too narrow for two cubes side by side near its base,
# so the first two go in the middle and the rest side by side.
DROPS = (0.0, 0.0, -0.012, 0.012)  # Farther out, a held cube pressed on the rim with 30 N.
# Gripper commands: open around a cube, and closed past its width, which presses each pad on it.
OPEN, SQUEEZE = 140.0, 185.0
GRASP_ABOVE = 0.011  # m the pinch stands above a cube's centre, which keeps the pads' ends off the bin's floor.
LET_GO_ABOVE = 0.027  # m the pinch stands above the rim to let go, which keeps the pads' ends out of the glass.
TRAVEL_ABOVE = 0.055  # m the pinch travels above the rim.
SETTLE_S = 0.40  # s the arm is given to close its tracking error before a height matters.


@dataclass(frozen=True)
class Seed:
    """One layout in the counter plane, and how the cubes sit in the bin."""
    bin: tuple = (0.42, 0.58)
    glass: tuple = (0.562, 0.238)
    bin_turn_deg: float = -90.0  # How far the bin is turned from lying across the line to the robot.
    jitter: int = 0  # Seeds the cubes' offsets; 0 leaves them on the grid.


# The first layout is the rendered café's: the bin stands on the free counter between the machine and the grinder.
SEEDS = (Seed(),
         Seed(bin=(0.37, 0.42), glass=(0.57, 0.24), jitter=1, bin_turn_deg=0.0),
         Seed(bin=(0.30, 0.62), glass=(0.54, 0.22), jitter=2, bin_turn_deg=0.0))


def bearing(xy):
    v = np.array([xy[0], xy[1], 0.0])
    return v / np.linalg.norm(v)


def bin_axes(seed):
    """Unit vectors along the bin's short and long side."""
    a = np.radians(seed.bin_turn_deg)
    back = el.rot_z(a) @ bearing(seed.bin)
    return back, np.array([-back[1], back[0], 0.0])


def ice_names():
    return [f"{ICE_PREFIX}{k}" for k in range(CUBES)]


def cube_poses(seed):
    """(position, yaw) of each cube in the bin, far row first so that no cube is reached over."""
    back, side = bin_axes(seed)
    yaw = float(np.arctan2(side[1], side[0]))
    rng = np.random.default_rng(seed.jitter)
    out = []
    for row in (0.5, -0.5):
        for col in (-1, 0, 1):
            off, turn = (rng.uniform(-0.002, 0.002, 2), rng.uniform(-5, 5)) if seed.jitter else (np.zeros(2), 0.0)
            p = (np.array([*seed.bin, BIN_FLOOR + ICE_HALF[2] + 0.0002]) + side * (col * ICE_PITCH[0] + off[0])
                 + back * (row * ICE_PITCH[1] + off[1]))
            out.append((p, yaw + float(np.radians(turn))))
    return out


def geometry(seed=Seed()):
    return ice_judge.Geometry(glass=tuple(seed.glass), glass_base=BOARD_TOP, rim_r=GLASS_TOP_R - GLASS_WALL,
                              base_r=GLASS_BASE_R - GLASS_WALL, height=GLASS_H, floor=GLASS_BASE,
                              cubes=tuple(ice_names()),
                              cube_half=ICE_HALF)


def _glass(spec, seed):
    import mujoco

    clear = [0.85, 0.9, 0.95, 0.4]
    g = spec.worldbody.add_body(name=GLASS, pos=[*seed.glass, BOARD_TOP + 0.0002])
    g.add_freejoint(name=GLASS)
    g.add_geom(name="glass_base", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[GLASS_BASE_R, GLASS_BASE / 2, 0],
               pos=[0, 0, GLASS_BASE / 2], mass=GLASS_MASS * 0.35, rgba=clear, friction=[0.4, 0.005, 0.0001])
    lean = float(np.arctan((GLASS_TOP_R - GLASS_BASE_R) / GLASS_H))
    r_mid, half_w = (GLASS_TOP_R + GLASS_BASE_R) / 2 - GLASS_WALL / 2, GLASS_TOP_R * np.tan(np.pi / GLASS_SEGMENTS)
    for k in range(GLASS_SEGMENTS):
        a = 2 * np.pi * k / GLASS_SEGMENTS
        q = el.quat_of(el.rot_z(a) @ el._rot_y(lean)).tolist()
        g.add_geom(name=f"glass_wall{k}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[GLASS_WALL / 2, half_w, GLASS_H / 2],
                   pos=[r_mid * np.cos(a), r_mid * np.sin(a), GLASS_H / 2], quat=q,
                   mass=GLASS_MASS * 0.65 / GLASS_SEGMENTS, rgba=clear)


def build(seed=Seed()):
    """The compiled scene."""
    import mujoco

    spec = gripper.task_spec()
    world, box = spec.worldbody, mujoco.mjtGeom.mjGEOM_BOX
    _glass(spec, seed)
    world.add_geom(name="serving_board", type=box, size=[0.06, 0.06, BOARD_TOP / 2], pos=[*seed.glass, BOARD_TOP / 2],
                   rgba=[0.3, 0.18, 0.1, 1])
    back, side = bin_axes(seed)
    yaw = float(np.arctan2(side[1], side[0]))
    q_bin, steel = el.quat_of(el.rot_z(yaw)).tolist(), [0.7, 0.71, 0.73, 1]
    hx, hy = BIN_HALF
    centre = np.array([*seed.bin, 0.0])
    world.add_geom(name="bin_floor", type=box, size=[hx, hy, BIN_FLOOR / 2],
                   pos=(centre + [0, 0, BIN_FLOOR / 2]).tolist(),
                   quat=q_bin, rgba=steel)
    for name, at, size in (("l", side * (hx + BIN_WALL), [BIN_WALL, hy, BIN_RIM / 2]),
                           ("r", -side * (hx + BIN_WALL), [BIN_WALL, hy, BIN_RIM / 2]),
                           ("b", back * (hy + BIN_WALL), [hx, BIN_WALL, BIN_RIM / 2]),
                           ("f", -back * (hy + BIN_WALL), [hx, BIN_WALL, BIN_RIM / 2])):
        world.add_geom(name="bin_" + name, type=box, size=size, pos=(centre + at + [0, 0, BIN_RIM / 2]).tolist(),
                       quat=q_bin, rgba=steel)
    for name, (pos, turn) in zip(ice_names(), cube_poses(seed)):
        c = world.add_body(name=name, pos=pos.tolist(), quat=el.quat_of(el.rot_z(turn)).tolist())
        c.add_freejoint(name=name)
        # MuJoCo takes the larger friction of two geoms, so the ice outranks what it touches and keeps its own low one.
        c.add_geom(name=name, type=box, size=list(ICE_HALF), mass=ICE_MASS, priority=1, condim=4, solref=HARD,
                   friction=[ICE_FRICTION, 0.0005, 0.00001], rgba=[0.8, 0.9, 1.0, 0.6])
    return spec.compile()


@dataclass(frozen=True)
class Variant:
    """A change to the expert, for the negative controls."""
    squeeze: float = SQUEEZE
    drop_offset: float = 0.0  # m past the glass's axis along the approach where the cubes are let go.
    let_go_above: float = LET_GO_ABOVE
    fling: bool = False  # Opens the jaws on the way to the glass.
    cubes: int = CUBES
    let_go: bool = True  # False keeps the last cube in the jaws.


def _closing(direction):
    """The pinch frame from above with the jaws closing along direction, a vector in the counter's plane."""
    return ik.top_down(float(np.arctan2(direction[1], direction[0])))


class Expert(es.Expert):
    """Privileged scripted controller: pick the cubes one by one, let each go in the glass's mouth, back away, hold."""

    def __init__(self, model, seed=Seed(), variant=Variant()):
        self.kin = el._Kinematics(model)
        self.seed, self.variant = seed, variant

    def _grip(self, to, seconds):
        n = int(round(seconds / self.kin.dt))
        self.plan += [(self.q, self.g + (to - self.g) * (i + 1) / n) for i in range(n)]
        self.g = to

    def _move(self, pos, mat, seconds):
        self._line(np.asarray(pos, dtype=float), mat, seconds, self.g)

    def reset(self, snap):
        self.integ, self.plan, self.q, self.g, self.k = np.zeros(6), [], np.array(snap.q), OPEN, 0
        self._hold(0.3, self.g)
        self.plan.append(self._next)

    def _next(self, snap):
        v = self.variant
        rim = BOARD_TOP + GLASS_H
        high = rim + TRAVEL_ABOVE
        if self.k == v.cubes:
            p, m = self.kin.fk(self.q)
            self._move(p + [0, 0, 0.06], m, 0.8)
            self._hold(es.HOLD_S, self.g)
            return
        cube = snap.objects[f"{ICE_PREFIX}{self.k}"]
        x, y, z = cube[:3]
        (_, side), out = bin_axes(self.seed), bearing(self.seed.glass)
        # The jaws close on the pair of faces that turns them least from across the approach.
        mat = el.mat_of(cube[3:])
        grasp = _closing(max((mat[:, 0], mat[:, 1], -mat[:, 0], -mat[:, 1]), key=lambda face: face @ side))
        self._move([x, y, high], grasp, 1.2)
        self._move([x, y, z + GRASP_ABOVE + 0.015], grasp, 0.8)
        self._hold(SETTLE_S, self.g)
        self._move([x, y, z + GRASP_ABOVE], grasp, 0.35)
        self._hold(SETTLE_S, self.g)
        self._grip(v.squeeze, 0.4)
        self._hold(0.15, self.g)
        self._move([x, y, high], grasp, 0.8)
        over = np.array([*self.seed.glass, 0.0]) + out * (v.drop_offset + DROPS[self.k])
        place = _closing([-out[1], out[0]])
        if v.fling:
            self.plan += [(q, OPEN) for q in self.kin.line(self.q, np.array([over[0], over[1], high]), place, 1.2)]
            self.q = self.plan[-1][0]
        else:
            self._move([over[0], over[1], high], place, 1.2)
        self._move([over[0], over[1], rim + v.let_go_above], place, 0.5)
        self._hold(SETTLE_S, self.g)
        if v.let_go or self.k < v.cubes - 1:
            self._grip(OPEN, 0.25)
        self._hold(0.25, self.g)
        self._move([over[0], over[1], high], place, 0.4)
        self.k += 1
        self.plan.append(self._next)


SECONDS = 60.0  # Longer than the expert's plan, which ends the run when it is done.


def plan_seconds(variant=Variant()):
    """How long the expert's whole plan lasts: the start, each cube, backing away and holding still."""
    release = 0.25 * variant.cubes - (0.0 if variant.let_go else 0.25)
    return 0.3 + 6.05 * variant.cubes + 3 * SETTLE_S * variant.cubes + release + 0.8 + es.HOLD_S


def start_q(model, seed=Seed()):
    """An elbow-up posture above the bin, the best conditioned of several IK seeds."""
    import mujoco

    pos, mat = np.array([*seed.bin, 0.30]), _closing(bin_axes(seed)[1])
    kin, pan, best = el._Kinematics(model), np.arctan2(pos[1], pos[0]), None
    for turn, lift, elbow, w1, w2 in itertools.product((-np.pi, 0.0), (-1.57, -1.0, -2.2), (1.57, -1.57),
                                                       (-1.57, -3.14, 0.0, 1.57), (-1.57, 1.57)):
        try:
            q = ik.solve(model, pos, mat, np.array([pan + turn, lift, elbow, w1, w2, 0.0]))
        except ik.Unreachable:
            continue
        if el._robot_touches(model, q):
            continue
        kin.fk(q)
        mujoco.mj_comPos(model, kin.data)
        jac = np.zeros((6, model.nv))
        mujoco.mj_jacSite(model, kin.data, jac[:3], jac[3:], kin.site)
        score = np.linalg.svd(jac[:, kin.dofs], compute_uv=False).min()
        score += 1.0 if kin.data.xpos[model.body("forearm_link").id][2] > 0.3 else 0.0
        if best is None or score > best[0]:
            best = (score, q)
    if best is None:
        raise ik.Unreachable(np.inf)
    return best[1]


def run(seed=Seed(), variant=Variant(), *, observe=None):
    """Builds the scene for seed and runs the expert through harness.run; returns (model, episode)."""
    model = build(seed)
    return model, harness.run(model, Expert(model, seed, variant), objects=[GLASS, *ice_names()], seconds=SECONDS,
                              start_q=start_q(model, seed), observe=observe)


def verdict(seed, episode, variant=Variant()):
    """The judge's verdict on the whole of variant's plan.

    It is FAIL with "integrity" when the run ended in an error or its audit is not clean.
    """
    if episode.error is not None or not episode.audit.clean():
        return ice_judge.Verdict("FAIL", ["integrity"], {"error": episode.error, "audit": str(episode.audit)})
    return ice_judge.judge(episode.stream, episode.contacts, episode.load, geometry(seed), episode.dt,
                           plan_seconds(variant))


# name: (variant, the checks that must be among the failed ones)
CONTROLS = {
    "opened_on_the_way": (Variant(fling=True), {"carried", "delivered"}),
    "cube_not_squeezed": (Variant(squeeze=OPEN), {"taken", "delivered"}),
    "let_go_beside_the_glass": (Variant(drop_offset=0.09), {"delivered", "no_stray_contact"}),
    "fingers_in_the_glass": (Variant(let_go_above=0.0), {"no_stray_contact"}),
    "two_cubes_short": (Variant(cubes=2), {"taken", "delivered"}),
    "last_cube_kept": (Variant(let_go=False), {"let_go", "delivered"}),
}


def control(name, seed=Seed()):
    """Runs one negative control; returns (episode, verdict)."""
    _, episode = run(seed, CONTROLS[name][0])
    return episode, verdict(seed, episode, CONTROLS[name][0])
