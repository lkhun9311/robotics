# SPDX-License-Identifier: Apache-2.0
"""Ice with tongs: the UR5e's stock 2F-85 takes spring tongs off a peg and moves ice cubes from a bin to a glass.

The tongs are a free body with two arms on hinges at the bend, held open by a spring.
Nothing ties them to the gripper: the pads hold them by friction alone.
The expert never opens the jaws as far as the tongs' free gap, so the spring keeps pressing the arms on the pads and
the tongs stay in the hand while a cube is let go.
It holds the tongs above their centre of mass, so they hang like a pendulum instead of toppling.
The approach is horizontal and the tongs hang vertically, as a hand holds them.
"""
from dataclasses import dataclass

import numpy as np

from . import espresso_lock as el
from . import espresso_serve as es
from . import gripper, harness, ice_judge

TONG, GLASS, ICE_PREFIX = "tong", "glass", "ice_"
ARM_JOINTS = ("tong_right", "tong_left")
# Tongs: length from the bend to the tips, outer width at the tips, sheet thickness and arm width.
# The stiffness is between the tips; it and the rib below are this model's own, as no figure is published.
TONG_L, TONG_OUTER, TONG_T, TONG_W = 0.159, 0.050, 0.001, 0.015
TIP_STIFFNESS, TIP_DAMPING = 100.0, 0.5  # N/m and N s/m.
HINGE_X = 0.0085  # m, half the width of the bend.
FREE_ANGLE = float(np.arctan((TONG_OUTER / 2 - HINGE_X) / TONG_L))
GRASP = 0.055  # m from the bend to the pinch; the tongs' centre of mass is about 0.072 m from it.
# A raised rib on each arm meets the middle of the pad; a flat arm met only the pad's edge and turned in the hand.
RIB_R, RIB_HALF, RIB_OUT, RIB_ANGLE = 0.002, 0.011, 0.0022, np.radians(3.8)
# A lip on each arm rests on the pad's upper edge and carries the tongs' weight.
# On friction alone they crept down about 1 mm per cube and fell at the fifth; the lip is this model's own shape.
LIP_OUT, LIP_ABOVE = 0.004, 0.0125  # m it stands out, and above the pinch.
CLAW_R, CLAW_IN = 0.0008, 0.0029  # Three claws per arm and how far they stand in from the arm's middle.
ICE_HALF, ICE_MASS, ICE_FRICTION = (0.014, 0.014, 0.016), 0.023, 0.04
CUBES = 4  # With a fifth of this size, the corners of the top cubes stand above the rim of this glass.
# The bin: inner half sizes along the jaws' closing axis and along the approach, and heights.
BIN_HALF, BIN_RIM, BIN_FLOOR, BIN_WALL = (0.120, 0.0685), 0.065, 0.020, 0.002
ICE_PITCH = (0.065, 0.060)
# The 12oz glass: outer radii at the rim and base, height, wall and base thickness.
GLASS_TOP_R, GLASS_BASE_R, GLASS_H, GLASS_WALL, GLASS_BASE = 0.0395, 0.0285, 0.146, 0.004, 0.010
GLASS_MASS, GLASS_SEGMENTS = 0.360, 20
BOARD_TOP = 0.020
STAND_OFF = 0.070  # m the pinch stands back from the peg; further back the wrist folds too close to the base.
PEG_Z = 0.220  # m, the bend's height on the peg.
HARD = [0.004, 1.0]
# The pads' inner faces at a few gripper commands: half the opening, m, measured on the Menagerie model.
PAD_HALF, PAD_CMD = (0.0426, 0.0335, 0.0234, 0.0127, 0.0053, 0.0004), (0.0, 60.0, 120.0, 180.0, 220.0, 255.0)
# Where each cube is let go, m from the glass's axis along the approach.
# The glass is too narrow for two cubes side by side near its base,
# so the first two go in the middle and the rest side by side.
DROPS = (0.0, 0.0, -0.014, 0.014)
# mm between the claws: open around a cube, and commanded to hold one.
OPEN_GAP, SQUEEZE_GAP = 35.0, 14.0


@dataclass(frozen=True)
class Seed:
    """One layout in the counter plane, and how the cubes sit in the bin."""
    bin: tuple = (0.38, 0.40)
    glass: tuple = (0.55, 0.26)
    peg: tuple = (0.19, 0.48)
    jitter: int = 0  # Seeds the cubes' offsets; 0 leaves them on the grid.


SEEDS = (Seed(), Seed(bin=(0.37, 0.42), glass=(0.57, 0.24), peg=(0.17, 0.49), jitter=1),
         Seed(bin=(0.40, 0.38), glass=(0.54, 0.22), peg=(0.20, 0.50), jitter=2))


def bearing(xy):
    v = np.array([xy[0], xy[1], 0.0])
    return v / np.linalg.norm(v)


def ice_names():
    return [f"{ICE_PREFIX}{k}" for k in range(CUBES)]


def _quat_y(a):
    return [float(np.cos(a / 2)), 0.0, float(np.sin(a / 2)), 0.0]


def command(gap_mm):
    """The gripper command that leaves gap_mm between the claws of the tongs held at GRASP."""
    tip = gap_mm / 2000 + CLAW_IN + TONG_T / 2
    half = HINGE_X + (tip - HINGE_X) * GRASP / TONG_L + RIB_OUT
    return float(np.interp(-half, [-h for h in PAD_HALF], PAD_CMD))


def cube_poses(seed):
    """(position, yaw) of each cube in the bin, far row first so that no cube is reached over."""
    back = bearing(seed.bin)
    side = np.array([-back[1], back[0], 0.0])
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
                              peg=(*seed.peg, PEG_Z), cubes=tuple(ice_names()),
                              cube_half=ICE_HALF)


def _tongs(spec, seed):
    import mujoco

    box, cap = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CAPSULE
    back = bearing(seed.peg)
    yaw = float(np.arctan2(back[1], back[0])) - np.pi / 2  # Body y along the approach.
    steel = [0.75, 0.76, 0.78, 1]
    t = spec.worldbody.add_body(name=TONG, pos=[*seed.peg, PEG_Z], quat=el.quat_of(el.rot_z(yaw)).tolist())
    t.add_freejoint(name=TONG)
    t.add_geom(name="tong_bend", type=box, size=[HINGE_X, TONG_W / 2, TONG_T / 2], mass=0.004, rgba=steel,
               friction=[0.3, 0.005, 0.0001])
    k_hinge, c_hinge = 2 * TIP_STIFFNESS * TONG_L ** 2, 2 * TIP_DAMPING * TONG_L ** 2
    for sign, name in zip((1, -1), ARM_JOINTS):
        arm = t.add_body(name=name, pos=[sign * HINGE_X, 0, 0], quat=_quat_y(-sign * FREE_ANGLE))
        arm.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], stiffness=k_hinge, damping=c_hinge)
        arm.add_geom(name=name + "_plate", type=box, size=[TONG_T / 2, TONG_W / 2, TONG_L / 2],
                     pos=[0, 0, -TONG_L / 2], mass=0.0151, rgba=steel, friction=[0.6, 0.005, 0.0001])
        # The rib is parallel to the pad when the arm stands RIB_ANGLE out, near where it holds a cube.
        arm.add_geom(name=name + "_rib", type=cap, size=[RIB_R, RIB_HALF, 0], pos=[sign * (RIB_OUT - RIB_R), 0, -GRASP],
                     quat=_quat_y(sign * RIB_ANGLE), mass=0.002, rgba=steel, friction=[0.6, 0.005, 0.0001], condim=4)
        arm.add_geom(name=name + "_lip", type=box, size=[LIP_OUT / 2, TONG_W / 2, TONG_T / 2],
                     pos=[sign * (TONG_T + LIP_OUT) / 2, 0, -(GRASP - LIP_ABOVE)], mass=0.0005, rgba=steel,
                     friction=[0.3, 0.005, 0.0001])
        for k, y in enumerate((-0.006, 0.0, 0.006)):
            arm.add_geom(name=f"{name}_claw{k}", type=cap, size=[CLAW_R, 0.0012, 0],
                         pos=[-sign * (CLAW_IN - CLAW_R - 0.0004), y, -TONG_L + 0.001], quat=_quat_y(np.pi / 2),
                         mass=0.0003, rgba=steel)
    spec.add_exclude(bodyname1=ARM_JOINTS[0], bodyname2=ARM_JOINTS[1])
    # The peg is a flat bar that passes under the bend from behind; on a round one the tongs went on swinging.
    # Its post stands clear of the fingers.
    q_peg = el.quat_of(np.column_stack([np.cross([0.0, 0.0, 1.0], back), [0.0, 0.0, 1.0], back])).tolist()
    mid = np.array([*seed.peg, PEG_Z - TONG_T / 2 - 0.0043]) + back * 0.021
    spec.worldbody.add_geom(name="peg", type=box, size=[0.0045, 0.004, 0.027], pos=mid.tolist(), quat=q_peg, rgba=steel)
    post = np.array([*seed.peg, 0.0]) + back * 0.050
    spec.worldbody.add_geom(name="peg_post", type=box, size=[0.006, 0.006, PEG_Z / 2],
                            pos=[post[0], post[1], PEG_Z / 2], quat=el.quat_of(el.rot_z(yaw)).tolist(), rgba=steel)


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
    _tongs(spec, seed)
    _glass(spec, seed)
    world.add_geom(name="serving_board", type=box, size=[0.06, 0.06, BOARD_TOP / 2], pos=[*seed.glass, BOARD_TOP / 2],
                   rgba=[0.3, 0.18, 0.1, 1])
    back = bearing(seed.bin)
    side = np.array([-back[1], back[0], 0.0])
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
    release_gap: float = OPEN_GAP  # mm; wider than the tongs' free gap lets them fall.
    squeeze_gap: float = SQUEEZE_GAP
    drop_offset: float = 0.0  # m past the glass's axis along the approach where the cubes are let go.
    cubes: int = CUBES
    hang_up: bool = True


class Expert(es.Expert):
    """Privileged scripted controller: take the tongs, move the cubes one by one, hang the tongs up, retreat, hold."""

    def __init__(self, model, seed=Seed(), variant=Variant()):
        self.kin = el._Kinematics(model)
        self.seed, self.variant = seed, variant

    def _grip(self, to, seconds):
        n = int(round(seconds / self.kin.dt))
        self.plan += [(self.q, self.g + (to - self.g) * (i + 1) / n) for i in range(n)]
        self.g = to

    def _move(self, tip, approach, seconds):
        """The tongs' tips to tip along a straight line, held as they sit in the jaws now."""
        mat = es.side_grasp(approach)
        self._line(np.asarray(tip) - mat @ self.tip, mat, seconds, self.g)

    def _measure(self, snap):
        t = snap.objects[TONG]
        p, m = self.kin.fk(snap.q)
        self.tip = m.T @ (t[:3] + el.mat_of(t[3:]) @ np.array([0, 0, -TONG_L]) - p)

    def reset(self, snap):
        self.integ, self.plan, self.q, self.g = np.zeros(6), [], np.array(snap.q), 60.0
        self.load = command(self.variant.release_gap)
        back = bearing(self.seed.peg)
        at, mat = np.array([*self.seed.peg, PEG_Z - GRASP]), es.side_grasp(back)
        self._hold(0.3, self.g)
        self._line(at - back * STAND_OFF, mat, 1.0, self.g)
        self._line(at, mat, 1.0, self.g)
        self._hold(0.2, self.g)
        self._grip(command(OPEN_GAP), 0.6)
        self._hold(0.2, self.g)
        self._line(at + [0, 0, 0.003], mat, 0.3, self.g)
        self._line(at - back * 0.065 + [0, 0, 0.003], mat, 0.9, self.g)
        self.k = 0
        self.plan.append(self._next)

    def _next(self, snap):
        if self.k == self.variant.cubes:
            return self._finish(snap)
        self.q = np.array(self.q)
        self._measure(snap)
        cube = snap.objects[f"{ICE_PREFIX}{self.k}"][:3].copy()
        back, out = bearing(self.seed.bin), bearing(self.seed.glass)
        high = BOARD_TOP + GLASS_H + 0.045
        self._move([cube[0], cube[1], high], back, 1.3)
        self._move([cube[0], cube[1], cube[2]], back, 1.0)
        self._grip(command(self.variant.squeeze_gap), 0.5)
        self._hold(0.15, self.g)
        self._move([cube[0], cube[1], high + 0.005], back, 0.9)
        drop = np.array([*self.seed.glass, 0.0]) + out * (self.variant.drop_offset + DROPS[self.k])
        self._move([drop[0], drop[1], high + 0.005], out, 1.4)
        self._move([drop[0], drop[1], BOARD_TOP + GLASS_H - 0.008], out, 0.6)
        self._grip(self.load, 0.35)
        self._hold(0.25, self.g)
        self._move([drop[0], drop[1], high], out, 0.6)
        self.k += 1
        self.plan.append(self._next)

    def _finish(self, snap):
        """Hangs the tongs back on the peg, by where the bend is now, and backs away."""
        if self.variant.hang_up:
            back = bearing(self.seed.peg)
            mat = es.side_grasp(back)
            p, m = self.kin.fk(snap.q)
            bend = m.T @ (snap.objects[TONG][:3] - p)
            hook = np.array([*self.seed.peg, PEG_Z + 0.003]) - mat @ bend
            self._line(hook - back * 0.065, mat, 1.8, self.g)
            self._line(hook, mat, 1.0, self.g)
            self._line(hook - [0, 0, 0.0035], mat, 0.5, self.g)
            self._grip(60.0, 0.6)
            self._hold(0.3, self.g)
            self._line(hook - back * STAND_OFF, mat, 1.0, self.g)
        self._hold(es.HOLD_S, self.g)


SECONDS = 75.0  # Longer than the expert's plan, which ends the run when it is done.


def plan_seconds(variant=Variant()):
    """How long the expert's whole plan lasts: taking the tongs, each cube, hanging up and holding still."""
    return 4.5 + 7.05 * variant.cubes + (5.2 if variant.hang_up else 0.0) + es.HOLD_S


def run(seed=Seed(), variant=Variant()):
    """Builds the scene for seed and runs the expert through harness.run; returns (model, episode)."""
    model = build(seed)
    # start_q stands back es.PRE + 0.03 from the cup it is given, so the point it gets lies that much past the start.
    ahead = np.array(seed.peg) + bearing(seed.peg)[:2] * (es.PRE + 0.03 - STAND_OFF)
    q0 = es.start_q(model, es.Seed(cup=tuple(ahead)))
    return model, harness.run(model, Expert(model, seed, variant), objects=[TONG, GLASS, *ice_names()],
                              joints=list(ARM_JOINTS), seconds=SECONDS, start_q=q0)


def verdict(seed, episode, variant=Variant()):
    """The judge's verdict on the whole of variant's plan.

    It is FAIL with "integrity" when the run ended in an error or its audit is not clean.
    """
    if episode.error is not None or not episode.audit.clean():
        return ice_judge.Verdict("FAIL", ["integrity"], {"error": episode.error, "audit": str(episode.audit)})
    return ice_judge.judge(episode.stream, episode.joints, episode.contacts, episode.load, geometry(seed),
                           episode.dt, plan_seconds(variant))


# name: (variant, the checks that must be among the failed ones)
CONTROLS = {
    "jaws_opened_wide": (Variant(release_gap=70.0, cubes=1, hang_up=False), {"tongs_held", "no_stray_contact"}),
    "cube_not_squeezed": (Variant(squeeze_gap=OPEN_GAP), {"taken", "delivered"}),
    "let_go_beside_the_glass": (Variant(drop_offset=0.09), {"delivered", "no_stray_contact"}),
    "two_cubes_short": (Variant(cubes=2), {"taken", "delivered"}),
    "tongs_not_hung_up": (Variant(hang_up=False), {"hung_up"}),
}


def control(name, seed=Seed()):
    """Runs one negative control; returns (episode, verdict)."""
    _, episode = run(seed, CONTROLS[name][0])
    return episode, verdict(seed, episode, CONTROLS[name][0])
