# SPDX-License-Identifier: Apache-2.0
"""Brew and serve (#126): the UR5e with the 2F-85 puts a cup under the spout, presses brew and serves the cup.

The scene is the task scene (gripper.task_spec()) plus:
- a machine with a shot tube above a raised drip tray, and a brew button on its front face;
- a free cup on a raised stand beside the machine, and a pick-up board on a raised pass shelf;
- espresso as SHOTS free spheres resting in the tube on a gate plate.

The button and the gate plate are one body on one spring-returned slide joint.
Pushing the button slides the plate out from under the tube, so the spheres fall only while the button is held in.
Nothing scripted opens the gate, and nothing writes the state of the cup or the spheres.

The expert grasps the cup from the side with the jaws closing horizontally, because the tube sits above the cup
and a grasp from above would put the gripper into it.
"""
from dataclasses import dataclass

import numpy as np

from expected import JOINTS

from . import espresso_lock as el
from . import gripper, harness, ik, serve_judge

CUP = "cup"
SHOT_PREFIX = "shot_"
BUTTON_JOINT = "brew_button"
CUP_PREFIX = "cup_"  # Every geom of the cup.
BOARD_GEOM = "pickup_board"

# Cup frame: origin at the centre of the outside of its base, z up.
CUP_R, CUP_H, CUP_WALL, CUP_BASE = 0.032, 0.090, 0.003, 0.010
CUP_SEGMENTS = 16
CUP_GRASP_Z = 0.050  # m, the pinch height above the cup's base.
PLAT_Z = 0.17  # m, the top of the drip tray, the cup stand and the pass shelf.
BOARD_HALF = (0.075, 0.060, 0.006)  # The board's half sizes: across, along the approach, thick.
BOARD_TOP = PLAT_Z + 2 * BOARD_HALF[2]

# Shot tube: a square tube above the spout whose bottom is closed by the gate plate at rest.
TUBE_IN, TUBE_WALL = 0.0070, 0.0015
TUBE_BOTTOM, TUBE_TOP = 0.290, 0.365
SHOTS, SHOT_R, SHOT_MASS = 24, 0.0028, 0.0015
GATE_HALF = (0.0105, 0.0105, 0.0015)  # Along back, across, thick.
# The front face of the machine, from the spout axis along back, and the button on it.
FACE_BACK = 0.055
BUTTON_SIDE, BUTTON_Z = 0.11, 0.30
CAP_HALF = (0.010, 0.013, 0.013)  # Along back, across, up.
BUTTON_TRAVEL = 0.022  # m, the joint's range.
BUTTON_STIFFNESS = 80.0  # N/m
BUTTON_DAMPING = 2.0
GATE_OPEN_AT = GATE_HALF[0] + TUBE_IN  # m of travel at which the plate no longer covers any of the tube.
GATE_CLOSED_TO = GATE_HALF[0] - TUBE_IN  # m of travel up to which the plate still covers all of the tube.

STEEL = [0.4, 0.005, 0.0001]
# The default contact time constant (0.02 s) lets a shot landing at 1.5 m/s sink about 3 cm, through the cup's floor.
# 0.004 s is two physics steps, the stiffest MuJoCo keeps stable.
HARD = [0.004, 1.0]
CERAMIC = [0.8, 0.005, 0.0001]


@dataclass(frozen=True)
class Seed:
    """One layout, in the table plane: the spout axis, the cup's start and the board's centre."""
    spout: tuple = (0.0, 0.58)
    cup: tuple = (-0.34, 0.40)
    board: tuple = (0.40, 0.30)
    cup_yaw_deg: float = 0.0


SEEDS = (
    Seed(),
    Seed(spout=(0.12, 0.56), cup=(-0.30, 0.44), board=(0.44, 0.20), cup_yaw_deg=20.0),
    Seed(spout=(-0.10, 0.60), cup=(-0.40, 0.38), board=(0.34, 0.36), cup_yaw_deg=-15.0),
)


@dataclass(frozen=True)
class Layout:
    spout: np.ndarray  # (x, y) of the tube's axis.
    back: np.ndarray  # Unit vector in the table plane from the robot base toward the spout.
    side: np.ndarray  # Unit vector across back, to the left seen from the robot.
    cup: np.ndarray
    board: np.ndarray


def layout(seed):
    s = np.array(seed.spout, dtype=float)
    back = np.array([*s / np.linalg.norm(s), 0.0])
    side = np.array([-back[1], back[0], 0.0])
    return Layout(s, back, side, np.array(seed.cup, dtype=float), np.array(seed.board, dtype=float))


def button_rest(seed):
    """The world position of the centre of the button cap's front face with the button out."""
    lay = layout(seed)
    face = np.array([*lay.spout, BUTTON_Z]) + lay.back * FACE_BACK + lay.side * BUTTON_SIDE
    return face - lay.back * 2 * CAP_HALF[0]


def geometry(seed=Seed()):
    """The fixed geometry the judge needs."""
    lay = layout(seed)
    return serve_judge.Geometry(
        spout=tuple(lay.spout), board=tuple(lay.board), plat_z=PLAT_Z, board_top=BOARD_TOP,
        cup_inner_r=CUP_R - CUP_WALL, cup_floor=CUP_BASE, cup_rim=CUP_H, cup_prefix=CUP_PREFIX,
        start=tuple(lay.cup), open_travel=GATE_OPEN_AT, close_travel=GATE_CLOSED_TO)


def build(seed=Seed(), *, cup_start=None):
    """The compiled scene; cup_start = (x, y, yaw) puts the cup somewhere other than its stand."""
    import mujoco

    spec = gripper.task_spec()
    world = spec.worldbody
    box, cyl, sph = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_SPHERE
    lay = layout(seed)
    yaw = float(np.arctan2(lay.back[1], lay.back[0]))
    q_back = el.quat_of(el.rot_z(yaw)).tolist()  # Body x along back, y along side.
    steel, dark = [0.72, 0.73, 0.75, 1], [0.2, 0.2, 0.22, 1]
    sx, sy = lay.spout

    # The drip tray the cup stands on under the spout, and the machine body behind it.
    world.add_geom(name="drip_tray", type=box, size=[0.07, 0.07, PLAT_Z / 2], pos=[sx, sy, PLAT_Z / 2],
                   quat=q_back, rgba=dark, friction=STEEL, contype=3, conaffinity=3)
    body_c = np.array([sx, sy, 0.0]) + lay.back * (FACE_BACK + 0.18)
    world.add_geom(name="machine_body", type=box, size=[0.18, 0.26, 0.24], pos=[body_c[0], body_c[1], 0.24],
                   quat=q_back, rgba=steel)
    # The group housing over the tube is drawn only; the tube and the plate carry the contacts.
    hc = np.array([sx, sy, 0.0]) + lay.back * (FACE_BACK / 2 - 0.01)
    world.add_geom(name="housing", type=box, size=[FACE_BACK / 2 + 0.01, 0.05, 0.04],
                   pos=[hc[0], hc[1], TUBE_TOP + 0.005], quat=q_back, rgba=steel, contype=0, conaffinity=0)
    tube = world.add_body(name="shot_tube", pos=[sx, sy, 0.0], quat=q_back)
    mid, half_h = (TUBE_BOTTOM + TUBE_TOP) / 2, (TUBE_TOP - TUBE_BOTTOM) / 2
    o = TUBE_IN + TUBE_WALL / 2
    for name, pos, size in (("f", [-o, 0, mid], [TUBE_WALL / 2, o + TUBE_WALL / 2, half_h]),
                            ("b", [o, 0, mid], [TUBE_WALL / 2, o + TUBE_WALL / 2, half_h]),
                            ("l", [0, o, mid], [TUBE_IN, TUBE_WALL / 2, half_h]),
                            ("r", [0, -o, mid], [TUBE_IN, TUBE_WALL / 2, half_h])):
        tube.add_geom(name="tube_" + name, type=box, size=size, pos=pos, rgba=steel, friction=STEEL, contype=3,
                      conaffinity=3)

    # The button and the gate plate: one body, pushed along back against a spring.
    rest = button_rest(seed)
    btn = world.add_body(name="brew_button", pos=rest.tolist(), quat=q_back)
    btn.add_joint(name=BUTTON_JOINT, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], range=[0, BUTTON_TRAVEL],
                  limited=mujoco.mjtLimited.mjLIMITED_TRUE, stiffness=BUTTON_STIFFNESS, damping=BUTTON_DAMPING,
                  springref=0.0)
    btn.add_geom(name="button_cap", type=box, size=list(CAP_HALF), pos=[CAP_HALF[0], 0, 0],
                 rgba=[0.15, 0.55, 0.25, 1], mass=0.02, friction=STEEL)
    # The plate, expressed in the button's frame: under the tube's bottom, centred on its axis at rest.
    plate_w = np.array([sx, sy, TUBE_BOTTOM - GATE_HALF[2] - 0.0005]) - rest
    plate = np.array([plate_w @ lay.back, plate_w @ lay.side, plate_w[2]])
    btn.add_geom(name="gate_plate", type=box, size=list(GATE_HALF), pos=plate.tolist(), rgba=steel, mass=0.01,
                 friction=[0.2, 0.005, 0.0001], contype=2, conaffinity=2)

    # The cup stand, the pass shelf and the board; no fixed geom takes the cup prefix, which the judge reads.
    for name, (x, y) in (("stand", lay.cup), ("pass_shelf", lay.board)):
        world.add_geom(name=name, type=box, size=[0.06, 0.06, PLAT_Z / 2], pos=[x, y, PLAT_Z / 2], rgba=dark,
                       friction=STEEL, contype=3, conaffinity=3)
    b_yaw = float(np.arctan2(lay.board[1], lay.board[0]))
    world.add_geom(name=BOARD_GEOM, type=box, size=list(BOARD_HALF),
                   pos=[lay.board[0], lay.board[1], PLAT_Z + BOARD_HALF[2]],
                   quat=el.quat_of(el.rot_z(b_yaw + np.pi / 2)).tolist(), rgba=[0.45, 0.3, 0.18, 1],
                   friction=CERAMIC, contype=3, conaffinity=3)

    # The cup, a free body, 0.5 mm above the stand.
    cx, cy, cyaw = (*lay.cup, np.radians(seed.cup_yaw_deg)) if cup_start is None else cup_start
    cup = world.add_body(name=CUP, pos=[cx, cy, PLAT_Z + 0.0005], quat=el.quat_of(el.rot_z(cyaw)).tolist())
    cup.add_freejoint(name=CUP)
    glass = [0.85, 0.9, 0.95, 0.5]
    cup.add_geom(name=CUP_PREFIX + "base", type=cyl, size=[CUP_R, CUP_BASE / 2], pos=[0, 0, CUP_BASE / 2],
                 mass=0.08, rgba=glass, friction=CERAMIC, contype=3, conaffinity=3)
    # Two boxes inside the base: sphere-box contact is exact, and the cylinder alone let falling shots through.
    for k, a in enumerate((0.0, np.pi / 4)):
        cup.add_geom(name=f"{CUP_PREFIX}floor{k}", type=box, size=[0.0225, 0.0225, CUP_BASE / 2],
                     pos=[0, 0, CUP_BASE / 2], quat=el.quat_of(el.rot_z(a)).tolist(), mass=0.01, rgba=glass,
                     friction=CERAMIC, contype=3, conaffinity=3, solref=HARD)
    rm = CUP_R - CUP_WALL / 2
    for k in range(CUP_SEGMENTS):
        a = 2 * np.pi * k / CUP_SEGMENTS
        cup.add_geom(name=f"{CUP_PREFIX}wall{k}", type=box,
                     size=[CUP_WALL / 2, CUP_R * np.tan(np.pi / CUP_SEGMENTS) + 0.0005, (CUP_H - CUP_BASE) / 2],
                     pos=[rm * np.cos(a), rm * np.sin(a), CUP_BASE + (CUP_H - CUP_BASE) / 2],
                     quat=el.quat_of(el.rot_z(a)).tolist(), mass=0.006, rgba=glass, friction=CERAMIC,
                     contype=3, conaffinity=3)

    # The shots, stacked two by two in the tube on the plate; they touch only each other, the tube, the plate and
    # the cup (contype 2), so they cannot jam the arm.
    pitch = 2 * SHOT_R + 0.0004
    k = 0
    for layer in range(SHOTS // 4):
        for i in (-0.5, 0.5):
            for j in (-0.5, 0.5):
                p = (np.array([sx, sy, 0.0]) + lay.back * i * pitch + lay.side * j * pitch
                     + np.array([0, 0, TUBE_BOTTOM + SHOT_R + 0.0003 + layer * pitch]))
                shot = world.add_body(name=f"{SHOT_PREFIX}{k:02d}", pos=p.tolist())
                shot.add_freejoint(name=f"{SHOT_PREFIX}{k:02d}")
                shot.add_geom(name=f"{SHOT_PREFIX}{k:02d}", type=sph, size=[SHOT_R, 0, 0], mass=SHOT_MASS,
                              rgba=[0.25, 0.12, 0.05, 1], friction=[0.1, 0.005, 0.0001], contype=2,
                              conaffinity=2, solref=HARD)
                k += 1
    # The cap slides into the machine's front face, so the button never touches the fixed scene.
    spec.add_exclude(bodyname1="world", bodyname2="brew_button")
    # The floor catches a spilled shot (contact bit 2) as well as everything else.
    floor = spec.geom("floor")
    floor.contype, floor.conaffinity = 3, 3
    return spec.compile()


def shot_names():
    return [f"{SHOT_PREFIX}{k:02d}" for k in range(SHOTS)]


def side_grasp(approach):
    """The pinch orientation for a side grasp along the horizontal unit vector approach, jaws closing across it."""
    z = np.asarray(approach, dtype=float)
    y = np.cross([0.0, 0.0, 1.0], z)
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])


def _tilted(mat, deg):
    """mat turned about its own y axis (the jaws' closing axis) by deg."""
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return mat @ np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


PRE = 0.10  # m the pinch stands back along the approach before going in.
LIFT = 0.012  # m the cup is carried above a surface.
# m the brewed cup is lifted off the tray; its rim then clears the gate plate by about 5 mm.
CARRY_LIFT = 0.018
PRESS_IN = 0.024  # m the pinch goes past the button's rest face.
PRESS_S = 3.0  # How long the expert holds the button in.
DRAIN_S = 1.0  # How long it waits for the last shots to land.
HOLD_S = 3.0  # The expert's last phase: the arm holds still, clear of the cup.


@dataclass(frozen=True)
class Variant:
    """A change to the expert, for the negative controls."""
    place_offset: float = 0.0  # m along side from the spout where the cup is put down.
    press: bool = True  # False skips the button.
    carry_tilt_deg: float = 0.0  # The cup's tilt while it is carried to the board.
    serve_offset: float = 0.0  # m along the board approach past the board's centre where the cup is put down.


class Expert:
    """Privileged scripted controller: grasp, place under the spout, press, regrasp, carry, serve, retreat, hold.

    It replans from the measured cup pose after each grasp, with the grasp as it actually sits in the jaws.
    """

    def __init__(self, model, seed=Seed(), variant=Variant()):
        self.kin = el._Kinematics(model)
        self.seed, self.variant = seed, variant
        self.lay = layout(seed)

    # -- plan helpers
    def _add(self, qs, grip):
        self.plan += [(q, grip) for q in qs]
        self.q = qs[-1]

    def _hold(self, seconds, grip):
        self.plan += [(self.q, grip)] * int(round(seconds / self.kin.dt))

    def _line(self, pos, mat, seconds, grip):
        self._add(self.kin.line(self.q, np.asarray(pos, dtype=float), mat, seconds), grip)

    def _cup_pose(self, snap):
        c = snap.objects[CUP]
        return c[:3].copy(), el.mat_of(c[3:])

    def _measure_grasp(self, snap):
        c_pos, c_mat = self._cup_pose(snap)
        p_pos, p_mat = self.kin.fk(snap.q)
        self.g_pos, self.g_mat = c_mat.T @ (p_pos - c_pos), c_mat.T @ p_mat

    def _pinch_for(self, cup_pos, cup_mat):
        return cup_pos + cup_mat @ self.g_pos, cup_mat @ self.g_mat

    def _approach_grasp(self, cup_xy, base_z, approach, seconds=1.2):
        mat = side_grasp(approach)
        at = np.array([cup_xy[0], cup_xy[1], base_z + CUP_GRASP_Z])
        self._line(at - approach * PRE, mat, seconds, gripper.OPEN)
        self._line(at, mat, 0.9, gripper.OPEN)
        self._hold(0.3, gripper.OPEN)
        self._hold(1.0, gripper.CLOSED)

    # -- phases
    def reset(self, snap):
        self.integ = np.zeros(6)
        self.plan = []
        self.q = np.array(snap.q)
        c_pos, _ = self._cup_pose(snap)
        approach = np.array([*c_pos[:2] / np.linalg.norm(c_pos[:2]), 0.0])
        self._hold(0.3, gripper.OPEN)
        self._approach_grasp(c_pos[:2], c_pos[2], approach)
        p, m = self.kin.fk(self.q)
        self._line(p + np.array([0, 0, 0.03]), m, 0.6, gripper.CLOSED)
        self._hold(0.2, gripper.CLOSED)
        self.plan.append(self._to_spout)

    def _to_spout(self, snap):
        self._measure_grasp(snap)
        self.q = np.array(snap.q)
        lay = self.lay
        # The cup keeps the yaw it has in the jaws; only the approach direction turns to back.
        turn = el.rot_z(float(np.arctan2(lay.back[1], lay.back[0]))
                        - float(np.arctan2(*(self.kin.fk(snap.q)[1][:2, 2][::-1]))))
        c_pos, c_mat = self._cup_pose(snap)
        c_mat = turn @ c_mat
        target = np.array([*lay.spout, PLAT_Z + 0.0015]) + lay.side * self.variant.place_offset
        front = target - lay.back * 0.14 + np.array([0, 0, LIFT])
        self._line(self._pinch_for(front, c_mat)[0], self._pinch_for(front, c_mat)[1], 1.8, gripper.CLOSED)
        above = target + np.array([0, 0, LIFT])
        self._line(*self._pinch_for(above, c_mat), 1.4, gripper.CLOSED)
        self._line(*self._pinch_for(target, c_mat), 0.6, gripper.CLOSED)
        self._hold(0.3, gripper.CLOSED)
        self._hold(0.7, gripper.OPEN)
        p, m = self.kin.fk(self.q)
        self._line(p - lay.back * PRE, m, 0.8, gripper.OPEN)
        self.plan.append(self._press)

    def _press(self, snap):
        lay = self.lay
        self.q = np.array(snap.q)
        if self.variant.press:
            mat = side_grasp(lay.back)
            face = button_rest(self.seed)
            self._line(face - lay.back * 0.06, mat, 1.2, gripper.CLOSED)
            self._hold(0.6, gripper.CLOSED)
            self._line(face + lay.back * PRESS_IN, mat, 0.8, gripper.CLOSED)
            self._hold(PRESS_S, gripper.CLOSED)
            self._line(face - lay.back * 0.06, mat, 0.6, gripper.CLOSED)
        else:
            self._hold(1.2 + 0.6 + 0.8 + PRESS_S + 0.6, gripper.CLOSED)
        self._hold(DRAIN_S, gripper.OPEN)
        self.plan.append(self._regrasp)

    def _regrasp(self, snap):
        self.q = np.array(snap.q)
        c_pos, _ = self._cup_pose(snap)
        self._approach_grasp(c_pos[:2], c_pos[2], self.lay.back, seconds=1.4)
        p, m = self.kin.fk(self.q)
        self._line(p + np.array([0, 0, CARRY_LIFT]), m, 0.6, gripper.CLOSED)
        self._hold(0.2, gripper.CLOSED)
        self.plan.append(self._serve)

    def _serve(self, snap):
        """Across to above the board, the approach turning from back to the board's bearing, then down."""
        self._measure_grasp(snap)
        self.q = np.array(snap.q)
        lay = self.lay
        b = lay.board
        approach = np.array([*b / np.linalg.norm(b), 0.0])
        c_pos, c_mat = self._cup_pose(snap)
        turn = el.rot_z(float(np.arctan2(approach[1], approach[0])) - float(np.arctan2(lay.back[1], lay.back[0])))
        c_mat = turn @ c_mat
        target = np.array([b[0], b[1], BOARD_TOP + 0.0015]) + approach * self.variant.serve_offset
        above = target + np.array([0, 0, 0.03])
        if self.variant.carry_tilt_deg:
            mid = (c_pos + above) / 2 + np.array([0, 0, 0.06])
            pos, mat = self._pinch_for(mid, c_mat)
            self._line(pos, _tilted(mat, self.variant.carry_tilt_deg), 1.6, gripper.CLOSED)
        self._line(*self._pinch_for(above, c_mat), 2.4, gripper.CLOSED)
        self._line(*self._pinch_for(target + np.array([0, 0, 0.004]), c_mat), 0.9, gripper.CLOSED)
        self._line(*self._pinch_for(target, c_mat), 0.4, gripper.CLOSED)
        self._hold(0.3, gripper.CLOSED)
        self._hold(0.7, gripper.OPEN)
        p, m = self.kin.fk(self.q)
        self._line(p - approach * 0.06 + np.array([0, 0, 0.06]), m, 1.0, gripper.OPEN)
        self._hold(HOLD_S, gripper.OPEN)

    def act(self, snap):
        while self.plan and callable(self.plan[0]):
            self.plan.pop(0)(snap)
        if not self.plan:
            return None
        q, grip = self.plan.pop(0)
        return self._compensate(np.asarray(q), snap), grip

    def _compensate(self, q, snap):
        self.integ = np.clip(self.integ + (q - snap.q) * self.kin.dt * el.KI, -el.INTEGRAL_MAX, el.INTEGRAL_MAX)
        return q + self.kin.gravity(q) / self.kin.kp + self.integ


def start_q(model, seed=Seed()):
    """An elbow-up posture back from the first grasp along its approach, the best conditioned of several IK seeds."""
    import mujoco

    lay = layout(seed)
    approach = np.array([*lay.cup / np.linalg.norm(lay.cup), 0.0])
    mat = side_grasp(approach)
    pos = np.array([lay.cup[0], lay.cup[1], PLAT_Z + CUP_GRASP_Z]) - approach * (PRE + 0.03)
    kin = el._Kinematics(model)
    pan = np.arctan2(pos[1], pos[0])
    best = None
    for dp in (-np.pi, 0.0):
        for w1 in (-1.5708, -3.1416, 0.0, 1.5708):
            for lift in (-1.5708, -1.0, -2.2):
                for w2 in (-1.5708, 1.5708):
                    for elb in (1.5708, -1.5708):
                        try:
                            q = ik.solve(model, pos, mat, np.array([pan + dp, lift, elb, w1, w2, 0.0]))
                        except ik.Unreachable:
                            continue
                        if el._robot_touches(model, q):
                            continue
                        kin.fk(q)
                        mujoco.mj_comPos(model, kin.data)
                        jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
                        mujoco.mj_jacSite(model, kin.data, jp, jr, kin.site)
                        sv = np.linalg.svd(np.vstack([jp[:, kin.dofs], jr[:, kin.dofs]]), compute_uv=False).min()
                        elbow_up = kin.data.xpos[model.body("forearm_link").id][2] > 0.3
                        score = sv + (1.0 if elbow_up else 0.0)
                        if best is None or score > best[0]:
                            best = (score, q)
    if best is None:
        raise ik.Unreachable(np.inf)
    return best[1]


SECONDS = 40.0  # Longer than the expert's plan, which ends the run when it is done.


def run(seed=Seed(), variant=Variant()):
    """Builds the scene for seed and runs the expert through harness.run; returns (model, episode)."""
    model = build(seed)
    q0 = start_q(model, seed)
    return model, harness.run(model, Expert(model, seed, variant), objects=[CUP, *shot_names()],
                              joints=[BUTTON_JOINT], seconds=SECONDS, start_q=q0)


def verdict(seed, episode):
    """The judge's verdict, or FAIL with "integrity" when the run ended in an error or its audit is not clean."""
    if episode.error is not None or not episode.audit.clean():
        return serve_judge.Verdict("FAIL", ["integrity"], {"error": episode.error, "audit": str(episode.audit)})
    return serve_judge.judge(episode.stream[CUP], {n: episode.stream[n] for n in shot_names()},
                             episode.joints[BUTTON_JOINT], episode.contacts, geometry(seed), episode.dt)


# name: (variant, the stages that must be among the failed ones)
CONTROLS = {
    "cup_beside_the_spout": (Variant(place_offset=0.05), {"placed", "brewed"}),
    "never_pressed": (Variant(press=False), {"pressed", "brewed"}),
    "tipped_on_the_way": (Variant(carry_tilt_deg=80.0), {"carried"}),
    "left_off_the_board": (Variant(serve_offset=0.13), {"served"}),
}


def control(name, seed=Seed()):
    """Runs one negative control; returns (episode, verdict)."""
    _, episode = run(seed, CONTROLS[name][0])
    return episode, verdict(seed, episode)
