# SPDX-License-Identifier: Apache-2.0
"""The portafilter lock (#124): the UR5e with the 2F-85 locks a portafilter into a bayonet group head.

The scene is the task scene (gripper.task_spec()) plus:
- a group head: a collar wall, two helical retaining ledges with two entry notches between them and a chamfer under
  each ledge's inner edge, a rotation stop past each lock position, and a gasket on a spring that a motor can lower;
- the machine body behind the head and a holder cup beside it;
- a free portafilter with a rim, a basket, two lugs, a neck and a handle.

The lock is mechanical only.
The lugs pass up through the notches and the turn slides them up the ledges, which lifts the portafilter to its seat.
Then the machine's own motor lowers the gasket onto the rim, inside the head, so nothing outside moves.
A barista tightens with 15 to 25 N m, which a 2F-85 may not carry, so the robot only places and turns the portafilter
and the machine supplies the clamping force once it senses the portafilter in place.
Nothing but contact holds it: no weld or equality constraint touches the portafilter, and nothing writes its state.

The expert grasps the handle from the side with the jaws closing vertically, because a grasp from above lets the
handle pitch in the jaws.
The machine is turned YAW_OFF_DEG from facing the robot base, because facing it puts the wrist in a singularity
during the turn.
The arm's position servos have no gravity compensation, so the expert adds gravity feedforward and a slow integral
term to its position targets.
"""
from dataclasses import dataclass

import numpy as np

from expected import JOINTS

from . import gripper, harness, ik, lock_judge

PF = "portafilter"
HEAD_PREFIX = "head_"  # Every geom of the group head, so a judge can tell the head from anything else.
PF_PREFIX = "pf_"  # Every geom of the portafilter.

# Portafilter frame: origin at the centre of the rim top, z up, handle along +x, lugs along +y and -y.
# The body, the lugs and the gasket have measured sizes of E61 parts: a 73 mm body, two lugs 27 mm long and 6.5 mm
# high that reach 82.5 mm across and start 3.4 mm under the rim, a 73 x 57 mm gasket and a 74.7 mm group bore.
# The turn is the 40 degrees of EP 4789590 A1.
# The gasket's stiffness is an estimate from its hardness, and the motor behind it is this model's own.
RIM_SEGMENTS = 24
RIM_R, RIM_HALF = 0.0335, (0.0030, 0.0047, 0.002)
# Each lug is three boxes along an arc: radial, tangential and vertical half sizes.
LUG_OUT, LUG_SEGMENTS, LUG_STEP = 0.04125, 3, np.radians(13.0)
LUG_HALF = (0.0036, 0.0046, 0.00325)
LUG_R, LUG_Z = LUG_OUT - LUG_HALF[0], -0.0034 - LUG_HALF[2]
LUG_ANGLE = LUG_STEP + np.arctan2(LUG_HALF[1], LUG_OUT)  # Half the angle a lug spans.
BASKET_R, BASKET_HALF_H, BASKET_Z = 0.034, 0.016, -0.020
NECK_Z, HANDLE_X0, HANDLE_X1 = -0.029, 0.055, 0.175
HANDLE_H, HANDLE_W, HANDLE_Z = 0.030, 0.022, -0.033
FOOT_Z = -0.048  # m, the bottom of the foot.
# Head frame: origin at the centre of the gasket face, z up.
LEDGE_IN, LEDGE_OUT = 0.03735, 0.0475
# Each ledge is a helix that lifts the portafilter by RISE over the turn, and the lugs' faces have the same slope.
# At the lock angle it holds the rim at the head frame's origin, and nothing outside moves after that.
# The rise is an estimate, because no maker publishes the slope of its group.
RISE = 0.002  # m
LEDGE_H = 0.0055  # m, how thick a ledge is.
LEDGE_TOP = LUG_Z - LUG_HALF[2]  # m, the ledges' top under a lug's middle at the lock angle.
LEDGE_BOT = LEDGE_TOP - LEDGE_H
# The gasket gives: a plate on a spring, pressed onto the rim; 2000 N squeeze its 8 mm by 0.8 mm.
GASKET_K, GASKET_MASS, GASKET_TRAVEL = 2.5e6, 0.1, 0.0022  # N/m, kg, m
# The gasket's carrier slides down inside the head on its screw, from GASKET_CLEAR above the seated rim.
# The armature stands for the inertia of the drive behind each part.
GASKET_CLEAR = 0.0005  # m
CARRIER_TRAVEL, CARRIER_DAMPING, ARMATURE = 0.004, 4.0e4, 3.0  # m, N s/m, kg
CLAMP_JOINT, CLAMP_ACTUATOR, GASKET_JOINT = "gasket_carrier", "clamp", "gasket"
CLAMP_FORCE = 2000.0  # N
CLAMP_RAMP_S = 1.5  # The motor's force rises over this time.
SENSE_S = 0.2  # How long the machine must see the portafilter in place before it clamps.
# How close to the lock angle, to the gasket, to the axis and to level "in place" is.
SENSE_ANGLE, SENSE_DEPTH, SENSE_LATERAL, SENSE_TILT = np.radians(2.0), 0.0015, 0.001, np.radians(1.0)
# The centring ring under the gasket: a 45 degree lead-in and a short bore just wider than the rim's corners.
RING_BORE, RING_MOUTH, RING_BORE_H = 0.03735, 0.03885, 0.0006
# The parts that carry the clamping force meet stiffly, and only a step this short keeps 2000 N on them steady.
TIMESTEP = 0.0005  # s
TIGHT = dict(solref=[0.001, 1.0], solimp=[0.95, 0.99, 0.0005, 0.5, 2.0])
WALL_R = 0.0508
NOTCH_HALF = np.radians(22.0)
STOP_IN = 0.0390  # m, inside the lugs' path and outside the rim's.
STOP_MARGIN = np.radians(4.0)  # How far past the lock position the stop leaves the lugs.
# m, the chamfer's run inward and its rise, at 45 degrees.
# It ends above the neck, which passes under the ledges with its top 4 mm below them when the rim is seated.
CHAMFER = 0.003
CHAMFER_HALF_T = 0.001
STEEL = [0.2, 0.005, 0.0001]
METAL = [0.25, 0.005, 0.0001]
MU_GASKET = 0.3
MU_HANDLE = 0.5
HOLDER_SIDE = 0.22  # m, from the head axis to the holder, across the lock direction.
HOLDER_DROP = 0.11  # m, from the gasket face down to the portafilter's rim top in the holder.
MACHINE_BACK = 0.26  # m, from the head axis back to the machine body's centre.

ROT_DEG = 40.0  # The turn from the insert angle to the lock angle.
YAW_OFF_DEG = 40.0

# The reachable window the feasibility sweep found for the head: its distance from the base axis and its height.
WINDOW_R = (0.40, 0.63)
WINDOW_Z = (0.25, 0.35)


@dataclass(frozen=True)
class Seed:
    """One layout: where the head is and where the portafilter starts in its holder.

    The turn and the machine's yaw share a sign, so the handle swings toward the robot as it locks.
    """
    head: tuple = (0.0, 0.55, 0.25)  # m, the gasket face centre.
    yaw_off_deg: float = YAW_OFF_DEG
    holder_side_m: float = 0.0  # Holder shift along the head's side axis.
    holder_back_m: float = 0.0  # Holder shift along the lock direction, away from the robot.
    holder_yaw_deg: float = 0.0  # Portafilter and holder yaw from the insert angle.

    @property
    def rot(self):
        return float(np.copysign(np.radians(ROT_DEG), self.yaw_off_deg))


# The committed seeds: the head across the window, both turn directions, and offset and turned start poses.
SEEDS = (
    Seed(),
    Seed(head=(0.3, 0.4, 0.25), holder_side_m=0.015, holder_yaw_deg=6.0),
    Seed(head=(-0.3, 0.4, 0.35), yaw_off_deg=-YAW_OFF_DEG, holder_back_m=0.01, holder_yaw_deg=-6.0),
)


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def quat_of(mat):
    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(mat, dtype=float).reshape(9))
    return q


def mat_of(quat):
    import mujoco

    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(quat, dtype=float))
    return m.reshape(3, 3)


def helix(turned):
    """How far below its height at the lock angle the helix is, turned radians past the insert angle; never above 0."""
    return min(0.0, RISE * (turned / np.radians(ROT_DEG) - 1.0))


def _slope(sign):
    """A tilt about the radial axis that gives a box at the lugs' radius the helix's slope; sign is the turn's."""
    a = sign * np.arctan2(RISE, np.radians(ROT_DEG) * LUG_R)
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


@dataclass(frozen=True)
class Layout:
    centre: np.ndarray  # The gasket face centre.
    lock: float  # Handle yaw when locked: back toward the robot base, turned by the machine's yaw.
    insert: float  # Handle yaw at which the lugs pass the notches.
    side: np.ndarray  # Unit vector across the lock direction, in the table plane.
    back: np.ndarray  # Unit vector from the robot toward the machine, along the lock direction.


def layout(seed):
    c = np.array(seed.head, dtype=float)
    lock = float(np.arctan2(-c[1], -c[0]) + np.radians(seed.yaw_off_deg))
    back = -np.array([np.cos(lock), np.sin(lock), 0.0])
    side = np.array([-np.sin(lock), np.cos(lock), 0.0])
    return Layout(c, lock, lock - seed.rot, side, back)


def holder_pose(seed):
    """The portafilter's start pose in the holder: position and handle yaw."""
    lay = layout(seed)
    centre = lay.centre - HOLDER_SIDE * lay.side + seed.holder_side_m * lay.side + seed.holder_back_m * lay.back
    centre[2] = lay.centre[2] - HOLDER_DROP
    return centre, lay.insert + np.radians(seed.holder_yaw_deg)


def build(seed=Seed(), *, start=None):
    """The compiled scene; start = (position, handle yaw) puts the portafilter somewhere other than the holder."""
    import mujoco

    spec = gripper.task_spec()
    spec.option.timestep = TIMESTEP
    world = spec.worldbody
    box, cyl = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    lay = layout(seed)
    grey, brass = [0.55, 0.56, 0.58, 1], [0.7, 0.6, 0.3, 1]

    head = world.add_body(name="grouphead", pos=lay.centre.tolist())

    def part(name, **kw):
        kw.setdefault("friction", STEEL)
        kw.setdefault("rgba", grey)
        head.add_geom(name=HEAD_PREFIX + name, **kw)

    carrier = head.add_body(name="gasketcarrier", pos=[0, 0, GASKET_CLEAR], gravcomp=1.0, mass=0.1,
                            inertia=[1e-4, 1e-4, 1e-4], explicitinertial=True)
    carrier.add_joint(name=CLAMP_JOINT, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, -1], range=[0, CARRIER_TRAVEL],
                      limited=mujoco.mjtLimited.mjLIMITED_TRUE, damping=CARRIER_DAMPING, armature=ARMATURE)
    gasket = carrier.add_body(name="gasket", pos=[0, 0, 0], gravcomp=1.0)
    gasket.add_joint(name=GASKET_JOINT, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1], range=[0, GASKET_TRAVEL],
                     limited=mujoco.mjtLimited.mjLIMITED_TRUE, stiffness=GASKET_K,
                     damping=1.4 * np.sqrt(GASKET_K * ARMATURE), armature=ARMATURE)
    gasket.add_geom(name=HEAD_PREFIX + "gasket", type=box, size=[0.045, 0.045, 0.0015], pos=[0, 0, 0.0015],
                    rgba=[0.15, 0.15, 0.15, 1], friction=[MU_GASKET, 0.005, 0.0001], mass=GASKET_MASS, **TIGHT)
    motor = spec.add_actuator(name=CLAMP_ACTUATOR, target=CLAMP_JOINT, trntype=mujoco.mjtTrn.mjTRN_JOINT)
    motor.gainprm[0] = 1.0
    spec.add_exclude(bodyname1="grouphead", bodyname2="gasket")
    # The ring: for each side a plate at 45 degrees, mouth down, and the bore above it.
    lead = RING_MOUTH - RING_BORE
    for k in range(24):
        a = 2 * np.pi * k / 24
        half_w = RING_MOUTH * np.tan(np.pi / 24)
        out = np.array([np.cos(a), np.sin(a)])
        t = 0.001
        r, z = (RING_BORE + RING_MOUTH) / 2 + t / np.sqrt(2), -RING_BORE_H - lead / 2 + t / np.sqrt(2)
        part(f"ring_lead{k}", type=box, size=[lead / np.sqrt(2), half_w, t], pos=[*(r * out), z],
             quat=quat_of(rot_z(a) @ _rot_y(np.pi / 4)).tolist())
        part(f"ring_bore{k}", type=box, size=[0.001, half_w, RING_BORE_H / 2],
             pos=[*((RING_BORE + 0.001) * out), -RING_BORE_H / 2], quat=quat_of(rot_z(a)).tolist())
    part("housing", type=box, size=[0.06, 0.06, 0.05], pos=[0, 0, 0.056])
    # The collar wall, a ring of boxes from the ledges up to the gasket.
    for k in range(24):
        a = 2 * np.pi * k / 24
        part(f"wall{k}", type=box, size=[0.003, WALL_R * np.tan(np.pi / 24) + 0.001, -LEDGE_BOT / 2],
             pos=[WALL_R * np.cos(a), WALL_R * np.sin(a), LEDGE_BOT / 2], quat=quat_of(rot_z(a)).tolist())
    # Two ledges, each a run of 5 degree boxes from one notch edge to the next.
    rc, rh = (LEDGE_IN + LEDGE_OUT) / 2, (LEDGE_OUT - LEDGE_IN) / 2
    seg = np.radians(5.0)
    th = LEDGE_OUT * np.tan(seg / 2)
    for side, notch in enumerate((lay.insert + np.pi / 2, lay.insert - np.pi / 2)):
        edge = NOTCH_HALF + np.arcsin(th / LEDGE_IN)
        a0, a1 = notch + edge, notch + np.pi - edge
        angles = np.linspace(a0, a1, int(np.ceil((a1 - a0) / seg)) + 1)
        for k, a in enumerate(angles):
            # The helix climbs in the direction of the turn and ends, level, where the stop holds the lugs.
            turned = np.sign(seed.rot) * (a - notch) % np.pi
            climbing = turned < np.radians(ROT_DEG) + LUG_ANGLE + STOP_MARGIN
            dz = RISE * (min(turned, np.radians(ROT_DEG) + LUG_ANGLE + STOP_MARGIN) / np.radians(ROT_DEG) - 1.0)
            tilt = _slope(np.sign(seed.rot)) if climbing else np.eye(3)
            head.add_geom(name=f"{HEAD_PREFIX}ledge{side}_{k}", type=box, size=[rh, th, LEDGE_H / 2],
                          pos=[rc * np.cos(a), rc * np.sin(a), (LEDGE_TOP + LEDGE_BOT) / 2 + dz],
                          quat=quat_of(rot_z(a) @ tilt).tolist(), friction=STEEL, rgba=brass, **TIGHT)
            # A 45 degree chamfer under the ledge's inner edge, whose face runs from the edge down and outward.
            # It turns a rim that comes up off the axis back onto it.
            mid_r, mid_z = LEDGE_IN + CHAMFER / 2, LEDGE_BOT - CHAMFER / 2
            normal = np.array([1.0, 1.0]) / np.sqrt(2.0)
            cr, cz = mid_r + normal[0] * CHAMFER_HALF_T, mid_z + normal[1] * CHAMFER_HALF_T
            head.add_geom(name=f"{HEAD_PREFIX}chamfer{side}_{k}", type=box,
                          size=[CHAMFER / np.sqrt(2.0), th, CHAMFER_HALF_T],
                          pos=[cr * np.cos(a), cr * np.sin(a), cz + dz],
                          quat=quat_of(rot_z(a) @ tilt @ _rot_y(np.pi / 4)).tolist(), friction=STEEL, rgba=brass)
        # The rotation stop just past the lock position, between the ledge and the gasket.
        a = notch + seed.rot + np.sign(seed.rot) * (LUG_ANGLE + STOP_MARGIN + np.arcsin(0.003 / STOP_IN))
        r = (LEDGE_OUT + STOP_IN) / 2
        part(f"stop{side}", type=box, size=[(LEDGE_OUT - STOP_IN) / 2, 0.003, -LEDGE_TOP / 2],
             pos=[r * np.cos(a), r * np.sin(a), LEDGE_TOP / 2], quat=quat_of(rot_z(a)).tolist(),
             rgba=[0.8, 0.2, 0.2, 1])
    # The machine body behind the group head, away from the robot.
    mc = lay.centre + lay.back * MACHINE_BACK
    world.add_geom(name="machine", type=box, size=[0.19, 0.25, (lay.centre[2] + 0.30) / 2],
                   pos=[mc[0], mc[1], (lay.centre[2] + 0.30) / 2], quat=quat_of(rot_z(lay.lock)).tolist(),
                   rgba=[0.75, 0.75, 0.78, 1])

    # The holder: a square cup on a post, with a gap in one wall for the neck and a rest under the handle.
    h_pos, h_yaw = holder_pose(seed)
    floor_top = h_pos[2] + FOOT_Z
    hold = world.add_body(name="holder", pos=[h_pos[0], h_pos[1], 0.0], quat=quat_of(rot_z(h_yaw)).tolist())
    dark = [0.3, 0.3, 0.32, 1]
    hold.add_geom(name="holder_post", type=box, size=[0.04, 0.04, floor_top / 2], pos=[0, 0, floor_top / 2], rgba=dark)
    inner, t = 0.0365, 0.004
    wh = (h_pos[2] - 0.014 - floor_top) / 2
    wz = floor_top + wh
    for name, pos, size in (("n", [0, inner + t, wz], [inner + 2 * t, t, wh]),
                            ("s", [0, -inner - t, wz], [inner + 2 * t, t, wh]),
                            ("w", [-inner - t, 0, wz], [t, inner, wh]),
                            ("e1", [inner + t, 0.0245, wz], [t, 0.012, wh]),
                            ("e2", [inner + t, -0.0245, wz], [t, 0.012, wh])):
        hold.add_geom(name="holder_" + name, type=box, size=size, pos=pos, rgba=dark)
    rest_top = h_pos[2] + HANDLE_Z - HANDLE_H / 2
    hold.add_geom(name="holder_rest", type=box, size=[0.006, 0.012, rest_top / 2], pos=[0.169, 0, rest_top / 2],
                  rgba=dark)

    # The portafilter, a free body, 0.5 mm above its seat so it starts with no penetration.
    pf_pos, pf_yaw = (h_pos + np.array([0, 0, 0.0005]), h_yaw) if start is None else start
    pf = world.add_body(name=PF, pos=list(pf_pos), quat=quat_of(rot_z(pf_yaw)).tolist())
    pf.add_freejoint(name=PF)
    shiny = [0.8, 0.8, 0.82, 1]

    def piece(name, **kw):
        kw.setdefault("friction", METAL)
        pf.add_geom(name=PF_PREFIX + name, **kw)

    for k in range(RIM_SEGMENTS):
        a = 2 * np.pi * k / RIM_SEGMENTS
        piece(f"rim{k}", type=box, size=list(RIM_HALF), pos=[RIM_R * np.cos(a), RIM_R * np.sin(a), -RIM_HALF[2]],
              quat=quat_of(rot_z(a)).tolist(), mass=0.06 / RIM_SEGMENTS, rgba=shiny, **TIGHT)
    piece("basket", type=cyl, size=[BASKET_R, BASKET_HALF_H], pos=[0, 0, BASKET_Z], mass=0.25, rgba=shiny)
    for k in range(2):
        for j in range(LUG_SEGMENTS):
            off = LUG_STEP * (j - (LUG_SEGMENTS - 1) / 2)
            a = np.pi / 2 + k * np.pi + off
            z = LUG_Z + np.sign(seed.rot) * RISE * off / np.radians(ROT_DEG)
            piece(f"lug{k}_{j}", type=box, size=list(LUG_HALF), pos=[LUG_R * np.cos(a), LUG_R * np.sin(a), z],
                  quat=quat_of(rot_z(a) @ _slope(np.sign(seed.rot))).tolist(), mass=0.01, rgba=shiny, **TIGHT)
    piece("foot", type=box, size=[0.02, 0.02, 0.006], pos=[0, 0, FOOT_Z + 0.006], mass=0.06, rgba=shiny)
    piece("neck", type=box, size=[0.014, 0.009, 0.006], pos=[0.041, 0, NECK_Z], mass=0.03,
          rgba=[0.2, 0.2, 0.22, 1])
    piece("handle", type=box, size=[(HANDLE_X1 - HANDLE_X0) / 2, HANDLE_W / 2, HANDLE_H / 2],
          pos=[(HANDLE_X0 + HANDLE_X1) / 2, 0, HANDLE_Z], mass=0.09, friction=[MU_HANDLE, 0.005, 0.0001],
          rgba=[0.2, 0.2, 0.22, 1])
    return spec.compile()


# The side grasp, in the portafilter frame: across the handle at GRASP_X from the axis, jaws closing vertically.
GRASP_X = 0.115
ENTRY = 0.0005  # m above the foot of the helix where the expert starts the turn, so the lugs clear the ledges' ends.
RIDE = 0.0002  # m below the helix where it then holds the handle, so the ledges carry the lugs up.
PRE_INSERT = 0.05  # m below the gasket face where the expert lines the basket up with the axis.
NEAR = 0.018  # m below the gasket face where it sets the basket straight again, the lugs still under the notches.
TURN_S = 2.0
CLAMP_WAIT_S = SENSE_S + CLAMP_RAMP_S + 0.4  # The arm holds still while the machine senses and clamps.
CONTROL_DT = 0.002  # s, the period of the expert's commands; each is held over the shorter physics steps.
RETREAT = 0.03  # m back along the approach after the jaws open.
SIDEWAYS = 0.05  # m then along the handle, away from the machine.
HOLD_S = 3.0  # The expert's last phase: the arm holds still, clear of the portafilter.
KI = 8.0  # 1/s, the integral gain on the joint error.
INTEGRAL_MAX = 0.02  # rad
STEP_MAX = 0.2  # rad, the largest joint change between two planned steps; more means the IK jumped branches.


def grasp_in_pf(rot):
    """The pinch pose in the portafilter frame for the side grasp.

    The approach comes from the side the handle swings toward, so the fingers push the handle through the turn.
    """
    sgn = -np.sign(rot)
    z, y = np.array([0.0, sgn, 0.0]), np.array([0.0, 0.0, 1.0])
    return np.array([GRASP_X, 0.0, HANDLE_Z]), np.column_stack([np.cross(y, z), y, z])


def _nearest(model, q, ref):
    """q with each joint moved by whole turns to lie as close to ref as its range allows."""
    out = np.array(q, dtype=float)
    for i, joint in enumerate(JOINTS):
        lo, hi = model.joint(joint).range
        for k in (-2, -1, 1, 2):
            moved = q[i] + k * 2 * np.pi
            if lo <= moved <= hi and abs(moved - ref[i]) < abs(out[i] - ref[i]):
                out[i] = moved
    return out


class _Kinematics:
    """IK, forward kinematics and gravity on a private MjData of the task model."""

    def __init__(self, model):
        import mujoco

        self.model = model
        self.data = mujoco.MjData(model)
        self.adrs = [model.jnt_qposadr[model.joint(j).id] for j in JOINTS]
        self.dofs = [model.jnt_dofadr[model.joint(j).id] for j in JOINTS]
        self.site = model.site(gripper.PINCH_SITE).id
        self.kp = np.array([model.actuator_gainprm[model.actuator(a).id][0] for a in harness.ARM_ACTUATORS])
        # The servo's damping over its stiffness: how far the arm trails a moving target, per unit of speed.
        self.lag = np.array([-model.actuator_biasprm[model.actuator(a).id][2] for a in harness.ARM_ACTUATORS]) / self.kp
        self.dt = CONTROL_DT

    def fk(self, q):
        import mujoco

        self.data.qpos[self.adrs] = q
        mujoco.mj_kinematics(self.model, self.data)
        return self.data.site_xpos[self.site].copy(), self.data.site_xmat[self.site].reshape(3, 3).copy()

    def solve(self, pos, mat, q0):
        return _nearest(self.model, ik.solve(self.model, pos, mat, q0, iters=600), q0)

    def gravity(self, q):
        """The joint torques that hold the arm still at q."""
        import mujoco

        self.data.qpos[self.adrs] = q
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        return self.data.qfrc_bias[self.dofs].copy()

    def line(self, q0, pos1, mat1, seconds):
        """Pinch on a straight line with a slerped orientation, solved at every step."""
        import mujoco

        pos0, mat0 = self.fk(q0)
        n = max(1, int(round(seconds / self.dt)))
        rv = ik._rotation_error(mat0, mat1)
        ang = np.linalg.norm(rv)
        out, q = [], np.array(q0, dtype=float)
        for i in range(1, n + 1):
            s = i / n
            u = s * s * (3 - 2 * s)
            m = mat0
            if ang > 1e-9:
                quat, m3 = np.zeros(4), np.zeros(9)
                mujoco.mju_axisAngle2Quat(quat, rv / ang, ang * u)
                mujoco.mju_quat2Mat(m3, quat)
                m = m3.reshape(3, 3) @ mat0
            q = self._step(q, self.solve(pos0 + (pos1 - pos0) * u, m, q))
            out.append(q)
        return out

    def arc(self, q0, axis, pf_pos, pf_mat, g_pos, g_mat, angle, seconds, height):
        """The portafilter turned about the vertical axis through axis by angle, with the grasp carried along.

        height gives the portafilter's height after each amount of turn.
        """
        n = max(1, int(round(seconds / self.dt)))
        out, q = [], np.array(q0, dtype=float)
        pivot = np.array([axis[0], axis[1], 0.0])
        for i in range(1, n + 1):
            s = i / n
            turned = angle * s * s * (3 - 2 * s)
            r = rot_z(turned)
            pos = pivot + r @ (pf_pos - pivot)
            pos[2] = height(abs(turned))
            mat = r @ pf_mat
            q = self._step(q, self.solve(pos + mat @ g_pos, mat @ g_mat, q))
            out.append(q)
        return out

    @staticmethod
    def _step(q, q_new):
        if np.abs(q_new - q).max() > STEP_MAX:
            raise ik.Unreachable(float(np.abs(q_new - q).max()))
        return q_new


@dataclass(frozen=True)
class Variant:
    """A change to the expert, for the negative controls."""
    turn: bool = True  # False releases at the insert angle.
    keep_closed: bool = False  # True never opens the jaws and never retreats.


class Expert:
    """Privileged scripted controller: grasp, lift, carry, align, insert, turn, release, retreat, hold.

    It replans from the measured portafilter pose: after the lift, with the grasp as it actually sits in the
    jaws, and under the head, to put the basket back on the axis before the push up.
    """

    def __init__(self, model, seed=Seed(), variant=Variant()):
        self.kin = _Kinematics(model)
        self.seed, self.variant = seed, variant
        self.every = int(round(CONTROL_DT / model.opt.timestep))
        self.lay = layout(seed)

    def reset(self, snap):
        self.integ = np.zeros(6)
        self.plan = []
        self.step = 0
        self.ki = KI
        self.q = np.array(snap.q)
        self.last = np.array(snap.q)
        self.g_pos, self.g_mat = grasp_in_pf(self.seed.rot)
        pf_pos, pf_mat = snap.objects[PF][:3], mat_of(snap.objects[PF][3:])
        pos, mat = pf_pos + pf_mat @ self.g_pos, pf_mat @ self.g_mat
        self._hold(0.3, gripper.OPEN)
        self._add(self.kin.line(self.q, pos, mat, 1.0), gripper.OPEN)
        self._hold(0.4, gripper.OPEN)
        self._hold(1.0, gripper.CLOSED)
        self._add(self.kin.line(self.q, pos + np.array([0, 0, HOLDER_DROP - 0.05]), mat, 1.0), gripper.CLOSED)
        self._hold(0.3, gripper.CLOSED)
        self.plan.append(self._to_head)

    def _add(self, qs, grip):
        self.plan += [(q, grip) for q in qs]
        self.q = qs[-1]

    def _hold(self, seconds, grip):
        self.plan += [(self.q, grip)] * int(round(seconds / self.kin.dt))

    def _to_head(self, snap):
        # The grasp as measured in the portafilter frame after the lift.
        pf_pos, pf_mat = snap.objects[PF][:3], mat_of(snap.objects[PF][3:])
        pin_pos, pin_mat = self.kin.fk(snap.q)
        self.g_pos, self.g_mat = pf_mat.T @ (pin_pos - pf_pos), pf_mat.T @ pin_mat
        c, ins = self.lay.centre, rot_z(self.lay.insert)
        self.q = np.array(snap.q)
        pre = np.array([c[0], c[1], c[2] - PRE_INSERT])
        up = np.array([pf_pos[0], pf_pos[1], pre[2]])
        self._add(self.kin.line(self.q, up + ins @ self.g_pos, ins @ self.g_mat, 0.8), gripper.CLOSED)
        self._add(self.kin.line(self.q, pre + ins @ self.g_pos, ins @ self.g_mat, 1.6), gripper.CLOSED)
        self._hold(0.8, gripper.CLOSED)
        self.err = np.zeros(3)
        self.plan += [self._centre, self._centre, self._insert]

    def _centre(self, snap):
        """Moves the basket onto the axis by what is still missing, measured with the arm at rest."""
        c, ins = self.lay.centre, rot_z(self.lay.insert)
        self.err += np.array([c[0] - snap.objects[PF][0], c[1] - snap.objects[PF][1], 0.0])
        pre = np.array([c[0], c[1], c[2] - PRE_INSERT]) + self.err
        rest = self.plan
        self.plan = []
        self._add(self.kin.line(self.q, pre + ins @ self.g_pos, ins @ self.g_mat, 0.4), gripper.CLOSED)
        self._hold(0.6, gripper.CLOSED)
        self.plan += rest

    def _insert(self, snap):
        """Up to just under the head, where the basket is set straight once more before it goes in."""
        c, ins = self.lay.centre, rot_z(self.lay.insert)
        near = np.array([c[0], c[1], c[2] - NEAR]) + self.err
        self._add(self.kin.line(self.q, near + ins @ self.g_pos, ins @ self.g_mat, 1.2), gripper.CLOSED)
        self._hold(0.4, gripper.CLOSED)
        self.plan += [self._straighten, self._push]

    def _straighten(self, snap):
        """Takes the grasp as it now sits in the jaws, because the handle creeps in them on the way up."""
        pf_pos, pf_mat = snap.objects[PF][:3], mat_of(snap.objects[PF][3:])
        pin_pos, pin_mat = self.kin.fk(snap.q)
        self.g_pos, self.g_mat = pf_mat.T @ (pin_pos - pf_pos), pf_mat.T @ pin_mat
        c, ins = self.lay.centre, rot_z(self.lay.insert)
        near = np.array([c[0], c[1], c[2] - NEAR])
        rest, self.plan = self.plan, []
        self._add(self.kin.line(self.q, near + ins @ self.g_pos, ins @ self.g_mat, 0.5), gripper.CLOSED)
        self._hold(0.4, gripper.CLOSED)
        self.plan += rest

    def _push(self, snap):
        c, ins = self.lay.centre, rot_z(self.lay.insert)
        entry = helix(0.0) + ENTRY
        top = np.array([c[0], c[1], c[2] + entry])
        self._add(self.kin.line(self.q, top + ins @ self.g_pos, ins @ self.g_mat, 1.0), gripper.CLOSED)
        self._hold(0.3, gripper.CLOSED)
        if self.variant.turn:
            self._add(self.kin.arc(self.q, c, top, ins, self.g_pos, self.g_mat, self.seed.rot, TURN_S,
                                   lambda turned: c[2] + max(entry, helix(turned) - RIDE)),
                      gripper.CLOSED)
            self._hold(0.2, gripper.CLOSED)
            self.plan.append(self._yield)
            self._hold(CLAMP_WAIT_S, gripper.CLOSED)
        if self.variant.keep_closed:
            self._hold(0.8 + 1.3 + HOLD_S, gripper.CLOSED)
            return
        self._hold(0.8, gripper.OPEN)
        self.plan.append(self._resume)
        pos, mat = self.kin.fk(self.q)
        back = pos - mat[:, 2] * RETREAT
        self._add(self.kin.line(self.q, back, mat, 0.6), gripper.OPEN)
        # Outward along the handle: the grasp's x axis points that way or back at the head, depending on the turn.
        out = mat[:, 0] * np.sign(self.seed.rot)
        self._add(self.kin.line(self.q, back + out * SIDEWAYS, mat, 0.7), gripper.OPEN)
        self._hold(HOLD_S, gripper.OPEN)

    def _yield(self, snap):
        """Stops the integral while the machine clamps, so the arm does not push back ever harder."""
        self.ki = 0.0

    def _resume(self, snap):
        self.ki = KI

    def act(self, snap):
        if self.step % self.every == 0:
            self.command = self._next(snap)
        self.step += 1
        return self.command

    def _next(self, snap):
        while self.plan and callable(self.plan[0]):
            self.plan.pop(0)(snap)
        if not self.plan:
            return None
        q, grip = self.plan.pop(0)
        return self._compensate(np.asarray(q), snap), grip

    def _compensate(self, q, snap):
        """Gravity and velocity feedforward through the position target, plus a slow, bounded integral on the error."""
        speed = (q - self.last) / self.kin.dt
        self.last = q
        self.integ = np.clip(self.integ + (q - snap.q) * self.kin.dt * self.ki, -INTEGRAL_MAX, INTEGRAL_MAX)
        return q + self.kin.gravity(q) / self.kin.kp + self.kin.lag * speed + self.integ


ROBOT_BODIES = ("base", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link",
                "wrist_3_link")


def _robot_touches(model, q):
    """True if the arm or gripper at posture q is within 5 mm of anything else."""
    import mujoco

    data = mujoco.MjData(model)
    data.qpos[[model.jnt_qposadr[model.joint(j).id] for j in JOINTS]] = q
    mujoco.mj_forward(model, data)

    def robot(g):
        return model.body(model.geom_bodyid[g]).name in ROBOT_BODIES or gripper.is_gripper_geom(model, g)

    return any(robot(c.geom1) != robot(c.geom2) and c.dist < 0.005 for c in data.contact[:data.ncon])


def start_q(model, seed=Seed()):
    """An elbow-up posture 7 cm back from the grasp along the approach, the best conditioned of a set of IK seeds."""
    import mujoco

    pf_pos, pf_yaw = holder_pose(seed)
    pf_mat = rot_z(pf_yaw)
    g_pos, g_mat = grasp_in_pf(seed.rot)
    mat = pf_mat @ g_mat
    pos = pf_pos + pf_mat @ g_pos - mat[:, 2] * 0.07
    kin = _Kinematics(model)
    pan = np.arctan2(pos[1], pos[0])
    best = None
    for dp in (-np.pi, 0.0):
        for w1 in (-1.5708, -3.1416, 0.0, 1.5708):
            for lift in (-1.5708, -1.0, -2.2):
                for w2 in (-1.5708, 1.5708):
                    for el in (1.5708, -1.5708):
                        try:
                            q = ik.solve(model, pos, mat, np.array([pan + dp, lift, el, w1, w2, 0.0]))
                        except ik.Unreachable:
                            continue
                        if _robot_touches(model, q):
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


class Still:
    """Holds the arm where it starts, gripper open."""

    def reset(self, snap):
        self.q = np.array(snap.q)

    def act(self, snap):
        return self.q, gripper.OPEN


class Machine:
    """The espresso machine's own controller: it clamps once it has seen the portafilter in place for SENSE_S.

    It knows the portafilter's pose, as a pair of switches in the head would tell it, and nothing about the robot.
    """

    def __init__(self, seed=Seed(), force=CLAMP_FORCE):
        self.lay, self.force = layout(seed), force
        self.reset()

    def reset(self):
        """Forgets the last episode: nothing seen, the motor off."""
        self.seen = self.since = None

    def act(self, t, objects):
        pose = objects[PF]
        mat = mat_of(pose[3:])
        off = (np.arctan2(mat[1, 0], mat[0, 0]) - self.lay.lock + np.pi) % (2 * np.pi) - np.pi
        aside = np.linalg.norm(pose[:2] - self.lay.centre[:2])
        placed = (abs(off) <= SENSE_ANGLE and abs(pose[2] - self.lay.centre[2]) <= SENSE_DEPTH
                  and aside <= SENSE_LATERAL and np.arccos(np.clip(mat[2, 2], -1.0, 1.0)) <= SENSE_TILT)
        if self.since is None:
            self.seen = (t if self.seen is None else self.seen) if placed else None
            if self.seen is not None and t - self.seen >= SENSE_S:
                self.since = t
        ramp = 0.0 if self.since is None else min(1.0, (t - self.since) / CLAMP_RAMP_S)
        return {CLAMP_ACTUATOR: self.force * ramp}


def head(seed=Seed()):
    """The head geometry the judge needs."""
    lay = layout(seed)
    return lock_judge.Head(tuple(lay.centre), lay.insert, lay.lock, HEAD_PREFIX, PF_PREFIX, GASKET_K)


SECONDS = 24.0  # Longer than the expert's plan, which ends the run when it is done.
STILL_SECONDS = 4.0  # Long enough for the clamp and then the judge's hold.


def run(seed=Seed(), variant=Variant(), *, start=None, still=False, force=CLAMP_FORCE):
    """Builds the scene for seed and runs the expert, or Still, through harness.run; returns (model, episode)."""
    model = build(seed, start=start)
    q0 = start_q(model, seed)
    ctl, seconds = (Still(), STILL_SECONDS) if still else (Expert(model, seed, variant), SECONDS)
    return model, harness.run(model, ctl, objects=[PF], seconds=seconds, start_q=q0, joints=[GASKET_JOINT, CLAMP_JOINT],
                              machine=Machine(seed, force))


def verdict(seed, episode):
    return lock_judge.judge(episode.stream[PF], episode.contacts, episode.joints[GASKET_JOINT], episode.load,
                            head(seed), episode.dt)


def _on_floor_under_the_head(seed):
    lay = layout(seed)
    return np.array([lay.centre[0], lay.centre[1], -FOOT_Z + 0.0005]), lay.lock


def _just_above_the_ledges(seed):
    # At the lock angle the lugs rest on the ledges with the rim level with the head frame's origin.
    lay = layout(seed)
    return lay.centre + np.array([0.0, 0.0, 0.0001]), lay.lock


# name: (run arguments, the conditions that must be among the failed ones)
CONTROLS = {
    # Turned to the lock angle, but resting on the floor under the head instead of in it.
    "locked_outside_the_head": (dict(start=_on_floor_under_the_head, still=True), {"inserted", "locked"}),
    # Pushed into the head and let go at the insert angle, so the lugs drop back out through the notches.
    "inserted_not_turned": (dict(variant=Variant(turn=False)), {"kept_in", "locked"}),
    # Inserted and turned but never let go: the pose is right and the gripper holds it there.
    "held_by_the_gripper": (dict(variant=Variant(keep_closed=True)), {"released"}),
    # The machine's motor is dead: the same motion ends at the lock angle, but nothing clamps the portafilter.
    # It sits at its seat on the ledges, but loose.
    "motor_off": (dict(force=0.0), {"tight", "clamped"}),
    # Spawned inside the head at the lock angle and dropped onto the ledges: it rests there, never inserted.
    "dropped_onto_the_ledges": (dict(start=_just_above_the_ledges, still=True), {"started_outside", "inserted"}),
}


def control(name, seed=Seed()):
    """Runs one negative control; returns (episode, verdict)."""
    kwargs = dict(CONTROLS[name][0])
    if callable(kwargs.get("start")):
        kwargs["start"] = kwargs["start"](seed)
    _, episode = run(seed, **kwargs)
    return episode, verdict(seed, episode)
