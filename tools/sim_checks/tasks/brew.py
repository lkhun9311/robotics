# SPDX-License-Identifier: Apache-2.0
"""Press brew: the UR5e with the 2F-85 presses the machine's brew button and espresso runs into a small cup.

The scene is the task scene (gripper.task_spec()) plus:
- an espresso machine with a locked portafilter, a drip tray and a momentary brew button on its front panel;
- a free espresso cup that already stands on the tray under the spout;
- the espresso as SHOTS free spheres, stored inside the machine.

The button and the valve are separate parts.
The button travels BUTTON_TRAVEL against its own spring and carries nothing.
The Machine reads only the button's position, and one press past the switch point starts one timed shot.
It opens the valve under the store, runs its pump for the dose and closes the valve by itself.
The pump is a metering plate that slides out from under the spheres at a constant speed, so they drop one by one
into a funnel, through the open valve and out of the spout.
Nothing writes the state of the button, the cup or the spheres.
"""
from dataclasses import dataclass, field

import numpy as np

from . import brew_judge
from . import espresso_lock as el
from . import gripper, harness, ik
from .espresso_serve import side_grasp

CUP, CUP_PREFIX, SHOT_PREFIX = "cup", "cup_", "shot_"
BUTTON_JOINT, BUTTON_GEOM = brew_judge.BUTTON_JOINT, "button_cap"
VALVE_JOINT, PUMP_JOINT = brew_judge.VALVE_JOINT, "pump"  # Each actuator has the name of its joint.
FAULT_ACTUATOR = "button_motor"  # Only in the scene of a negative control.

# The button: diameter, travel and force as quoted in the tool dimensions note (19 to 22 mm, 1.8 mm, 3 to 6 N).
BUTTON_R, BUTTON_TRAVEL = 0.010, 0.0018  # m
SWITCH_AT = 0.0012  # m of travel at which the switch makes; our assumption.
SWITCH_FORCE, PRELOAD = 4.5, 3.0  # N at the switch point, and N with the button out; the preload is our assumption.
BUTTON_K = (SWITCH_FORCE - PRELOAD) / SWITCH_AT  # N/m
REARM_AT = 0.0006  # m of travel below which the switch is released; our assumption.
BUTTON_PROUD = 0.005  # m the cap stands out of the panel; our assumption.
STOP_GIVE = 6.35e-6  # m the preload presses the cap into its stop, so that the button rests at a travel of zero.
BUTTON_MASS, BUTTON_DAMPING = 0.03, 25.0  # kg and N s/m; our assumption.

# The machine: the spout stands 90 mm above the tray, whose top is about 145 mm above the counter.
TRAY_Z, SPOUT_CLEAR = 0.145, 0.090
SPOUT_Z = TRAY_Z + SPOUT_CLEAR
FACE_BACK = 0.055  # m from the spout axis back to the front panel; our assumption.
HOUSING_BOTTOM, HOUSING_TOP = 0.300, 0.345
PF_R, PF_BACK = 0.0365, 0.1785  # The portafilter's radius, and how far its handle's end is from its axis.

# The espresso cup: a stoneware cup without a handle, about 93 ml to the brim.
# It is the cup that the pouring task takes from here, and every size of it is our assumption.
CUP_R_TOP, CUP_R_BOTTOM, CUP_H, CUP_WALL, CUP_BASE = 0.031, 0.024, 0.058, 0.004, 0.006
CUP_MASS = 0.13
CUP_SEGMENTS = 16

# The espresso: 36 g as spheres whose packed bulk, at a packing of 0.6, fills the 36 ml that 36 g of drink fills.
# So one sphere is denser than the drink, and the level in the cup is about right.
SHOT_NX, SHOT_NY = 10, 12
SHOTS = SHOT_NX * SHOT_NY
SHOT_MASS, SHOT_R = 0.036 / SHOTS, 0.0035
DOSE_S = 25.0  # s the valve stays open; a real shot takes 22 to 30 s.

# The store inside the housing: one layer of cells on the metering plate, above a funnel and the valve plate.
PITCH, CELL_WALL = 0.0081, 0.0009
CELL_Z, CELL_H = 0.3088, 0.007
PLATE_TOP, PLATE_T = 0.3085, 0.0015
HOLE = 0.007  # m, half the width of the funnel's hole and of the spout's bore.
FUNNEL_Z, FUNNEL_TOP = 0.266, 0.306
VALVE_Z, VALVE_HALF, VALVE_TRAVEL = 0.264, (0.0095, 0.0095, 0.0015), 0.019
VALVE_OPEN_AT, VALVE_CLOSED_TO = VALVE_HALF[0] + HOLE, VALVE_HALF[0] - HOLE
SKEW = 1.0 / SHOT_NY  # The plate's edge runs at this slope across the rows, so it frees one sphere at a time.
PUMP_START = -0.0465  # m, where the plate's edge starts along back, in front of the first row.
PUMP_TRAVEL = 0.095
PUMP_LEAD, PUMP_TAIL = 0.3, 1.2  # s the valve is open before the pump starts and after it ends.
MIN_DOSE_S = 4.0  # A shorter dose would push the spheres through the funnel faster than one by one.

STEEL = [0.4, 0.005, 0.0001]
SLIPPERY = [0.05, 0.005, 0.0001]
CERAMIC = [0.6, 0.005, 0.0001]
HARD = [0.004, 1.0]  # Two physics steps, so a falling sphere does not sink through the cup's floor.


@dataclass(frozen=True)
class Seed:
    """One layout: the spout axis in the table plane, the machine's turn, the button on the panel and the cup."""
    spout: tuple = (0.0, 0.58)
    button_side: float = 0.13  # m from the spout axis along the panel, to the left seen from the robot.
    button_z: float = 0.40
    cup_offset: tuple = (0.0, 0.0)  # m of the cup's axis from the spout's, along back and along side.
    yaw_deg: float = 0.0  # The machine's turn about the spout, counterclockwise from above; at 0 it faces the robot.
    panel: float = FACE_BACK  # m from the spout axis back to the front panel.
    jaws_up: bool = False  # True turns the gripper so that its jaws close vertically, which makes it narrow sideways.
    tray_z: float = TRAY_Z  # The height of the drip tray's top.
    spout_z: float = SPOUT_Z  # The height of the spout's tip; the portafilter, the valve and the store hang above it.
    housing: bool = True  # False leaves the box around the store away, for a seed whose fittings take its place.
    fittings: tuple = ()  # Parts of the machine's outside: (name, kind, (back, side, up), sizes, lean in degrees).


SEEDS = (
    Seed(),
    Seed(spout=(0.10, 0.56), button_side=-0.13, button_z=0.42, cup_offset=(0.004, -0.003)),
    Seed(spout=(-0.08, 0.60), button_side=0.15, button_z=0.385, cup_offset=(-0.003, 0.005)),
)

# The rendered café, from its build script: the machine turned by 40 degrees with its front panel 70 mm behind the
# spout, and the brew button in the place of the right-hand switch, 85 mm beside the spout and 390 mm up.
# The clip shows the café's heights, so its tray's grate and its spout's tip are where the café draws them, and what
# hangs on the spout here moves along.
# That leaves 157.5 mm under the spout, more than the 74 to 144 mm of the sourced machines.
# The café's group head stands beside the button, so the press depends on it; it, its lever and the parts on the
# panel take the place of this scene's housing.
# The body is as high as the café's cup rail.
CAFE = Seed(
    spout=(0.0, 0.55), yaw_deg=40.0, button_side=-0.085, button_z=0.390, panel=0.070, jaws_up=True,
    tray_z=0.0445, spout_z=0.202, housing=False,
    fittings=(("head_collar", "cylinder", (0.0, 0.0, 0.2523), (0.0605, 0.0198), 0.0),
              ("head_flange", "cylinder", (0.0, 0.0, 0.2783), (0.0662, 0.0062), 0.0),
              ("head_neck", "cylinder", (0.0, 0.0, 0.3153), (0.0585, 0.0308), 0.0),
              ("dome_low", "cylinder", (0.0, 0.0, 0.3481), (0.0548, 0.0020), 0.0),
              ("dome_mid", "cylinder", (0.0, 0.0, 0.359), (0.042, 0.009), 0.0),
              ("dome_top", "cylinder", (0.0, 0.0, 0.3775), (0.036, 0.0095), 0.0),
              ("cam", "box", (0.0, 0.0, 0.390), (0.012, 0.016, 0.008), 0.0),
              ("lever", "capsule", (-0.020, 0.0, 0.4195), (0.0045, 0.034), -36.0),
              ("lever_ball", "sphere", (-0.0447, 0.0, 0.4535), (0.012,), 0.0),
              ("gauge", "cylinder", (0.0635, 0.0, 0.432), (0.0365, 0.0065), 90.0),
              ("knob_steam", "cylinder", (0.0555, -0.165, 0.425), (0.020, 0.0145), 90.0),
              ("knob_water", "cylinder", (0.0555, 0.165, 0.425), (0.020, 0.0145), 90.0),
              ("indicator", "cylinder", (0.068, -0.120, 0.390), (0.0045, 0.003), 90.0),
              ("switch_left", "box", (0.0665, 0.085, 0.390), (0.0035, 0.011, 0.009), 0.0),
              ("top", "box", (0.260, 0.0, 0.5345), (0.190, 0.250, 0.0545), 0.0)))


@dataclass(frozen=True)
class Variant:
    """A change to the expert, the machine or the scene, for the negative controls."""
    press: bool = True  # False keeps the arm in front of the panel.
    press_in: float = 0.0015  # m the fingertips go past the button's rest face.
    press_side: float = 0.0  # m beside the button's axis where the fingertips go in.
    release: bool = True  # False keeps the button pressed to the end.
    retreat: bool = True  # False stops 15 mm in front of the button.
    fault: str = ""  # A fault of the machine: "early", "dead", "stuck_open" or "self_press".
    cup_shift: float = 0.0  # m along side that the cup starts away from its place.
    cup_push: float = 0.0  # N along side on the cup for 0.3 s while the espresso runs.


@dataclass(frozen=True)
class Layout:
    spout: np.ndarray
    back: np.ndarray  # Unit vector in the table plane into the machine's front; with no turn, from the robot base.
    side: np.ndarray  # Unit vector across back, to the left seen from the robot.
    button: np.ndarray  # The centre of the cap's front face with the button out.
    cup: np.ndarray  # The centre of the cup's underside.


def layout(seed, variant=Variant()):
    s = np.array([*seed.spout, 0.0])
    back = el.rot_z(np.radians(seed.yaw_deg)) @ (s / np.linalg.norm(s))
    side = np.array([-back[1], back[0], 0.0])
    up = np.array([0.0, 0.0, 1.0])
    button = s + back * (seed.panel - BUTTON_PROUD) + side * seed.button_side + up * seed.button_z
    cup = s + back * seed.cup_offset[0] + side * (seed.cup_offset[1] + variant.cup_shift) + up * seed.tray_z
    return Layout(s, back, side, button, cup)


def geometry(seed=Seed(), dose_s=DOSE_S):
    """The fixed geometry the judge needs."""
    lay = layout(seed)
    drop = CUP_BASE / CUP_H * (CUP_R_TOP - CUP_R_BOTTOM)
    return brew_judge.Geometry(
        cup=tuple(lay.cup), cup_floor=CUP_BASE, cup_rim=CUP_H, cup_r_floor=CUP_R_BOTTOM + drop - CUP_WALL,
        cup_r_rim=CUP_R_TOP - CUP_WALL, cup_prefix=CUP_PREFIX, tray_geom="drip_tray", shot_prefix=SHOT_PREFIX,
        spout_z=seed.spout_z, store_z=PLATE_TOP + SHOT_R + seed.spout_z - SPOUT_Z, button_geom=BUTTON_GEOM,
        switch_at=SWITCH_AT, valve_open=VALVE_OPEN_AT, valve_closed=VALVE_CLOSED_TO, dose_s=dose_s,
        shots=SHOTS, shot_r=SHOT_R, spout=tuple(lay.spout[:2]), bore=HOLE, button=tuple(lay.button),
        button_axis=tuple(lay.back), button_travel=BUTTON_TRAVEL, valve_travel=VALVE_TRAVEL)


def shot_names():
    return [f"{SHOT_PREFIX}{k:03d}" for k in range(SHOTS)]


def _rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def build(seed=Seed(), variant=Variant(), *, shots=True):
    """The compiled scene; without shots it is the same scene minus the espresso, whose coordinates come last."""
    import mujoco

    spec = gripper.task_spec()
    world = spec.worldbody
    box, cyl = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    capsule, sphere = mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_SPHERE
    lay = layout(seed, variant)
    turn = np.column_stack([lay.back, lay.side, [0.0, 0.0, 1.0]])  # Scene axes: x along back, y along side.
    steel, dark, hidden = [0.72, 0.73, 0.75, 1], [0.2, 0.2, 0.22, 1], [0.5, 0.5, 0.6, 0.25]

    hang = np.array([0.0, 0.0, seed.spout_z - SPOUT_Z])  # How far all that hangs on the spout is moved up.

    def fixed(name, kind, pos, size, bits, rgba, mat=np.eye(3), friction=STEEL, by=hang):
        # Bit 1 meets the robot and bit 2 meets the espresso.
        world.add_geom(name=name, type=kind, size=size, pos=(lay.spout + by + turn @ np.array(pos)).tolist(),
                       quat=el.quat_of(turn @ mat).tolist(), rgba=rgba, friction=friction, contype=bits,
                       conaffinity=bits, solref=HARD if bits == 2 else [0.02, 1.0])

    still = np.zeros(3)  # For what stands on the counter and does not hang on the spout.
    lying = _rot_y(np.pi / 2)  # A cylinder's axis turned from up to along back.
    fixed("drip_tray", box, [-0.03, 0, seed.tray_z / 2], [0.09, 0.10, seed.tray_z / 2], 3, dark, by=still)
    fixed("machine_body", box, [seed.panel + 0.18, 0, 0.24], [0.18, 0.26, 0.24], 1, steel, by=still)
    if seed.housing:
        fixed("machine_housing", box, [0, 0, (HOUSING_BOTTOM + HOUSING_TOP) / 2],
              [FACE_BACK, FACE_BACK, (HOUSING_TOP - HOUSING_BOTTOM) / 2], 1, steel)
    fixed("machine_portafilter", cyl, [0, 0, 0.281], [PF_R, 0.019, 0], 1, steel)
    fixed("machine_handle", capsule, [-(PF_R + PF_BACK) / 2, 0, 0.281], [0.0148, (PF_BACK - PF_R) / 2 - 0.0148, 0], 1,
          dark, lying)

    kinds = {"box": box, "cylinder": cyl, "capsule": capsule, "sphere": sphere}
    for name, kind, pos, size, lean_deg in seed.fittings:
        fixed("machine_" + name, kinds[kind], pos, [*size, 0, 0][:3], 1, steel, _rot_y(np.radians(lean_deg)),
              by=still)

    # The spout, a square tube below the valve.
    mid, half, wall = (SPOUT_Z + 0.262) / 2, (0.262 - SPOUT_Z) / 2, 0.001
    for name, pos, size in (("f", [-HOLE - wall, 0], [wall, HOLE + 2 * wall]), ("b", [HOLE + wall, 0], [wall, HOLE]),
                            ("l", [0, HOLE + wall], [HOLE + 2 * wall, wall]),
                            ("r", [0, -HOLE - wall], [HOLE + 2 * wall, wall])):
        fixed("spout_" + name, box, [*pos, mid], [*size, half], 3, steel, friction=SLIPPERY)
    # The funnel: four plates whose inner faces slope down to the hole.
    for k in range(4):
        reach = 0.044 if k % 2 == 0 else 0.052
        slope = np.arctan2(FUNNEL_TOP - FUNNEL_Z, reach - HOLE)
        length, a = np.hypot(FUNNEL_TOP - FUNNEL_Z, reach - HOLE), k * np.pi / 2
        out, up = np.array([np.cos(slope), 0, np.sin(slope)]), np.array([-np.sin(slope), 0, np.cos(slope)])
        centre = np.array([HOLE, 0, FUNNEL_Z]) + out * length / 2 - up * 0.001
        fixed(f"funnel_{k}", box, el.rot_z(a) @ centre, [length / 2, 0.055, 0.001], 2, hidden,
              el.rot_z(a) @ _rot_y(-slope), SLIPPERY)
    # The cells' walls.
    half_x, half_y, z = SHOT_NX * PITCH / 2, SHOT_NY * PITCH / 2, CELL_Z + CELL_H / 2
    for i in range(SHOT_NX + 1):
        fixed(f"cell_x{i}", box, [i * PITCH - half_x, 0, z], [CELL_WALL / 2, half_y, CELL_H / 2], 2, hidden,
              friction=SLIPPERY)
    for j in range(SHOT_NY + 1):
        fixed(f"cell_y{j}", box, [0, j * PITCH - half_y, z], [half_x, CELL_WALL / 2, CELL_H / 2], 2, hidden,
              friction=SLIPPERY)

    def slider(name, pos, **joint):
        body = world.add_body(name=name, pos=pos.tolist(), quat=el.quat_of(turn).tolist())
        body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0],
                       limited=mujoco.mjtLimited.mjLIMITED_TRUE, **joint)
        # The sliding parts run in slots of the machine, so they never touch the fixed scene.
        spec.add_exclude(bodyname1="world", bodyname2=name)
        return body

    # The button: a cap on its own spring, with nothing else on it.
    # Its contact is stiff, overdamped and has priority, because a softer one let the light cap chatter against the
    # fingertips.
    # Its stops are overdamped, because critically damped ones let the preload buzz the light cap by 0.26 mm.
    button = slider("brew_button", lay.button, range=[STOP_GIVE, BUTTON_TRAVEL], stiffness=BUTTON_K,
                    springref=-PRELOAD / BUTTON_K, damping=BUTTON_DAMPING, solref_limit=[0.004, 2.0],
                    solimp_limit=[0.999, 0.9999, 0.0001, 0.5, 2])
    button.add_geom(name=BUTTON_GEOM, type=cyl, size=[BUTTON_R, 0.006, 0], pos=[0.006, 0, 0],
                    quat=el.quat_of(lying).tolist(), rgba=[0.15, 0.55, 0.25, 1], mass=BUTTON_MASS, friction=STEEL,
                    priority=2, solref=[0.004, 2.0])
    # The valve's plate under the funnel, and the pump's metering plate under the cells.
    valve = slider(VALVE_JOINT, lay.spout + hang + [0, 0, VALVE_Z], range=[0, VALVE_TRAVEL], damping=40.0)
    valve.add_geom(name="valve_plate", type=box, size=list(VALVE_HALF), rgba=dark, mass=0.05, friction=SLIPPERY,
                   contype=2, conaffinity=2, solref=HARD)
    pump = slider(PUMP_JOINT, lay.spout + hang + [0, 0, PLATE_TOP - PLATE_T / 2], range=[0, PUMP_TRAVEL],
                  damping=40.0)
    tilt = el.rot_z(-np.arctan(SKEW))
    pump.add_geom(name="pump_plate", type=box, size=[0.05, 0.056, PLATE_T / 2],
                  pos=(np.array([PUMP_START, 0, 0]) + tilt[:, 0] * 0.05).tolist(), quat=el.quat_of(tilt).tolist(),
                  rgba=hidden, mass=0.05, friction=SLIPPERY, contype=2, conaffinity=2, solref=HARD)
    for name, travel in ((VALVE_JOINT, VALVE_TRAVEL), (PUMP_JOINT, PUMP_TRAVEL)):
        act = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT, ctrllimited=True,
                                ctrlrange=[0, travel], forcelimited=True, forcerange=[-60, 60])
        act.set_to_position(kp=2000.0)
    if variant.fault == "self_press":
        act = spec.add_actuator(name=FAULT_ACTUATOR, target=BUTTON_JOINT, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_motor()

    # The cup, a free body standing on the tray.
    cup = world.add_body(name=CUP, pos=(lay.cup + [0, 0, 0.0002]).tolist(), quat=el.quat_of(turn).tolist())
    cup.add_freejoint(name=CUP)
    china = [0.95, 0.94, 0.92, 1]
    bits = dict(rgba=china, friction=CERAMIC, contype=3, conaffinity=3)
    # The mass is shared as in a solid wall and floor of one material.
    wall, floor = np.pi * (CUP_R_BOTTOM + CUP_R_TOP) * CUP_WALL * CUP_H, np.pi * CUP_R_BOTTOM ** 2 * CUP_BASE
    wall_mass = CUP_MASS * wall / (wall + floor)
    cup.add_geom(name=CUP_PREFIX + "base", type=cyl, size=[CUP_R_BOTTOM, CUP_BASE / 2, 0], pos=[0, 0, CUP_BASE / 2],
                 mass=CUP_MASS - wall_mass - 0.01, **bits)
    # Two boxes inside the base, because sphere against box is exact.
    for k in range(2):
        cup.add_geom(name=f"{CUP_PREFIX}floor{k}", type=box, size=[0.0155, 0.0155, CUP_BASE / 2],
                     pos=[0, 0, CUP_BASE / 2], quat=el.quat_of(el.rot_z(k * np.pi / 4)).tolist(),
                     mass=0.005, solref=HARD, **bits)
    lean = np.arctan2(CUP_R_TOP - CUP_R_BOTTOM, CUP_H)
    low = CUP_BASE / 2  # The walls start this far above the underside, so the cup stands on its base.
    at = (low + CUP_H) / 2
    radius = CUP_R_BOTTOM + (CUP_R_TOP - CUP_R_BOTTOM) * at / CUP_H - CUP_WALL / 2
    for k in range(CUP_SEGMENTS):
        m = el.rot_z(2 * np.pi * k / CUP_SEGMENTS)
        cup.add_geom(name=f"{CUP_PREFIX}wall{k}", type=box, pos=(m @ [radius, 0, at]).tolist(),
                     size=[CUP_WALL / 2, CUP_R_TOP * np.tan(np.pi / CUP_SEGMENTS), (CUP_H - low) / 2 / np.cos(lean)],
                     quat=el.quat_of(m @ _rot_y(lean)).tolist(), mass=wall_mass / CUP_SEGMENTS, solref=HARD,
                     **bits)

    # The espresso, one sphere in each cell; it meets itself, the store, the spout, the cup and what is below.
    # The spheres slide without friction on everything, as a liquid at rest carries no shear.
    for k, name in enumerate(shot_names() if shots else ()):
        i, j = divmod(k, SHOT_NY)
        p = [(i + 0.5) * PITCH - half_x, (j + 0.5) * PITCH - half_y, PLATE_TOP + SHOT_R]
        shot = world.add_body(name=name, pos=(lay.spout + hang + turn @ np.array(p)).tolist())
        shot.add_freejoint(name=name)
        shot.add_geom(name=name, type=sphere, size=[SHOT_R, 0, 0], mass=SHOT_MASS, rgba=[0.25, 0.12, 0.05, 1],
                      condim=1, priority=1, contype=2, conaffinity=2, solref=HARD)
    floor = spec.geom("floor")
    floor.contype, floor.conaffinity = 3, 3
    return spec.compile()


class Machine:
    """The espresso machine's own controller: one press of the button starts one timed shot.

    sense() is the button's switch and the only thing the machine reads.
    The switch must be seen released before it can make, and a press during a shot changes nothing.
    """

    def __init__(self, model, dose_s=DOSE_S, fault=""):
        if dose_s < MIN_DOSE_S:
            raise ValueError(f"a dose of {dose_s} s is shorter than {MIN_DOSE_S} s")
        self.button = int(model.jnt_qposadr[model.joint(BUTTON_JOINT).id])
        self.dose_s, self.fault = dose_s, fault
        self.reset()

    def reset(self):
        """Power on: no shot running, and the switch not yet seen released."""
        self.armed, self.made, self.since = False, False, None

    def sense(self, qpos):
        travel = float(qpos[self.button])
        if travel <= REARM_AT:
            self.armed = True
        elif travel >= SWITCH_AT and self.armed:
            self.armed, self.made = False, True

    def act(self, t, objects):
        running = self.since is not None and t - self.since < self.dose_s
        early = self.fault == "early" and self.since is None and t >= 0.5
        if (self.made or early) and not running:
            self.since, running = t, True
        self.made = False
        done = 0.0 if self.since is None else t - self.since
        flow = self.dose_s - PUMP_LEAD - PUMP_TAIL
        out = {VALVE_JOINT: VALVE_TRAVEL if running else 0.0,
               PUMP_JOINT: PUMP_TRAVEL * float(np.clip((done - PUMP_LEAD) / flow, 0.0, 1.0))}
        if self.fault == "dead":
            out[VALVE_JOINT] = 0.0
        if self.fault == "stuck_open" and self.since is not None:
            out[VALVE_JOINT] = VALVE_TRAVEL
        if self.fault == "self_press":
            out[FAULT_ACTUATOR] = 7.0 if 3.0 <= t < 3.4 else 0.0
        return out


@dataclass
class Record:
    """What the judge reads besides the episode: every sample of the espresso and of what the robot touches."""
    shots: np.ndarray = None  # (N, SHOTS, 3), the spheres' centres.
    touches: list = field(default_factory=list)  # Per sample: (robot body, scene geom) pairs, arm and gripper alike.
    seconds: float = float("nan")  # How long the expert planned the whole run to last.
    clearance: float = float("nan")  # m, the smallest gap between the robot and the machine or the cup at the end.


class _Watcher:
    """Reads each recorded state on the scene without the espresso, where the robot's contacts cost little."""

    def __init__(self, model, scene, start_q):
        import mujoco

        self.scene, self.data, self.rows, self.touches = scene, mujoco.MjData(scene), [], []
        for j in range(scene.njnt):
            if scene.joint(j).name != model.joint(j).name or scene.jnt_qposadr[j] != model.jnt_qposadr[j]:
                raise ValueError("the two scenes do not share their first coordinates")
        names = [scene.body(b).name for b in scene.geom_bodyid]
        self.robot = np.array([n in el.ROBOT_BODIES or n.startswith(gripper.PREFIX) for n in names])
        adr = [int(model.jnt_qposadr[model.joint(n).id]) for n in shot_names()]
        self.columns = np.array([[a, a + 1, a + 2] for a in adr])
        qpos = model.qpos0.copy()
        qpos[[model.jnt_qposadr[model.joint(j).id] for j in ik.JOINTS]] = start_q
        self.see(qpos)

    def see(self, qpos):
        import mujoco

        self.rows.append(qpos[self.columns])
        self.data.qpos[:] = qpos[:self.scene.nq]
        mujoco.mj_kinematics(self.scene, self.data)
        mujoco.mj_comPos(self.scene, self.data)
        mujoco.mj_collision(self.scene, self.data)
        found = []
        for a, b in self.data.contact.geom[:self.data.ncon]:
            if self.robot[a] != self.robot[b]:
                r, other = (a, b) if self.robot[a] else (b, a)
                found.append((self.scene.body(self.scene.geom_bodyid[r]).name, self.scene.geom(other).name))
        self.touches.append(found)

    def record(self):
        import mujoco

        solid = self.scene.geom_contype > 0
        names = [self.scene.geom(g).name for g in range(self.scene.ngeom)]
        near = [g for g in np.flatnonzero(solid & ~self.robot)
                if names[g].startswith((CUP_PREFIX, "machine_", "spout_")) or names[g] in ("drip_tray", BUTTON_GEOM)]
        gap = min(mujoco.mj_geomDistance(self.scene, self.data, int(r), int(g), 1.0, None)
                  for r in np.flatnonzero(solid & self.robot) for g in near)
        return Record(np.array(self.rows), self.touches, clearance=float(gap))


STAND_OFF = 0.20  # m the fingertips start, and end, in front of the button.
EASE, EASE_S = 0.003, 1.0  # m in front of the button to which the fingertips first come back, and s they take.
NEAR = 0.05  # m in front of the button where the straight press begins.
HOLD_S = 3.0  # The expert's last phase, after the shot has ended.


def _closed_gripper(arm, q):
    """The arm alone at posture q with its jaws closed, from a run of it."""
    import mujoco

    data, acts = mujoco.MjData(arm), [arm.actuator(a).id for a in harness.ARM_ACTUATORS]
    data.qpos[[arm.jnt_qposadr[arm.joint(j).id] for j in ik.JOINTS]] = q
    data.ctrl[acts] = q
    data.ctrl[arm.actuator(gripper.ACTUATOR).id] = gripper.CLOSED
    for _ in range(int(1.5 / arm.opt.timestep)):
        mujoco.mj_step(arm, data)
    mujoco.mj_kinematics(arm, data)
    return data


def fingertip_reach(arm, q):
    """How far the closed gripper extends past the pinch site along its approach."""
    data = _closed_gripper(arm, q)
    site = arm.site(gripper.PINCH_SITE).id
    axis, far = data.site_xmat[site].reshape(3, 3)[:, 2], -np.inf
    for g in range(arm.ngeom):
        if arm.geom_contype[g] and gripper.is_gripper_geom(arm, g):
            centre, half = arm.geom_aabb[g][:3], arm.geom_aabb[g][3:]
            m = data.geom_xmat[g].reshape(3, 3)
            far = max(far, axis @ (data.geom_xpos[g] + m @ centre - data.site_xpos[site]) + np.abs(axis @ m) @ half)
    return float(far)


class _Smooth(el._Kinematics):
    """Solves the IK to a micrometre, because at the default 0.1 mm the slow release moves in steps of that size."""

    def solve(self, pos, mat, q0):
        return el._nearest(self.model, ik.solve(self.model, pos, mat, q0, iters=600, tol=1e-6), q0)


def press_pose(lay, seed):
    """The gripper's orientation at the button: pointing into the panel, its jaws closing level or vertically."""
    return side_grasp(lay.back) @ el.rot_z(np.pi / 2 if seed.jaws_up else 0.0)


class Expert:
    """Scripted controller: close the jaws, go to the button, press straight in, come straight back and hold still.

    It knows where the button is and how long a shot takes, and reads nothing of the machine.
    """

    def __init__(self, arm, q0, seed=Seed(), variant=Variant(), dose_s=DOSE_S):
        self.kin = _Smooth(arm)
        self.lay, self.variant, self.dose_s = layout(seed), variant, dose_s
        self.mat = press_pose(self.lay, seed)
        self.reach = fingertip_reach(arm, q0)

    def _line(self, ahead, seconds):
        """The fingertips on a straight line to ahead metres past the button's rest face, minus for in front of it."""
        lay, side = self.lay, self.variant.press_side
        pos = lay.button + lay.back * (ahead - self.reach) + lay.side * side
        qs = self.kin.line(self.q, pos, self.mat, seconds)
        self.plan += qs
        self.q = qs[-1]

    def _hold(self, seconds):
        self.plan += [self.q] * int(round(seconds / self.kin.dt))

    def reset(self, snap):
        self.q = self.last = np.array(snap.q)
        self.integ, self.plan = np.zeros(6), []
        self._hold(1.0)
        self._line(-NEAR, 1.5)
        self._hold(0.3)
        if self.variant.press:
            self._line(-0.003, 0.9)
            self._line(self.variant.press_in, 1.4)
            self._hold(0.4)
            if self.variant.release:
                # Slowly at first, so that the cap meets its stop at the fingertips' pace and not at its spring's.
                self._line(-EASE, EASE_S)
                self._line(-NEAR if self.variant.retreat else -0.015, 0.8)
        else:
            self._hold(3.5 + EASE_S)
        if self.variant.release and self.variant.retreat:
            self._line(-STAND_OFF, 1.5)
        self._hold(self.dose_s + HOLD_S)
        self.seconds = len(self.plan) * self.kin.dt
        self.plan = self.plan[::-1]

    def act(self, snap):
        if not self.plan:
            return None
        q = self.plan.pop()
        speed, self.last = (q - self.last) / self.kin.dt, q
        self.integ = np.clip(self.integ + (q - snap.q) * self.kin.dt * el.KI, -el.INTEGRAL_MAX, el.INTEGRAL_MAX)
        return q + self.kin.gravity(q) / self.kin.kp + self.kin.lag * speed + self.integ, gripper.CLOSED


# m the arm and the closed gripper must keep from the machine, the tray and the cup all the way to the button.
# The fingertips come close to the front panel by design, because the button stands out of it by BUTTON_PROUD.
ROOM, PANEL_ROOM = 0.010, 0.002


def _way_is_clear(arm, scene, q, seed, reach):
    """True if the press from posture q keeps ROOM from everything but the button and the panel behind it."""
    import mujoco

    lay, mat, data = layout(seed), press_pose(layout(seed), seed), mujoco.MjData(scene)
    names = [scene.body(b).name for b in scene.geom_bodyid]
    robot = np.array([n in el.ROBOT_BODIES or n.startswith(gripper.PREFIX) for n in names])
    # The arm's and the gripper's coordinates come first in both models.
    data.qpos[:arm.nq] = _closed_gripper(arm, q).qpos
    solid = scene.geom_contype > 0
    near = [(g, PANEL_ROOM if scene.geom(g).name == "machine_body" else ROOM) for g in np.flatnonzero(solid & ~robot)
            if scene.geom(g).name.startswith((CUP_PREFIX, "machine_", "spout_", "drip_tray"))]
    for ahead in np.linspace(-STAND_OFF, Variant.press_in, 9):
        try:
            q = ik.solve(arm, lay.button + lay.back * (ahead - reach), mat, q)
        except ik.Unreachable:
            return False
        data.qpos[[scene.jnt_qposadr[scene.joint(j).id] for j in ik.JOINTS]] = q
        mujoco.mj_kinematics(scene, data)
        mujoco.mj_comPos(scene, data)
        if any(mujoco.mj_geomDistance(scene, data, int(r), int(g), room, None) < room
               for r in np.flatnonzero(solid & robot) for g, room in near):
            return False
    return True


def start_q(arm, scene, seed=Seed()):
    """An elbow-up posture STAND_OFF in front of the button whose way to it is clear, the best conditioned one."""
    import mujoco

    lay, kin, found = layout(seed), el._Kinematics(arm), []
    mat, pos = press_pose(lay, seed), lay.button - lay.back * STAND_OFF
    pan = np.arctan2(pos[1], pos[0])
    jp, jr = np.zeros((3, arm.nv)), np.zeros((3, arm.nv))
    for dp in (-np.pi, 0.0):
        for w1 in (-1.5708, -3.1416, 0.0, 1.5708):
            for lift in (-1.5708, -1.0, -2.2):
                for w2 in (-1.5708, 1.5708):
                    for elbow in (1.5708, -1.5708):
                        try:
                            q = ik.solve(arm, pos, mat, np.array([pan + dp, lift, elbow, w1, w2, 0.0]))
                        except ik.Unreachable:
                            continue
                        if el._robot_touches(scene, q):
                            continue
                        kin.fk(q)
                        mujoco.mj_comPos(arm, kin.data)
                        mujoco.mj_jacSite(arm, kin.data, jp, jr, kin.site)
                        sv = np.linalg.svd(np.vstack([jp[:, kin.dofs], jr[:, kin.dofs]]), compute_uv=False).min()
                        score = sv + (1.0 if kin.data.xpos[arm.body("forearm_link").id][2] > 0.3 else 0.0)
                        found.append((score, q))
    # The first of the best ones with a clear way is taken; the sort keeps the order of equal ones.
    tried = []
    for _, q in sorted(found, key=lambda f: -f[0]):
        if any(np.abs(q - other).max() < 1e-3 for other in tried):
            continue
        tried.append(q)
        if _way_is_clear(arm, scene, q, seed, fingertip_reach(arm, q)):
            return q
    raise ik.Unreachable(np.inf)


def run(seed=Seed(), variant=Variant(), *, dose_s=DOSE_S, observe=None):
    """Builds the scene for seed and runs the expert through harness.run; returns (model, episode, record).

    observe(t, qpos, ctrl) gets copies of every step, for a recording.
    """
    model, scene = build(seed, variant), build(seed, variant, shots=False)
    arm = gripper.task_spec().compile()
    q0 = start_q(arm, scene, seed)
    machine, watcher = Machine(model, dose_s, variant.fault), _Watcher(model, scene, q0)

    def see(t, qpos, ctrl):
        machine.sense(qpos)
        watcher.see(qpos)
        if observe is not None:
            observe(t, qpos, ctrl)

    push = (*(layout(seed).side * variant.cup_push), 0.0, 0.0, 0.0)
    schedule = harness.Schedule(forces=((7.0, 7.3, CUP, push),) if variant.cup_push else ())
    expert = Expert(arm, q0, seed, variant, dose_s)
    episode = harness.run(model, expert, objects=[CUP], seconds=dose_s + 20.0,
                          schedule=schedule, observe=see, start_q=q0, joints=[BUTTON_JOINT, VALVE_JOINT],
                          machine=machine)
    record = watcher.record()
    record.seconds = expert.seconds
    return model, episode, record


def frame(model, qpos):
    """What a renderer needs from one observed qpos, in the world, in metres.

    Returns (travel, cup, shots):
    travel is how far the button is pressed in along its layout's back, from its rest face at layout(seed).button;
    cup is the cup's pose (x, y, z, qw, qx, qy, qz), with its origin at the middle of its underside and z up;
    shots is the (SHOTS, 3) array of the spheres' centres, in the order of shot_names().
    """
    def at(name):
        return int(model.jnt_qposadr[model.joint(name).id])

    return (float(qpos[at(BUTTON_JOINT)]), qpos[at(CUP):at(CUP) + 7].copy(),
            np.array([qpos[at(n):at(n) + 3] for n in shot_names()]))


def verdict(seed, episode, record, dose_s=DOSE_S):
    """The judge's verdict, or FAIL with "integrity" when the run ended in an error or its audit is not clean."""
    if episode.error is not None or not episode.audit.clean():
        return brew_judge.Verdict("FAIL", ["integrity"], {"error": episode.error, "audit": str(episode.audit)})
    return brew_judge.judge(episode.stream.get(CUP), record.shots, episode.joints, episode.pinch, episode.load,
                            episode.contacts, record.touches, record.clearance, geometry(seed, dose_s), episode.dt,
                            record.seconds)


# name: (variant, the stages that must be among the failed ones)
CONTROLS = {
    "never_pressed": (Variant(press=False), {"pressed", "force", "opened", "filled"}),
    "pressed_too_lightly": (Variant(press_in=0.0006), {"pressed", "opened", "filled"}),
    "pressed_too_hard": (Variant(press_in=0.003), {"force"}),
    "pressed_the_panel": (Variant(press_side=0.032, press_in=0.006), {"pressed", "only_button"}),
    "pressed_by_a_hidden_motor": (Variant(press=False, fault="self_press"), {"pressed"}),
    "kept_pressed": (Variant(release=False), {"returned", "ended"}),
    "stopped_near_the_button": (Variant(retreat=False), {"ended"}),
    "valve_opened_before_the_press": (Variant(fault="early"), {"opened"}),
    "valve_never_opened": (Variant(fault="dead"), {"opened", "filled"}),
    "valve_never_closed": (Variant(fault="stuck_open"), {"opened"}),
    "cup_beside_the_spout": (Variant(cup_shift=0.045), {"started", "filled"}),
    "cup_pushed": (Variant(cup_push=1.3), {"cup_still"}),
}


def control(name, seed=Seed(), dose_s=DOSE_S):
    """Runs one negative control; returns (episode, verdict)."""
    _, episode, record = run(seed, CONTROLS[name][0], dose_s=dose_s)
    return episode, verdict(seed, episode, record, dose_s)
