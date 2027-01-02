# SPDX-License-Identifier: Apache-2.0
"""Pour a drink: the UR5e with the 2F-85 pours cold water, and then the espresso, into a 12 oz glass of ice.

One task with a parameter for the vessel:
- "pitcher": a 350 ml steel pitcher with 140 g of water; the glass holds four ice cubes;
- "cup": a small espresso cup with 36 g of espresso; the glass holds the ice and the water poured before it.

The liquid is a particle stand-in and not fluid dynamics.
Each particle is a free, frictionless sphere with the mass of the liquid it stands for.
The radius is set by PACKING, so that the spheres fill about the volume the liquid would.
It therefore shows how much leaves the vessel, where it lands and what it weighs in the jaws.
It does not show surface tension, drips along the lip, splashes, mixing or floating ice.
The ice rests on the glass and on itself, and the water fills in around it.

The glass, the ice, the vessel and every particle are free bodies held by contact only.
The ice and the liquid are settled in a separate simulation first, and the run starts from where they came to rest.

The grasp: the pitcher is 65 mm wide at the mouth, 75 mm at the base and 90 mm tall, and the jaws open 85 mm.
At the grasp, 50 mm above its base, it is 69 mm wide, which leaves the jaws 8 mm of room on each side.
The robot takes either vessel from the side, with the jaws closing horizontally, and the cup 34 mm above its base.
The hand points 30 or 35 degrees down, because nearer to level the arm's wrist would press on the counter.
Tilting about the jaws' closing axis then pours away from the hand, which stays behind and above the vessel.
Neither vessel has a handle: one opposite the lip would sit where the palm is, and one at the side under a pad.
"""
import functools
import sys
from dataclasses import dataclass, replace

import numpy as np

from expected import JOINTS

from . import espresso_lock as el
from . import gripper, harness, ik, pour_judge

VESSEL, GLASS = "vessel", "glass"


@dataclass(frozen=True)
class Container:
    """A tapered round container built from wall segments; lengths in m, mass in kg."""
    r_base: float  # The outer radius at the base.
    r_top: float  # The outer radius at the rim.
    height: float
    wall: float
    floor: float  # How thick the bottom is.
    mass: float
    rgba: tuple

    def hollow(self):
        r = self.r_base + (self.r_top - self.r_base) * self.floor / self.height
        return pour_judge.Hollow(r - self.wall, self.r_top - self.wall, self.floor, self.height)


@dataclass(frozen=True)
class Vessel:
    body: Container
    grasp_z: float  # m, the pinch height above the base.
    pitch_deg: float  # How far below the horizontal the hand points at the grasp.
    liquid_mass: float  # kg
    particles: int
    liquid_rgba: tuple


# The glass's outside and its mass are the sourced ones (Libbey 15235).
# The wall and the floor are ours: with them the glass weighs about 360 g and holds about 390 ml to the rim.
TUMBLER = Container(0.0285, 0.0395, 0.146, 0.004, 0.010, 0.360, (0.85, 0.9, 0.95, 0.3))
VESSELS = {
    # The outside and the mass are the sourced ones (Barista Space 350 ml).
    # The wall is thicker than sheet steel, so that no particle gets through it; it is ours.
    "pitcher": Vessel(Container(0.0375, 0.0325, 0.090, 0.002, 0.003, 0.145, (0.75, 0.76, 0.78, 0.5)), 0.050,
                      30.0, 0.140, 140, (0.5, 0.7, 0.95, 0.8)),
    # Every size of the espresso cup is our assumption: a stoneware cup without a handle that holds about 80 ml.
    "cup": Vessel(Container(0.0240, 0.0310, 0.058, 0.004, 0.006, 0.130, (0.95, 0.94, 0.9, 0.5)), 0.034,
                  35.0, 0.036, 72, (0.25, 0.12, 0.05, 1.0)),
}
SEGMENTS = 16
FACET = 2 * np.pi / SEGMENTS
ICE_HALF, ICE_MASS, ICE_COUNT = (0.014, 0.014, 0.016), 0.023, 4
# The share of its space that the liquid's spheres fill; ours.
# Spheres packed at random in the open fill 0.60 to 0.64, and less in the narrow gaps between the ice and the glass.
PACKING = 0.50
DENSITY = 1000.0  # kg/m^3
AIR_DRAG = 1.0  # 1/s, the speed a particle loses; it stands in for the liquid's viscosity and is ours.

STEEL = [0.3, 0.005, 0.0001]
SLIP = [0.05, 0.005, 0.0001]  # Ice on glass and on ice; ours.
# The default contact time constant (0.02 s) lets a falling particle sink through a thin wall.
# 0.004 s is two physics steps, the stiffest MuJoCo keeps stable.
HARD = [0.004, 1.0]


@dataclass(frozen=True)
class Seed:
    """One layout in the table plane."""
    spot: tuple = (0.30, 0.42)  # Where the vessel stands.
    glass: tuple = (0.55, 0.26)
    yaw_deg: float = 0.0  # The vessel's yaw.
    ice: int = 0  # Seeds how the ice falls into the glass.
    spot_z: float = 0.0  # The height of what the vessel stands on.
    glass_z: float = 0.0  # The height of what the glass stands on.
    approach_turn_deg: float = 30.0  # The approach heading from the bearing of the vessel's spot.
    pour_turn_deg: float = 45.0  # The pour heading from the bearing of the glass.
    spot_on: str = "floor"  # The geom the vessel stands on.
    glass_on: str = "floor"  # The geom the glass stands on.
    pitch_deg: float | None = None  # The hand's pitch at the grasp instead of the vessel's own.
    lift: float = 0.04  # m the vessel is lifted straight up before it travels.
    withdraw: float = 0.0  # m it is then drawn back level toward the hand, out from under something.
    cafe: bool = False  # True puts the furniture of the rendered café around the robot.


SEEDS = (
    Seed(),
    Seed(spot=(0.26, 0.46), glass=(0.53, 0.28), yaw_deg=8.0, ice=1),
    Seed(spot=(0.33, 0.40), glass=(0.57, 0.23), yaw_deg=-7.0, ice=2),
)


# The layouts of the rendered café, where the glass stands on the serving board.
# The pitcher waits on the free counter between the machine and the guard, in view from the guest's side.
# The espresso cup is taken from where it was brewed, on the grate under the portafilter's spouts, and put back there.
# The hand is flatter for it, which the height of the grate allows, because the cup turns about 10 degrees in the pads
# while it is poured and the hand comes back under the portafilter that much steeper.
_CAFE = Seed(glass=(0.562, 0.238), glass_z=0.016, glass_on="cafe_board", cafe=True)
CAFE = {
    "pitcher": replace(_CAFE, spot=(0.28, 0.30), approach_turn_deg=-40.0, pour_turn_deg=-45.0),
    "cup": replace(_CAFE, spot=(0.0, 0.55), spot_z=0.0445, spot_on="cafe_grate", yaw_deg=11.0,
                   approach_turn_deg=-34.0, pour_turn_deg=-30.0, pitch_deg=20.0, lift=0.018, withdraw=0.13),
}

# The café's furniture as boxes, from the scene the clips are rendered in.
# They are given in the machine's frame: its origin is on the counter under the group head, its first axis runs along
# the machine's front and its second one back into the machine.
CAFE_AT, CAFE_YAW = (0.0, 0.55), np.radians(40.0)
CAFE_BOXES = {
    # name: (from, to) along the front, back and up, in m.
    "cafe_grate": ((-0.160, 0.160), (-0.127, 0.104), (0.0, 0.0445)),
    "cafe_machine_base": ((-0.250, 0.250), (0.070, 0.450), (0.020, 0.060)),
    "cafe_machine_core": ((-0.250, 0.250), (0.106, 0.450), (0.060, 0.550)),
    "cafe_machine_fascia": ((-0.250, 0.250), (0.070, 0.106), (0.358, 0.550)),
    "cafe_machine_pillar_l": ((-0.250, -0.170), (0.070, 0.106), (0.060, 0.358)),
    "cafe_machine_pillar_r": ((0.170, 0.250), (0.070, 0.106), (0.060, 0.358)),
    "cafe_board": ((0.115, 0.525), (-0.705, -0.495), (0.0, 0.016)),
    "cafe_tray": ((0.070, 0.570), (-0.730, -0.470), (-0.002, 0.0015)),
    # The guard runs at a slant across the counter and is open in front of the board.
    "cafe_guard_l": ((-1.360, 0.080), (-0.767, -0.743), (0.0, 0.408)),
    "cafe_guard_r": ((0.600, 1.020), (-0.767, -0.743), (0.0, 0.408)),
    "cafe_guard_lamp": ((0.063, 0.097), (-0.772, -0.738), (0.408, 0.482)),
}
# The group head and the portafilter locked into it: (from, to) of each round part's axis in the world, and its radius.
CAFE_ROUNDS = {
    "cafe_head": ((0.0, 0.55, 0.233), (0.0, 0.55, 0.387), 0.066),
    "cafe_portafilter": ((0.0, 0.55, 0.202), (0.0, 0.55, 0.250), 0.0515),
    "cafe_handle": ((0.035, 0.508, 0.218), (0.109, 0.420, 0.217), 0.016),
}
# The ice bin as the ice task turns it in the café, across and along its bearing.
BIN_AT, BIN_HALF, BIN_RIM = (0.42, 0.58), (0.0705, 0.122), 0.065
NAPKIN = ((0.608, 0.815), (0.263, 0.464), (0.016, 0.031))  # With the straw on it, along the world's axes.


def _add_cafe(world):
    import mujoco

    box, turn = mujoco.mjtGeom.mjGEOM_BOX, el.rot_z(CAFE_YAW)
    grey = [0.45, 0.45, 0.47, 1.0]
    for name, spans in CAFE_BOXES.items():
        middle = turn @ np.mean(spans, axis=1) + np.array([*CAFE_AT, 0.0])
        world.add_geom(name=name, type=box, size=(np.ptp(spans, axis=1) / 2).tolist(), pos=middle.tolist(),
                       quat=el.quat_of(turn).tolist(), rgba=[0.9, 0.95, 1.0, 0.2] if "guard" in name else grey,
                       friction=STEEL)
    for name, (a, b, r) in CAFE_ROUNDS.items():
        world.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r, 0, 0], fromto=[*a, *b], rgba=grey)
    bearing = el.rot_z(float(np.arctan2(BIN_AT[1], BIN_AT[0])) - np.pi / 2)
    world.add_geom(name="cafe_bin", type=box, size=[*BIN_HALF, BIN_RIM / 2], pos=[*BIN_AT, BIN_RIM / 2],
                   quat=el.quat_of(bearing).tolist(), rgba=grey)
    world.add_geom(name="cafe_napkin", type=box, size=(np.ptp(NAPKIN, axis=1) / 2).tolist(),
                   pos=np.mean(NAPKIN, axis=1).tolist(), rgba=[0.9, 0.9, 0.85, 1.0])


def particle_radius(vessel):
    volume = vessel.liquid_mass / DENSITY / vessel.particles * PACKING
    return float((3 * volume / (4 * np.pi)) ** (1 / 3))


def geometry(vessel, seed=Seed()):
    """The fixed geometry the judge needs."""
    v = VESSELS[vessel]
    return pour_judge.Geometry(v.body.hollow(), TUMBLER.hollow(), (*seed.spot, seed.spot_z),
                               (*seed.glass, seed.glass_z), seed.spot_on, seed.glass_on, v.particles,
                               sum(x.particles for _, x in liquids(vessel)), tuple(ice_names()), ICE_HALF,
                               v.body.mass * 9.81)


def ice_names():
    return [f"ice_{k}" for k in range(ICE_COUNT)]


def liquids(vessel):
    """The liquids of a scene as (name prefix, Vessel), the one to pour first and then what is already in the glass."""
    return [("liquid_", VESSELS[vessel])] + ([("liquid_water_", VESSELS["pitcher"])] if vessel == "cup" else [])


def _add_container(body, c, prefix, friction):
    import mujoco

    box, cyl = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    common = dict(friction=friction, solref=HARD, rgba=list(c.rgba))
    taper = np.arctan2(c.r_top - c.r_base, c.height)
    r_mean = (c.r_base + c.r_top) / 2
    wall_share = 2 * np.pi * r_mean * c.wall * c.height
    floor_share = np.pi * c.r_base ** 2 * c.floor
    wall_mass = c.mass * wall_share / (wall_share + floor_share)
    body.add_geom(name=prefix + "base", type=cyl, size=[c.r_base, c.floor / 2, 0], pos=[0, 0, c.floor / 2],
                  mass=c.mass - wall_mass, **common)
    z0 = c.floor / 2
    mid = (z0 + c.height) / 2
    r = c.r_base + (c.r_top - c.r_base) * mid / c.height - c.wall / 2
    half = [c.wall / 2 * np.cos(taper), max(c.r_base, c.r_top) * np.tan(np.pi / SEGMENTS) + 0.0003,
            (c.height - z0) / 2 / np.cos(taper)]
    for k in range(SEGMENTS):
        a = k * FACET
        body.add_geom(name=f"{prefix}wall{k}", type=box, size=half, pos=[r * np.cos(a), r * np.sin(a), mid],
                      quat=el.quat_of(el.rot_z(a) @ el._rot_y(taper)).tolist(), mass=wall_mass / SEGMENTS, **common)


def _add_ice(world, poses):
    import mujoco

    for name, pose in zip(ice_names(), poses):
        cube = world.add_body(name=name, pos=list(pose[:3]), quat=list(pose[3:]))
        cube.add_freejoint(name=name)
        cube.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(ICE_HALF), mass=ICE_MASS, friction=SLIP,
                      priority=1, solref=HARD, rgba=[0.8, 0.9, 1.0, 0.6])


def _add_liquid(world, prefix, vessel, points):
    import mujoco

    mass, r = vessel.liquid_mass / vessel.particles, particle_radius(vessel)
    for k, p in enumerate(points):
        body = world.add_body(name=f"{prefix}{k:03d}", pos=[float(x) for x in p])
        # Three slides instead of a free joint: a frictionless sphere has no use for its rotation.
        # With ref at the start position the joint positions are the world position.
        for i, axis in enumerate("xyz"):
            body.add_joint(name=f"{prefix}{k:03d}_{axis}", type=mujoco.mjtJoint.mjJNT_SLIDE,
                           axis=[float(i == j) for j in range(3)], ref=float(p[i]), damping=AIR_DRAG * mass)
        # Priority 2 and condim 1 make every contact of a particle frictionless.
        body.add_geom(name=f"{prefix}{k:03d}", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[r, 0, 0], mass=mass, condim=1,
                      priority=2, solref=HARD, rgba=list(vessel.liquid_rgba))


def _stack(xy, z0, r_max, r, count):
    """Start points for particles of radius r in layers of a square grid within r_max of xy, from z0 up."""
    pitch, points, layer = 2.05 * r, [], 0
    k = int(r_max // pitch)
    grid = [(i * pitch, j * pitch) for i in range(-k, k + 1) for j in range(-k, k + 1)
            if np.hypot(i * pitch, j * pitch) <= r_max - r]
    while len(points) < count:
        # Each layer is shifted a little, so the spheres do not stand on each other.
        dx, dy = 0.15 * r * np.cos(layer * 2.4), 0.15 * r * np.sin(layer * 2.4)
        points += [(xy[0] + x + dx, xy[1] + y + dy, z0 + r + layer * pitch) for x, y in grid]
        layer += 1
    return np.array(points[:count])


SHAKE_S = 4.0


def _settle_scene():
    import mujoco

    spec = mujoco.MjSpec()
    spec.option.timestep = 0.002
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
    return spec


def _settled(spec, rest_s, shake_s=0.0):
    """The model and its state after gravity rocked for shake_s, as if somebody shook the glass, and a rest."""
    import mujoco

    model = spec.compile()
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    for i in range(int(shake_s / dt)):
        lean, w = 0.5 * min(1.0, shake_s - i * dt), 6 * np.pi * i * dt
        jolt = 1 + 0.8 * np.sin(5 * w) * (lean > 0.3)
        model.opt.gravity[:] = 9.81 * np.array([np.sin(lean) * np.cos(w), np.sin(lean) * np.sin(w),
                                                -np.cos(lean) * jolt])
        mujoco.mj_step(model, data)
    model.opt.gravity[:] = [0.0, 0.0, -9.81]
    for _ in range(int(rest_s / dt)):
        mujoco.mj_step(model, data)
    return model, data


def _add_chute(world):
    """Eight upright plates that carry the glass's opening on upward, so that nothing falls past it."""
    import mujoco

    for k in range(8):
        a = k * np.pi / 4
        world.add_geom(name=f"chute{k}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.003, 0.02, 0.15],
                       pos=[0.038 * np.cos(a), 0.038 * np.sin(a), TUMBLER.height + 0.15],
                       quat=el.quat_of(el.rot_z(a)).tolist(), solref=HARD)


def _fill(rng):
    """The cubes' poses after they fell into the glass and were shaken down."""
    spec = _settle_scene()
    _add_container(spec.worldbody.add_body(name=GLASS), TUMBLER, "glass_", STEEL)
    drop = []
    for k in range(ICE_COUNT):
        turn = rng.normal(size=4)
        drop.append((*rng.uniform(-0.004, 0.004, 2), 0.045 + 0.055 * k, *(turn / np.linalg.norm(turn))))
    _add_ice(spec.worldbody, drop)
    _add_chute(spec.worldbody)
    model, data = _settled(spec, 2.0, SHAKE_S)
    return np.array([data.qpos[model.jnt_qposadr[model.joint(n).id]:][:7] for n in ice_names()])


def ice_top(ice):
    """The height of the highest corner of the cubes."""
    return max(p[2] + np.abs(el.mat_of(p[3:])[2]) @ ICE_HALF for p in ice)


@functools.lru_cache(maxsize=None)
def settled_glass(ice_seed, with_water):
    """(ice poses, water points) at rest in a fixed glass at the origin, in the glass's frame, all below the rim.

    The cubes fall in one after another at random angles through a chute and are shaken down.
    The water is then added and shaken down in the same way, because some of it would stay on top of the ice.
    """
    # Four cubes lay at least 6.5 mm below the rim in each of our first 200 random fills.
    ice = _fill(np.random.default_rng(ice_seed))
    if ice_top(ice) >= TUMBLER.height:
        raise RuntimeError(f"ice seed {ice_seed} leaves a cube above the rim")
    if not with_water:
        return ice, np.zeros((0, 3))
    v = VESSELS["pitcher"]
    spec = _settle_scene()
    _add_container(spec.worldbody.add_body(name=GLASS), TUMBLER, "glass_", STEEL)
    _add_ice(spec.worldbody, ice)
    _add_chute(spec.worldbody)
    _add_liquid(spec.worldbody, "liquid_water_", v, _stack((0, 0), TUMBLER.height + 0.015, 0.032, particle_radius(v),
                                                          v.particles))
    model, data = _settled(spec, 3.0, SHAKE_S)
    ice = np.array([data.qpos[model.jnt_qposadr[model.joint(n).id]:][:7] for n in ice_names()])
    return ice, _points(model, data.qpos, "liquid_water_", v.particles)


@functools.lru_cache(maxsize=None)
def settled_vessel(vessel):
    """The liquid's points at rest in the vessel at the origin, in the vessel's frame at yaw 0."""
    v = VESSELS[vessel]
    spec = _settle_scene()
    _add_container(spec.worldbody.add_body(name=VESSEL), v.body, "vessel_", STEEL)
    h = v.body.hollow()
    _add_liquid(spec.worldbody, "liquid_", v, _stack((0, 0), h.floor, min(h.r_floor, h.r_rim), particle_radius(v),
                                                    v.particles))
    model, data = _settled(spec, 3.0)
    return _points(model, data.qpos, "liquid_", v.particles)


def _points(model, qpos, prefix, count):
    first = model.jnt_qposadr[model.joint(f"{prefix}000_x").id]
    return qpos[first:first + 3 * count].reshape(-1, 3).copy()


def _in_world(points, at, yaw):
    return points @ el.rot_z(yaw).T + np.array(at)


def spot_of(seed):
    """Where the middle of the vessel's base stands."""
    return np.array([*seed.spot, seed.spot_z])


def place_of(seed):
    """Where the middle of the glass's base stands."""
    return np.array([*seed.glass, seed.glass_z])


def build(vessel="pitcher", seed=Seed(), *, loose=True):
    """The compiled scene; loose=False leaves the ice and the liquid out, for planning."""
    import mujoco

    v = VESSELS[vessel]
    spec = gripper.task_spec()
    # The gripper's collision meshes have no names, and the judge tells geoms apart by name.
    for body in spec.bodies:
        if body.name.startswith(gripper.PREFIX):
            for k, g in enumerate(body.geoms):
                g.name = g.name or f"{body.name}_geom{k}"
    world = spec.worldbody
    yaw = np.radians(seed.yaw_deg)
    if seed.cafe:
        _add_cafe(world)
        if vessel == "cup":
            # The water was poured before, so the empty pitcher is back on its spot and in the way of the arm.
            c = VESSELS["pitcher"].body
            world.add_geom(name="cafe_pitcher", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                           size=[max(c.r_base, c.r_top), c.height / 2, 0],
                           pos=[*CAFE["pitcher"].spot, c.height / 2], rgba=list(c.rgba))
    spot, place = spot_of(seed), place_of(seed)
    for name, c, at, a in ((VESSEL, v.body, spot, yaw), (GLASS, TUMBLER, place, 0.0)):
        body = world.add_body(name=name, pos=at.tolist(), quat=el.quat_of(el.rot_z(a)).tolist())
        body.add_freejoint(name=name)
        _add_container(body, c, name + "_", STEEL)
    if loose:
        ice, water = settled_glass(seed.ice, vessel == "cup")
        _add_ice(world, [(*_in_world(p[:3], place, 0.0), *p[3:]) for p in ice])
        _add_liquid(world, "liquid_", v, _in_world(settled_vessel(vessel), spot, yaw))
        if len(water):
            _add_liquid(world, "liquid_water_", VESSELS["pitcher"], _in_world(water, place, 0.0))
    return spec.compile()


# -- the expert
PRE = 0.10  # m the pinch stands back along the approach before it goes in.
THROW = 0.026  # m the stream travels forward from the lip to the glass's rim; read from our first runs.
LIP_GAP = 0.014  # m from the glass's rim up to the lip at the end of the pour.
RAISE = 0.025  # m from the glass's rim up to the level vessel's base.
POUR_DEG = 118.0  # The full tilt: past 90 degrees plus the pitcher's taper, so it drains empty.
# The tilts in degrees and how long it takes to reach each from the one before, at a steady rate.
# The liquid leaves between about 70 and 100 degrees, and a slow turn there keeps the stream narrow.
TILTS = ((45.0, 1.6), (70.0, 1.2), (100.0, 6.5), (POUR_DEG, 1.2))
CLOSE_S = 1.5
WITHDRAW_S = 1.4
DRAIN_S = 0.8
HOLD_S = 3.0  # The expert's last phase: the arm holds still, clear of everything.
LIMIT_ROOM = 0.15  # rad
KNOT = 5  # Physics steps between two IK solutions; the joints move linearly in between.


@dataclass(frozen=True)
class Variant:
    """A change to the expert, for the negative controls."""
    aim: float = 0.0  # m across the pour heading from the glass where the lip goes.
    pour_deg: float = POUR_DEG
    carry_tilt_deg: float = 0.0  # The vessel's tilt half way to the glass.
    low: float = 0.0  # m lower than planned the vessel arrives at the glass.
    put_down: tuple = (0.0, 0.0, 0.0)  # m from the spot where the vessel is let go.
    press: float = 0.0  # m below the counter the vessel is pushed before it is let go.
    let_go: bool = True
    pitch_deg: float | None = None  # The hand's pitch at the grasp instead of the vessel's own.
    nudge: bool = False  # True touches the glass with the closed jaws at the end.


def _unit(a):
    return np.array([np.cos(a), np.sin(a), 0.0])


def _tilt(heading, a):
    """The rotation that tips something upright by a toward heading."""
    k = np.cross([0.0, 0.0, 1.0], _unit(heading))
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * kx + (1 - np.cos(a)) * kx @ kx


def grasp_mat(heading, pitch):
    """The pinch frame that points along heading and pitch below the horizontal, its jaws closing horizontally."""
    y = np.cross([0.0, 0.0, 1.0], _unit(heading))
    z = _tilt(heading, pitch) @ _unit(heading)
    return np.column_stack([np.cross(y, z), y, z])


def _facet(heading, yaw):
    """The heading nearest to heading at which the jaws close on two opposite flat wall segments."""
    return yaw + FACET * np.round((heading - yaw) / FACET)


@dataclass(frozen=True)
class Headings:
    """The directions the hand takes the vessel from and the vessel pours toward, as angles in the table plane."""
    grasp: float
    pour: float


def headings(seed):
    spot, glass = np.array(seed.spot), np.array(seed.glass)
    grasp = np.arctan2(spot[1], spot[0]) + np.radians(seed.approach_turn_deg)
    return Headings(_facet(grasp, np.radians(seed.yaw_deg)),
                    float(np.arctan2(glass[1], glass[0]) + np.radians(seed.pour_turn_deg)))


def hand_pitch(vessel, seed):
    """How many degrees below the horizontal the hand points when it takes the vessel."""
    return VESSELS[vessel].pitch_deg if seed.pitch_deg is None else seed.pitch_deg


def landing(seed, ice):
    """(forward, across) along the pour heading from the glass's axis: where the stream should cross the rim.

    It is the point farthest from both the rim and the ice that reaches up to it, because a stream that meets a cube
    there runs off over the rim.
    The expert looks at the ice once, before it starts, as it would with a camera above the glass.
    """
    f = _unit(headings(seed).pour)
    across = np.cross([0.0, 0.0, 1.0], f)
    grid = np.linspace(-1.0, 1.0, 7)
    cube = np.array([(x, y, z) for x in grid for y in grid for z in grid]) * ICE_HALF
    points = np.concatenate([p[:3] + cube @ el.mat_of(p[3:]).T for p in ice])
    high = points[points[:, 2] > TUMBLER.height - 0.015]
    inner = TUMBLER.hollow().r_rim
    best = (-np.inf, 0.0, 0.0)
    for u in np.arange(0.004, 0.0245, 0.002):
        for w in np.arange(-0.016, 0.0165, 0.002):
            room = inner - np.hypot(u, w) - 0.005
            if len(high):
                room = min(room, np.hypot(high @ f - u, high @ across - w).min())
            best = max(best, (float(room), float(u), float(w)))
    return best[1:]


def pour_pose(vessel, seed, tilt, at=(0.010, 0.0), low=0.0):
    """(position, tilt rotation) of the vessel, tipped by tilt toward the pour heading, the stream crossing at at.

    The lip comes down as the vessel tips, as far as the wall behind it clears the glass's rim.
    """
    c, heading = VESSELS[vessel].body, headings(seed).pour
    f = _unit(heading)
    inset = THROW - at[0]
    behind = TUMBLER.r_top - inset + 0.008
    clear = min(c.height + RAISE, LIP_GAP + max(0.0, behind / np.tan(max(tilt, 0.05))))
    lip = (place_of(seed) + np.array([0.0, 0.0, TUMBLER.height + clear - low]) - inset * f
           + at[1] * np.cross([0.0, 0.0, 1.0], f))
    r = _tilt(heading, tilt)
    return lip - r @ (c.r_top * f + np.array([0.0, 0.0, c.height])), r


class Expert:
    """Privileged scripted controller: grasp, lift, carry level, pour, bring upright, put back, let go, hold still.

    It measures how the vessel sits in the jaws after the grasp and again before each later stage.
    """

    def __init__(self, vessel, seed=Seed(), variant=Variant()):
        self.vessel, self.seed, self.variant = vessel, seed, variant
        self.kin = el._Kinematics(build(vessel, seed, loose=False))
        self.headings = headings(seed)
        self.pitch = hand_pitch(vessel, seed) if variant.pitch_deg is None else variant.pitch_deg
        self.at = landing(seed, settled_glass(seed.ice, vessel == "cup")[0])

    # -- plan helpers
    def _path(self, pose, seconds, grip, ease=True):
        """Appends joint targets along pose(u) = (pinch position, matrix), u from 0 to 1, eased at both ends."""
        n = max(1, int(round(seconds / self.kin.dt / KNOT)))
        for i in range(1, n + 1):
            s = i / n
            q = self.kin._step(self.q, self.kin.solve(*pose(s * s * (3 - 2 * s) if ease else s), self.q))
            self.plan += [(self.q + (q - self.q) * j / KNOT, grip) for j in range(1, KNOT + 1)]
            self.q = q

    def _hold(self, seconds, grip):
        self.plan += [(self.q, grip)] * int(round(seconds / self.kin.dt))

    def _close(self):
        """Closes the jaws slowly, so they do not hit the vessel, and lets the grasp settle."""
        n = int(round(CLOSE_S / self.kin.dt))
        self.plan += [(self.q, gripper.CLOSED * (i + 1) / n) for i in range(n)]
        self._hold(0.4, gripper.CLOSED)

    def _line(self, pos, mat, seconds, grip):
        p0, m0 = self.kin.fk(self.q)
        pos, rv = np.asarray(pos, dtype=float), ik._rotation_error(m0, mat)
        self._path(lambda u: (p0 + (pos - p0) * u, _rotvec(rv * u) @ m0), seconds, grip)

    def _measure(self, snap):
        c = snap.objects[VESSEL]
        self.v_pos, self.v_mat = c[:3].copy(), el.mat_of(c[3:])
        p, m = self.kin.fk(snap.q)
        self.g_pos, self.g_mat = self.v_mat.T @ (p - self.v_pos), self.v_mat.T @ m
        self.q = np.array(snap.q)

    def _pinch_for(self, pos, mat):
        return pos + mat @ self.g_pos, mat @ self.g_mat

    # -- phases
    def reset(self, snap):
        self.integ, self.plan, self.q, self.last = np.zeros(6), [], np.array(snap.q), np.array(snap.q)
        mat = grasp_mat(self.headings.grasp, np.radians(self.pitch))
        at = spot_of(self.seed) + np.array([0.0, 0.0, VESSELS[self.vessel].grasp_z])
        self._hold(0.3, gripper.OPEN)
        self._line(at - mat[:, 2] * PRE, mat, 0.8, gripper.OPEN)
        self._line(at, mat, 1.0, gripper.OPEN)
        self._hold(0.2, gripper.OPEN)
        self._close()
        up = at + np.array([0.0, 0.0, self.seed.lift])
        self._line(up, mat, 0.8, gripper.CLOSED)
        if self.seed.withdraw:
            self._line(up - self.seed.withdraw * _unit(self.headings.grasp), mat, WITHDRAW_S, gripper.CLOSED)
        self._hold(0.2, gripper.CLOSED)
        self.plan.append(self._carry_and_pour)

    def _carry_and_pour(self, snap):
        self._measure(snap)
        var = self.variant
        upright = el.rot_z(self.headings.pour - self.headings.grasp + np.radians(self.seed.yaw_deg))

        def pose(tilt):
            pos, r = pour_pose(self.vessel, self.seed, tilt, (self.at[0], self.at[1] + var.aim), var.low)
            return self._pinch_for(pos, r @ upright)

        # The vessel swings over on a straight line that comes in high enough to clear the glass.
        above, mat = pose(0.0)
        if var.carry_tilt_deg:
            mid = (self.v_pos + pour_pose(self.vessel, self.seed, 0.0)[0]) / 2
            self._line(*self._pinch_for(mid, _tilt(self.headings.pour, np.radians(var.carry_tilt_deg)) @ upright), 1.5,
                       gripper.CLOSED)
        back = above - 0.13 * _unit(self.headings.pour)
        self._line(back, mat, 1.8, gripper.CLOSED)
        self._line(above, mat, 1.2, gripper.CLOSED)
        self.plan.append(functools.partial(self._pour, pose))

    def _pour(self, pose, snap):
        """Tips, drains and comes upright, with the grasp as it is after the carry."""
        self._measure(snap)
        var = self.variant
        # The vessel turned a little in the jaws on the way, and this brings it level before it tips.
        self._line(*pose(0.0), 0.3, gripper.CLOSED)
        ends = np.cumsum([0.0] + [s for _, s in TILTS])
        degs = [0.0] + [a for a, _ in TILTS]
        full = np.radians(var.pour_deg)
        self._path(lambda u: pose(min(full, np.radians(np.interp(u * ends[-1], ends, degs)))), ends[-1], gripper.CLOSED,
                   ease=False)
        self._hold(DRAIN_S, gripper.CLOSED)
        self.plan.append(functools.partial(self._upright, pose, full))

    def _upright(self, pose, full, snap):
        self._measure(snap)
        self._line(*pose(full), 0.4, gripper.CLOSED)
        self._path(lambda u: pose(full * (1 - u)), 3.0, gripper.CLOSED)
        above, mat = pose(0.0)
        self._line(above - 0.13 * _unit(self.headings.pour), mat, 1.0, gripper.CLOSED)
        self._hold(0.2, gripper.CLOSED)
        self.plan.append(self._put_back)

    def _put_back(self, snap):
        self._measure(snap)
        var = self.variant
        level = el.rot_z(np.radians(self.seed.yaw_deg))
        spot = spot_of(self.seed)
        over = spot + np.array([0.0, 0.0, self.seed.lift])
        if self.seed.withdraw:
            before = over - self.seed.withdraw * _unit(self.headings.grasp)
            self._line(*self._pinch_for(before, level), 1.8, gripper.CLOSED)
            self._line(*self._pinch_for(over, level), WITHDRAW_S, gripper.CLOSED)
        else:
            self._line(*self._pinch_for(over, level), 1.8, gripper.CLOSED)
        self._line(*self._pinch_for(spot + np.array(var.put_down) + np.array([0, 0, 0.0008 - var.press]), level), 1.0,
                   gripper.CLOSED)
        self._hold(0.3, gripper.CLOSED)
        if var.let_go:
            self._hold(0.7, gripper.OPEN)
            p, m = self.kin.fk(self.q)
            self._line(p - m[:, 2] * (PRE + 0.02), m, 1.2, gripper.OPEN)
        if var.nudge:
            self._nudge()
        self._hold(HOLD_S, gripper.OPEN if var.let_go else gripper.CLOSED)

    def _nudge(self):
        """Touches the glass with the closed jaws from the robot's side and backs off again."""
        heading = self.headings.pour
        mat = grasp_mat(heading, np.radians(self.pitch))
        touch = place_of(self.seed) + np.array([0.0, 0.0, 0.07]) - (TUMBLER.r_top + 0.010) * _unit(heading)
        self._line(touch - 0.10 * _unit(heading), mat, 1.5, gripper.CLOSED)
        self._line(touch, mat, 1.0, gripper.CLOSED)
        self._line(touch - 0.10 * _unit(heading), mat, 1.0, gripper.CLOSED)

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


def _rotvec(rv):
    import mujoco

    a = float(np.linalg.norm(rv))
    if a < 1e-12:
        return np.eye(3)
    quat = np.zeros(4)
    mujoco.mju_axisAngle2Quat(quat, np.asarray(rv) / a, a)
    return el.mat_of(quat)


def nominal(vessel, seed=Seed()):
    """The pinch poses of the whole task, a few per motion, with the grasp exactly as planned."""
    head = headings(seed)
    mat = grasp_mat(head.grasp, np.radians(hand_pitch(vessel, seed)))
    at = spot_of(seed) + np.array([0.0, 0.0, VESSELS[vessel].grasp_z])
    turned = el.rot_z(head.pour - head.grasp) @ mat

    def pour(tilt):
        pos, r = pour_pose(vessel, seed, tilt)
        return pos + r @ np.array([0.0, 0.0, VESSELS[vessel].grasp_z]), r @ turned

    above = pour(0.0)
    back = (above[0] - 0.13 * _unit(head.pour), turned)
    up = at + np.array([0.0, 0.0, seed.lift])
    keys = [(at - mat[:, 2] * (PRE + 0.03), mat), (at, mat), (up, mat)]
    keys += [(up - seed.withdraw * _unit(head.grasp), mat)] if seed.withdraw else []
    keys += [back, above]
    keys += [pour(np.radians(a)) for a in np.linspace(10.0, POUR_DEG, 10)]
    poses = [keys[0]]
    for (p0, m0), (p1, m1) in zip(keys, keys[1:]):
        rv = ik._rotation_error(m0, m1)
        poses += [(p0 + (p1 - p0) * u, _rotvec(rv * u) @ m0) for u in (0.25, 0.5, 0.75, 1.0)]
    return poses


def follow(kin, q, poses):
    """(the joints at each pose, the smallest singular value of the Jacobian) from q on; raises ik.Unreachable."""
    import mujoco

    model, qs, least = kin.model, [], np.inf
    limits = np.array([model.jnt_range[model.joint(j).id] for j in JOINTS])
    jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    for pos, mat in poses:
        new = kin.solve(pos, mat, q)
        if qs and np.abs(new - q).max() > 0.8:
            raise ik.Unreachable(float(np.abs(new - q).max()))
        # The real grasp differs a little from the planned one, so a joint needs room to its limit.
        if (new - limits[:, 0]).min() < LIMIT_ROOM or (limits[:, 1] - new).min() < LIMIT_ROOM:
            raise ik.Unreachable(0.0)
        q = new
        kin.fk(q)
        mujoco.mj_comPos(model, kin.data)
        mujoco.mj_jacSite(model, kin.data, jp, jr, kin.site)
        least = min(least, np.linalg.svd(np.vstack([jp[:, kin.dofs], jr[:, kin.dofs]]), compute_uv=False).min())
        qs.append(q)
    return qs, float(least)


def start_q(vessel, seed=Seed()):
    """The posture to start in, from which the whole task stays farthest from a singularity and touches nothing."""
    kin = el._Kinematics(build(vessel, seed, loose=False))
    poses = nominal(vessel, seed)
    pan = np.arctan2(seed.spot[1], seed.spot[0])
    best, tried = None, []
    for dp in (-np.pi, 0.0):
        for lift in (-2.0, -1.0):
            for elbow in (1.6, -1.6):
                for w1 in (-3.1, -1.5, 0.0, 1.5):
                    for w2 in (-1.57, 1.57):
                        for w3 in (0.0, np.pi):
                            try:
                                q = ik.solve(kin.model, *poses[0], np.array([pan + dp, lift, elbow, w1, w2, w3]))
                                if any(np.abs(q - o).max() < 0.05 for o in tried):
                                    continue
                                tried.append(q)
                                qs, least = follow(kin, q, poses)
                            except ik.Unreachable:
                                continue
                            # The open jaws are around the vessel at the grasp and touch nothing there either.
                            if any(el._robot_touches(kin.model, x) for x in qs):
                                continue
                            if best is None or least > best[0]:
                                best = (least, q)
    if best is None:
        raise ik.Unreachable(np.inf)
    return best[1]


SECONDS = 45.0  # Longer than the expert's plan, which ends the run when it is done.


def plan_seconds(seed=Seed(), variant=Variant()):
    """How long the whole run lasts, so the judge can tell a record that was cut short."""
    grasp = 0.3 + 0.8 + 1.0 + 0.2 + CLOSE_S + 0.4 + 0.8 + 0.2
    carry = 1.8 + 1.2 + (1.5 if variant.carry_tilt_deg else 0.0)
    pour = 0.3 + sum(s for _, s in TILTS) + DRAIN_S
    upright = 0.4 + 3.0 + 1.0 + 0.2
    put_back = 1.8 + 1.0 + 0.3 + (0.7 + 1.2 if variant.let_go else 0.0) + (1.5 + 1.0 + 1.0 if variant.nudge else 0.0)
    return grasp + carry + pour + upright + put_back + HOLD_S + (2 * WITHDRAW_S if seed.withdraw else 0.0)


@dataclass
class Run:
    """What the judge reads, plus the names a renderer needs."""
    episode: harness.Episode
    glass: np.ndarray  # (n, 8), the glass's pose stream.
    ice: dict  # Name -> (n, 8) pose stream.
    liquid: np.ndarray  # (n, particles, 3), the liquid to pour first.
    liquid_t: np.ndarray  # (n,), when each row of liquid was read.
    arm: list  # Per sample, the (geom name, geom name) pairs of what the arm's links touched.
    glass_contacts: list  # As arm, of what the glass touched but for its ice, the liquid and what it stands on.


def run(vessel="pitcher", seed=Seed(), variant=Variant(), *, observe=None, seconds=SECONDS):
    """Builds the scene and runs the expert through harness.run; returns (model, Run).

    observe(t, qpos, ctrl) gets every sample, the start at t = 0 included, and frame() turns a qpos into poses.
    """
    import mujoco

    model = build(vessel, seed)
    counts = [(prefix, v.particles) for prefix, v in liquids(vessel)]
    glass_adr = model.jnt_qposadr[model.joint(GLASS).id]
    ice_adr = [model.jnt_qposadr[model.joint(n).id] for n in ice_names()]
    glass, ice, liquid, liquid_t, arm, glass_contacts = [], [], [], [], [], []
    look = mujoco.MjData(model)
    on_arm = np.array([model.body(b).name in el.ROBOT_BODIES for b in model.geom_bodyid])

    bodies = [model.body(b).name for b in model.geom_bodyid]
    on_glass = np.array([b == GLASS for b in bodies])
    usual = np.array([b.startswith((pour_judge.ICE, pour_judge.LIQUID)) for b in bodies]) | on_glass
    usual[model.geom(seed.glass_on).id] = True

    def part(g):
        # The arm's own geoms have no names, so their link's name stands for them.
        return model.geom(g).name or model.body(model.geom_bodyid[g]).name

    def keep(t, qpos):
        glass.append((t, *qpos[glass_adr:glass_adr + 7]))
        ice.append([(t, *qpos[a:a + 7]) for a in ice_adr])
        liquid_t.append(t)
        liquid.append(np.concatenate([_points(model, qpos, p, n) for p, n in counts]).astype(np.float32))
        # The harness records the contacts of the gripper and the vessel, but not of the arm's links or the glass.
        look.qpos[:] = qpos
        mujoco.mj_fwdPosition(model, look)  # As the harness reads its own contacts.
        # Two links against each other count too.
        # No pair of them had to be left out: MuJoCo skips each link and its neighbour itself, and none of the others
        # touch in the start postures or in the two recorded café runs.
        one, other = look.contact.geom.T
        pairs = look.contact.geom[on_arm[one] | on_arm[other]]
        arm.append([(part(a), part(b)) for a, b in pairs])
        pairs = look.contact.geom[(on_glass[one] & ~usual[other]) | (on_glass[other] & ~usual[one])]
        glass_contacts.append([(part(a), part(b)) for a, b in pairs])

    def watch(t, qpos, ctrl):
        keep(t, qpos)
        if observe is not None:
            observe(t, qpos, ctrl)

    # The harness reports every sample but the first, which is the model's own start state with the arm at q0.
    q0 = start_q(vessel, seed)
    first = model.qpos0.copy()
    first[[model.jnt_qposadr[model.joint(j).id] for j in JOINTS]] = q0
    keep(0.0, first)
    if observe is not None:
        ctrl = np.zeros(model.nu)
        ctrl[[model.actuator(a).id for a in harness.ARM_ACTUATORS]] = q0
        ctrl[model.actuator(gripper.ACTUATOR).id] = gripper.OPEN
        observe(0.0, first.copy(), ctrl)
    # The glass is not named as an object, because the harness would then keep every contact of the drink in it.
    episode = harness.run(model, Expert(vessel, seed, variant), objects=[VESSEL], seconds=seconds,
                          start_q=q0, observe=watch)
    ice = np.array(ice)
    cubes = {n: ice[:, k] for k, n in enumerate(ice_names())}
    return model, Run(episode, np.array(glass), cubes, np.array(liquid), np.array(liquid_t), arm, glass_contacts)


def frame(model, vessel, qpos):
    """The poses a renderer needs from one observed qpos.

    Returns {"vessel", "glass", "ice_0", ...: (x, y, z, qw, qx, qy, qz)} and {liquid prefix: (particles, 3) positions},
    all in the world and in metres; a body's origin is the middle of its base, and a cube's its centre.
    """
    bodies = {n: qpos[model.jnt_qposadr[model.joint(n).id]:][:7].copy() for n in (VESSEL, GLASS, *ice_names())}
    return bodies, {prefix: _points(model, qpos, prefix, v.particles) for prefix, v in liquids(vessel)}


def verdict(vessel, seed, result, variant=Variant()):
    """The judge's verdict, or FAIL with "integrity" when the run ended in an error or its audit is not clean."""
    e = result.episode
    if e.error is not None or not e.audit.clean():
        return pour_judge.Verdict("FAIL", ["integrity"], {"error": e.error, "audit": str(e.audit)})
    return pour_judge.judge(e.stream[VESSEL], result.glass, result.ice, result.liquid, result.liquid_t, e.contacts,
                            result.glass_contacts, e.load, e.pinch, result.arm, geometry(vessel, seed), e.dt,
                            plan_seconds(seed, variant))


# name: (variant, the checks that must be among the failed ones)
CONTROLS = {
    "poured_beside_the_glass": (Variant(aim=0.065), {"poured", "aimed", "spill_within_limit"}),
    "tilted_too_little": (Variant(pour_deg=62.0), {"poured"}),
    "tipped_on_the_way": (Variant(carry_tilt_deg=85.0), {"carried", "poured"}),
    "vessel_hits_the_glass": (Variant(low=0.12), {"glass_still", "contents_stayed", "only_the_vessel"}),
    "put_down_off_its_spot": (Variant(put_down=(-0.03, 0.02, 0.0)), {"returned"}),
    "pressed_into_the_counter": (Variant(press=0.012), {"within_rating"}),
    "never_let_go": (Variant(let_go=False), {"let_go", "clear"}),
    "hand_too_level": (Variant(pitch_deg=24.0), {"arm_free"}),
    "jaws_touch_the_glass": (Variant(nudge=True), {"only_the_vessel"}),
}


# The wrist is lowest at the espresso cup, so a hand too level shows there.
CONTROL_VESSEL = {"hand_too_level": "cup"}


def outcome(vessel, seed=Seed(), variant=Variant()):
    """Runs one episode and returns only (error, whether the audit is clean, verdict), which a worker can send back."""
    _, result = run(vessel, seed, variant)
    e = result.episode
    # The judge reads the names only, and without the points the contacts take a fraction of the memory.
    for i, pairs in enumerate(e.contacts):
        e.contacts[i] = [(sys.intern(p[0]), sys.intern(p[1])) for p in pairs]
    return e.error, e.audit.clean(), verdict(vessel, seed, result, variant)
