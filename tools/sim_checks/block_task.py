# SPDX-License-Identifier: Apache-2.0
"""The block task (#71): a parallel-jaw gripper on the UR5e moves a free block into a target zone.

The scene is the studio scene (cameras.studio_spec(), the baseline physics) plus:
- a parallel jaw on the attachment_site frame of wrist_3_link, built here because that body is in the pinned ur5e.xml;
- a free-joint cube resting on the floor under the PICK tool position;
- a contact-free disc marking the zone under the PLACE tool position.

The script drives the arm's own position actuators through the E2 waypoints and opens and closes the jaw.
After the initial state nothing writes the block's pose, and the harness counts any write that does happen.
The gripper is driven by this harness only; it is not part of the runtime's motion-permit claim.
"""
from dataclasses import dataclass

import numpy as np

from block_judge import Zone, judge
from cameras import studio_spec
from expected import HOME, JOINTS, LIFT, PICK, PICK_APPROACH, PLACE, PLACE_APPROACH

ACTUATORS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
WAYPOINTS = {"HOME": HOME, "PICK_APPROACH": PICK_APPROACH, "PICK": PICK, "LIFT": LIFT,
             "PLACE_APPROACH": PLACE_APPROACH, "PLACE": PLACE}

# Tool positions of PICK and PLACE on the floor (expected.py: the site 0.095 m above these points).
PICK_XY = (0.30, 0.40)
# At PICK the jaw travels along (0.610, -0.793) in the world, at -52.4 degrees.
# A start's yaw is measured from there, so yaw 0 puts two block faces square to the pads.
JAW_AXIS = (0.610, -0.793)
JAW_YAW_DEG = -52.4
ZONE = Zone(x=-0.45, y=0.25, radius=0.06)

BLOCK_HALF = 0.025  # m, a 0.05 m cube.
BLOCK_MASS = 0.1  # kg
OPEN = 0.06  # m of travel per finger; the inner faces then stand 0.054 m from the centre.
CLOSED = 0.0  # The jaw closes until the block or the force limit stops it.
FINGER_KP = 300.0
FINGER_FORCE = 15.0  # N

# (waypoint or None to hold, jaw target, seconds); the first 0.5 s is the at-rest lead-in the judge needs.
SCRIPT = (
    (None, OPEN, 0.5),
    ("PICK_APPROACH", OPEN, 2.0),
    ("PICK", OPEN, 1.5),
    (None, OPEN, 0.3),
    (None, CLOSED, 0.8),
    ("LIFT", CLOSED, 1.5),
    ("PLACE_APPROACH", CLOSED, 2.5),
    ("PLACE", CLOSED, 1.5),
    (None, OPEN, 0.8),
    ("PLACE_APPROACH", OPEN, 1.5),
    (None, OPEN, 1.0),
)


# A label for each row of SCRIPT, for the overlay of the video.
PHASES = ("rest", "approach", "descend", "settle", "close the jaw", "lift", "carry", "lower", "open the jaw",
          "retreat", "hold")


def phase_at(t):
    """The PHASES label of the SCRIPT row that runs at t seconds; the last label after the end."""
    end = 0.0
    for label, (_, _, seconds) in zip(PHASES, SCRIPT):
        end += seconds
        if t < end:
            return label
    return PHASES[-1]


@dataclass(frozen=True)
class Start:
    """Where the block starts: an offset from PICK_XY in metres and a yaw in degrees from JAW_YAW_DEG."""
    dx: float = 0.0
    dy: float = 0.0
    yaw_deg: float = 0.0


# The published start set: a 3 x 3 grid of offsets times two yaws.
STARTS = tuple(Start(dx, dy, yaw) for yaw in (0.0, 20.0) for dx in (-0.01, 0.0, 0.01) for dy in (-0.01, 0.0, 0.01))


@dataclass(frozen=True)
class Fault:
    """A change to the nominal run, for the negative controls."""
    never_close: bool = False
    open_in_transport_s: float | None = None  # Seconds into the carry to PLACE_APPROACH when the jaw opens.
    stop_in_transport_s: float | None = None  # Seconds into that carry when the arm and the jaw freeze.
    never_open: bool = False  # Keep the jaw closed at PLACE and through the retreat.
    teleport_m: tuple | None = None  # A pose write: the block is moved by this (dx, dy, dz) once, mid-carry.
    creep_m: float | None = None  # A slow pose write: the block is nudged this far toward the zone every carry step.


def build(start=Start()):
    return build_spec(start).compile()


def build_spec(start=Start()):
    """The block scene as an MjSpec, before it is compiled."""
    import mujoco

    spec = studio_spec()
    jaw = spec.body("wrist_3_link").add_body(name="jaw", pos=[0, 0.1, 0], quat=[-1, 1, 0, 0])
    jaw.add_geom(name="jaw_base", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.05, 0.015, 0.01], pos=[0, 0, 0.01],
                 mass=0.3, rgba=[0.2, 0.2, 0.22, 1])
    for name, sign in (("left", 1), ("right", -1)):
        finger = jaw.add_body(name=f"finger_{name}", pos=[0, 0, 0.02])
        finger.add_joint(name=f"finger_{name}", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[sign, 0, 0],
                         range=[0, OPEN], damping=5)
        finger.add_geom(name=f"pad_{name}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.006, 0.012, 0.03],
                        pos=[sign * 0.006, 0, 0.03], friction=[1.5, 0.02, 0.001], mass=0.05,
                        rgba=[0.62, 0.63, 0.65, 1])
        act = spec.add_actuator(name=f"finger_{name}", target=f"finger_{name}", trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=FINGER_KP)
        act.forcelimited, act.forcerange = 1, [-FINGER_FORCE, FINGER_FORCE]
        act.ctrllimited, act.ctrlrange = 1, [0, OPEN]
    yaw = np.radians(JAW_YAW_DEG + start.yaw_deg)
    block = spec.worldbody.add_body(name="block", pos=[PICK_XY[0] + start.dx, PICK_XY[1] + start.dy, BLOCK_HALF],
                                    quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    block.add_freejoint(name="block")
    block.add_geom(name="block", type=mujoco.mjtGeom.mjGEOM_BOX, size=[BLOCK_HALF] * 3, mass=BLOCK_MASS,
                   friction=[1.0, 0.02, 0.001], rgba=[0.85, 0.15, 0.12, 1])
    spec.worldbody.add_geom(name="zone", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[ZONE.radius, 0.0005, 0],
                            pos=[ZONE.x, ZONE.y, 0.0005], contype=0, conaffinity=0, rgba=[0.1, 0.7, 0.4, 0.5])
    return spec


# Near the end of the 0.8 s close at PICK (4.3 s to 5.1 s), before the lift: a view of the grasp.
GRASP_VIEW_S = 5.0


@dataclass
class Run:
    stream: np.ndarray  # (t, x, y, z, qw, qx, qy, qz) per physics step, from t = 0.
    pose_writes: int  # Steps whose starting block pose differed from where the previous step left it.
    dt: float  # The physics timestep, which is the interval between samples.


def run(model, fault=Fault(), observe=None):
    """Runs SCRIPT (changed by fault) and records the block pose after every physics step.

    observe, if given, is called after every physics step with copies of the time, qpos and ctrl, for checks and
    renders of the same run; it gets no handle on the simulation, so it cannot change the run.
    """
    import mujoco

    data = mujoco.MjData(model)
    arm = [model.actuator(n).id for n in ACTUATORS]
    jaw = [model.actuator("finger_left").id, model.actuator("finger_right").id]
    for joint, value in zip(JOINTS, HOME):
        data.qpos[model.joint(joint).qposadr[0]] = value
    for name in ("finger_left", "finger_right"):
        data.qpos[model.joint(name).qposadr[0]] = OPEN
    data.ctrl[arm], data.ctrl[jaw] = HOME, OPEN
    mujoco.mj_forward(model, data)
    adr = model.joint("block").qposadr[0]
    dt = model.opt.timestep
    rows = [(data.time, *data.qpos[adr:adr + 7])]
    left = data.qpos[adr:adr + 7].copy()
    writes = 0
    q = np.array(HOME)
    frozen = None  # The arm command held after a stop in transport.
    dropped = False  # The jaw was opened in transport and stays open.
    closed_once = False
    for target, grip, seconds in SCRIPT:
        carry = target == "PLACE_APPROACH" and grip == CLOSED
        closed_once = closed_once or grip == CLOSED
        if fault.never_close:
            grip = OPEN
        if fault.never_open and closed_once:
            grip = CLOSED
        q0, q1 = q.copy(), (np.array(WAYPOINTS[target]) if target else q.copy())
        n = int(round(seconds / dt))
        for i in range(n):
            s = (i + 1) / n
            elapsed = (i + 1) * dt
            cmd = q0 + (q1 - q0) * s * s * (3 - 2 * s)
            if carry and fault.stop_in_transport_s is not None and elapsed >= fault.stop_in_transport_s and frozen is None:
                frozen = cmd
            if carry and fault.open_in_transport_s is not None and elapsed >= fault.open_in_transport_s:
                dropped = True
            if carry and fault.teleport_m is not None and i == n // 2:
                data.qpos[adr:adr + 3] += fault.teleport_m
            if carry and fault.creep_m is not None:
                toward = np.array([ZONE.x, ZONE.y]) - data.qpos[adr:adr + 2]
                data.qpos[adr:adr + 2] += fault.creep_m * toward / np.linalg.norm(toward)
            data.ctrl[arm] = cmd if frozen is None else frozen
            data.ctrl[jaw] = OPEN if dropped else (CLOSED if frozen is not None else grip)
            if not np.array_equal(data.qpos[adr:adr + 7], left):
                writes += 1
            mujoco.mj_step(model, data)
            left = data.qpos[adr:adr + 7].copy()
            rows.append((data.time, *left))
            if observe is not None:
                observe(data.time, data.qpos.copy(), data.ctrl.copy())
        q = q1
    return Run(np.array(rows), writes, dt)


def attempt(start=Start(), fault=Fault()):
    """Builds, runs and judges one attempt."""
    result = run(build(start), fault)
    return judge(result.stream, ZONE, result.pose_writes, result.dt)


CONTROLS = {
    # name: (fault or block start, the conditions that must be among the failed ones)
    "never_closes": (Fault(never_close=True), {"lifted", "in_zone"}),
    # Shifted 0.08 m at right angles to JAW_AXIS, so the pads close on air beside the block.
    "closes_beside": (Start(dx=0.0634, dy=0.0488), {"lifted", "in_zone"}),
    # Opens 0.3 s into the 2.5 s carry, well before the zone.
    "opens_in_transport": (Fault(open_in_transport_s=0.3), {"in_zone"}),
    # Freezes arm and jaw 1.0 s into the carry, as a stop would; the block stays in the air, outside the zone.
    "stops_in_transport": (Fault(stop_in_transport_s=1.0), {"in_zone", "settled"}),
    # Reaches PLACE but never opens, so the retreat lifts the block away again.
    "never_releases": (Fault(never_open=True), {"settled"}),
    # One write of 0.05 m mid-carry.
    "pose_write": (Fault(teleport_m=(0.05, 0.0, 0.0)), {"no_pose_write"}),
    # 0.01 mm toward the zone on every carry step (5 mm/s, 12.5 mm in all): far below the stream's jump bound
    # and small enough that the jaw keeps the block, so only the harness's write count can catch it.
    "slow_pose_write": (Fault(creep_m=0.00001), {"no_pose_write"}),
}


def control(name):
    case, _ = CONTROLS[name]
    if isinstance(case, Start):
        return attempt(start=case)
    return attempt(fault=case)


def sweep(starts=STARTS):
    """Verdicts of the nominal script from each start."""
    return [(s, attempt(start=s)) for s in starts]


def counts(results):
    tally = {"PASS": 0, "FAIL": 0, "INCONCLUSIVE": 0}
    for _, v in results:
        tally[v.verdict] += 1
    return tally



BEGIN = "<!-- block task table: python3 tools/evidence/block_sweep.py --write-readme -->"
END = "<!-- end of block task table -->"


def table(results):
    """The README table: one row per start, then the totals with INCONCLUSIVE counted apart."""
    lines = ["| start (dx, dy m; yaw deg) | verdict | failed | lift m | final distance m |",
             "|---|---|---|---|---|"]
    for s, v in results:
        m = v.metrics
        lift = f"{m['max_lift_m']:.3f}" if m else "-"
        dist = f"{m['final_dist_m']:.4f}" if m else "-"
        lines.append(f"| {s.dx:+.2f}, {s.dy:+.2f}; {s.yaw_deg:.0f} | {v.verdict} | {', '.join(v.failed) or '-'} | "
                     f"{lift} | {dist} |")
    c = counts(results)
    judged = c["PASS"] + c["FAIL"]
    lines.append("")
    lines.append(f"PASS {c['PASS']} of {judged} judged starts, FAIL {c['FAIL']}; "
                 f"INCONCLUSIVE {c['INCONCLUSIVE']} of {len(results)} starts, counted apart.")
    return "\n".join(lines)


def readme_block(text):
    """The text between BEGIN and END in README.md, without the marker lines."""
    head, sep, rest = text.partition(BEGIN + "\n")
    body, sep2, _ = rest.partition("\n" + END)
    if not sep or not sep2:
        raise ValueError("README.md has no block task table markers")
    return body
