# SPDX-License-Identifier: Apache-2.0
"""The harness that owns a task's simulation, steps it for a controller and keeps the integrity audit.

Only this module holds MjModel and MjData.
A controller gets a read-only Snapshot each physics step and returns actuator commands; an observer gets copies.
The audit records every change of physical state or of the model that no command and no scheduled intervention
explains, the contact stream of the task objects and the gripper, and the pinch-site pose.
"""
import threading
from dataclasses import dataclass, field
from types import MappingProxyType

import numpy as np

from expected import HOME, JOINTS

from . import gripper

ARM_ACTUATORS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
# Actuator gain and bias are checked on their own, against the schedule, because the torque cut changes the arm's.
SCHEDULED = ("actuator_gainprm", "actuator_biasprm")
# Arrays above this size (the mesh and BVH geometry) are compared a slice per step, round robin, and in full at the end.
PER_STEP_MAX_BYTES = 1 << 20
LARGE_SLICE_BYTES = 1 << 19
# Models inside a run, so a second run cannot take the first one's torque cut as its baseline.
_ACTIVE = set()
_ACTIVE_LOCK = threading.Lock()


@dataclass(frozen=True)
class Snapshot:
    t: float
    q: np.ndarray  # The six arm joint positions, in JOINTS order.
    qd: np.ndarray  # Their velocities.
    grip: float  # The gripper command in force, 0 open to 255 closed.
    objects: MappingProxyType  # Object name -> pose (x, y, z, qw, qx, qy, qz); empty for a policy without privileges.


@dataclass(frozen=True)
class Schedule:
    """The interventions a seed fixes in advance: forces on objects and the arm torque cut."""

    forces: tuple = ()  # (t0, t1, body name, 6-vector force and torque in world coordinates)
    torque_cut: tuple | None = None  # (t0, t1): the arm actuators' gain and bias are zero in [t0, t1).

    def force_on(self, t, body):
        total = np.zeros(6)
        for t0, t1, name, wrench in self.forces:
            if name == body and t0 <= t < t1:
                total += np.asarray(wrench, dtype=float)
        return total

    def cut(self, t):
        return self.torque_cut is not None and self.torque_cut[0] <= t < self.torque_cut[1]

    def force_at_step(self, step, dt, body):
        """force_on for physics step step, counted in whole steps so float time cannot add or drop one."""
        total = np.zeros(6)
        for t0, t1, name, wrench in self.forces:
            if name == body and _step_of(t0, dt) <= step < _step_of(t1, dt):
                total += np.asarray(wrench, dtype=float)
        return total

    def cut_at_step(self, step, dt):
        """cut for physics step step, counted in whole steps."""
        return self.torque_cut is not None and _step_of(self.torque_cut[0], dt) <= step < _step_of(self.torque_cut[1], dt)


def _step_of(t, dt):
    """The first physics step that starts at or after time t."""
    return int(np.ceil(t / dt - 1e-9))


@dataclass
class Audit:
    state_writes: int = 0  # Steps whose starting qpos, qvel, time or active equality constraints were written.
    force_mismatch: int = 0  # Steps whose applied body wrenches or generalized forces differed from the schedule.
    ctrl_mismatch: int = 0  # Steps whose actuator controls differed from what the controller commanded.
    param_mismatch: int = 0  # Steps whose actuator gain or bias differed from the schedule or from the last step's.
    model_changed: int = 0  # Steps where any model array or simulation option differed from its value at the start.
    cut_force_max: float = 0.0  # The largest arm actuator force seen during the torque cut, N or N m.

    def clean(self):
        return not (self.state_writes or self.force_mismatch or self.ctrl_mismatch or self.param_mismatch
                    or self.model_changed)


@dataclass
class Episode:
    stream: dict  # Object name -> array (N, 8) of t and pose, from t = 0, one row per physics step.
    pinch: np.ndarray  # (N, 8): t, pinch-site position and quaternion.
    contacts: list  # Per sample: tuples (geom name 1, geom name 2, point (3,), normal (3,) from geom 1 to geom 2).
    audit: Audit
    error: str | None
    dt: float
    grip: np.ndarray = field(default_factory=lambda: np.zeros(0))  # The gripper command per sample.
    joints: dict = field(default_factory=dict)  # Joint name -> array (N, 2) of t and position, for joints= names.
    # (N, 7): t, then the net force (N) and the net moment about the pinch site (N m) that the gripper puts on
    # everything it touches, along the pinch site's own axes, as a gripper's rating is given.
    # Each row covers the step that ends at t.
    load: np.ndarray = field(default_factory=lambda: np.zeros((0, 7)))


def _model_state(model):
    """Every array of the model and every simulation option, copied, except the scheduled actuator parameters."""
    state = {}
    for name in dir(model):
        if name.startswith("_") or name in SCHEDULED:
            continue
        value = getattr(model, name)
        if isinstance(value, np.ndarray):
            state[name] = value.copy()
    for name in dir(model.opt):
        if not name.startswith("_") and not callable(getattr(model.opt, name)):
            state["opt." + name] = np.array(getattr(model.opt, name)).copy()
    return state


def _differs(model, state):
    """The names whose current value differs from state."""
    changed = []
    for name, value in state.items():
        current = getattr(model.opt, name[4:]) if name.startswith("opt.") else getattr(model, name)
        if not np.array_equal(np.asarray(current), value):
            changed.append(name)
    return changed


class _Watch:
    """Compares the model with its starting state every step, at the cost of one copy of its small arrays.

    The small arrays, every array option and every scalar option are compared every step.
    The mesh and BVH arrays above PER_STEP_MAX_BYTES are compared one LARGE_SLICE_BYTES slice per step, round robin,
    so a change to them is seen if it lasts sweep_steps(model) steps or is still there when the run ends.
    """

    def __init__(self, model, state):
        self.model = model
        names = [k for k in state if not k.startswith("opt.") and 0 < state[k].nbytes <= PER_STEP_MAX_BYTES]
        large = [k for k in state if not k.startswith("opt.") and state[k].nbytes > PER_STEP_MAX_BYTES]
        opt_arrays = [k for k in state if k.startswith("opt.") and isinstance(getattr(model.opt, k[4:]), np.ndarray)]
        self.scalars = {k[4:]: state[k] for k in state if k.startswith("opt.") and k not in opt_arrays}
        self.views = [getattr(model, k).reshape(-1).view(np.uint8) for k in names]
        self.views += [getattr(model.opt, k[4:]).reshape(-1).view(np.uint8) for k in opt_arrays]
        self.base = np.concatenate(self.views)
        self.slices = []
        for k in large:
            view, base = getattr(model, k).reshape(-1).view(np.uint8), state[k].reshape(-1).view(np.uint8)
            for i in range(0, view.size, LARGE_SLICE_BYTES):
                self.slices.append((view[i:i + LARGE_SLICE_BYTES], base[i:i + LARGE_SLICE_BYTES]))
        self.next = 0

    def changed(self):
        if self.slices:
            view, base = self.slices[self.next]
            self.next = (self.next + 1) % len(self.slices)
            if not np.array_equal(view, base):
                return True
        if not np.array_equal(np.concatenate(self.views), self.base):
            return True
        return any(getattr(self.model.opt, k) != v for k, v in self.scalars.items())


def sweep_steps(model):
    """How many steps the round-robin check takes to cover every large array once."""
    return max(1, len(_Watch(model, _model_state(model)).slices))


def _restore(model, state, names):
    for name in names:
        if name.startswith("opt."):
            current = getattr(model.opt, name[4:])
            if isinstance(current, np.ndarray):
                current[...] = state[name]
            else:
                setattr(model.opt, name[4:], type(current)(state[name]))
        else:
            getattr(model, name)[...] = state[name]


def run(model, controller, *, objects, seconds, schedule=Schedule(), observe=None, privileged=True, start_q=HOME,
        tamper=None, joints=(), machine=None):
    """Runs controller for at most seconds and returns the Episode.

    objects names the free-jointed bodies the judge reads.
    joints names slide or hinge joints of the scene (a button, a lever) whose positions the judge reads.
    machine drives the scene's own actuators, those of neither the arm nor the gripper, as the equipment's controller
    would.
    Its reset() is called before the first step and its act(t, objects) returns {actuator name: control}.
    It never sees or sets anything of the robot.
    tamper(model, data, step) is a test hook that stands for code which should not exist.
    The audit sees, at the step where it happens: a change to qpos, qvel, time or active equality constraints, to applied
    forces, to controls, to any actuator gain or bias, to any simulation option and to any model array up to
    PER_STEP_MAX_BYTES.
    A parameter or constraint changed just before the controller ends the loop is seen when the run ends.
    What the controller writes into the simulation data while reset() or act() runs is seen when it returns, before the
    harness writes its own values.
    The schedule and the command are copied, so a reference the controller kept cannot change them later.
    A change to a larger mesh or BVH array is seen if it lasts sweep_steps(model) steps or is still there at the end.
    A controller exception or a non-finite state ends the episode with error set, never with a raised exception.
    Any model array or simulation option that was changed is put back when the run ends.
    A second run on a model that is already in a run raises RuntimeError.
    """
    with _ACTIVE_LOCK:
        if id(model) in _ACTIVE:
            raise RuntimeError("this model is already in a run")
        _ACTIVE.add(id(model))
    try:
        return _run(model, controller, tuple(objects), seconds, _frozen(schedule), observe, privileged, start_q, tamper,
                    tuple(joints), machine)
    finally:
        with _ACTIVE_LOCK:
            _ACTIVE.discard(id(model))


def _frozen(schedule):
    # A read-only copy, so a controller that kept a reference to a wrench cannot change the push it gets.
    forces = []
    for t0, t1, name, wrench in schedule.forces:
        w = np.array(wrench, dtype=float)
        w.setflags(write=False)
        forces.append((float(t0), float(t1), name, w))
    cut = None if schedule.torque_cut is None else tuple(float(t) for t in schedule.torque_cut)
    return Schedule(tuple(forces), cut)


def _run(model, controller, objects, seconds, schedule, observe, privileged, start_q, tamper, joints=(),
         machine=None):
    import mujoco

    bad_state = (mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL,
                 mujoco.mjtWarning.mjWARN_BADQACC)
    data = mujoco.MjData(model)
    arm_q = np.array([model.jnt_qposadr[model.joint(j).id] for j in JOINTS])
    arm_v = np.array([model.jnt_dofadr[model.joint(j).id] for j in JOINTS])
    arm_act = np.array([model.actuator(a).id for a in ARM_ACTUATORS])
    grip_act = model.actuator(gripper.ACTUATOR).id
    obj_q = {name: model.jnt_qposadr[model.body(name).jntadr[0]] for name in objects}
    obj_body = {name: model.body(name).id for name in objects}
    joint_q = {name: model.jnt_qposadr[model.joint(name).id] for name in joints}
    for name in joints:
        one_dof = (int(mujoco.mjtJoint.mjJNT_SLIDE), int(mujoco.mjtJoint.mjJNT_HINGE))
        if int(model.jnt_type[model.joint(name).id]) not in one_dof:
            raise ValueError(f"joint {name} is not a slide or hinge joint")
    machine_act = {model.actuator(a).name: a for a in range(model.nu) if a not in set(arm_act.tolist()) | {grip_act}}
    site = model.site(gripper.PINCH_SITE).id
    object_ids = {model.body(name).id for name in objects}

    def in_object(body):
        # A geom belongs to an object when the object body is the geom's body or one of its ancestors.
        while body:
            if body in object_ids:
                return True
            body = model.body_parentid[body]
        return False

    tracked = {g for g in range(model.ngeom) if gripper.is_gripper_geom(model, g) or in_object(model.geom_bodyid[g])}
    gripper_geoms = {g for g in tracked if gripper.is_gripper_geom(model, g)}
    gain0, bias0 = model.actuator_gainprm[arm_act].copy(), model.actuator_biasprm[arm_act].copy()
    others = np.array([a for a in range(model.nu) if a not in set(arm_act.tolist())], dtype=int)
    other_gain0, other_bias0 = model.actuator_gainprm[others].copy(), model.actuator_biasprm[others].copy()
    model0 = _model_state(model)
    watch = _Watch(model, model0)

    data.qpos[arm_q] = start_q
    data.ctrl[arm_act] = start_q
    data.ctrl[grip_act] = gripper.OPEN
    mujoco.mj_forward(model, data)
    audit = Audit()
    streams = {name: [] for name in objects}
    joint_streams = {name: [] for name in joints}
    pinch, contacts, grips, loads = [], [], [], []
    error = None

    def sample():
        for name in objects:
            a = obj_q[name]
            streams[name].append((data.time, *data.qpos[a:a + 7]))
        for name, a in joint_q.items():
            joint_streams[name].append((data.time, data.qpos[a]))
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, data.site_xmat[site])
        pinch.append((data.time, *data.site_xpos[site], *quat))
        grips.append(float(data.ctrl[grip_act]))
        found = []
        for c in data.contact[:data.ncon]:
            if c.geom1 in tracked or c.geom2 in tracked:
                found.append((model.geom(c.geom1).name, model.geom(c.geom2).name, c.pos.copy(), c.frame[:3].copy()))
        contacts.append(found)

    def load():
        # Read right after a step, while the contacts and their solved forces still belong together.
        force, moment, f6 = np.zeros(3), np.zeros(3), np.zeros(6)
        for i in range(data.ncon):
            c = data.contact[i]
            first = c.geom1 in gripper_geoms
            # The jaws against each other load nothing outside the gripper.
            if first == (c.geom2 in gripper_geoms):
                continue
            mujoco.mj_contactForce(model, data, i, f6)
            frame = c.frame.reshape(3, 3).T
            # The contact force acts on geom 2, and its opposite on geom 1.
            w, tau = (frame @ f6[:3], frame @ f6[3:]) if first else (-frame @ f6[:3], -frame @ f6[3:])
            force += w
            moment += np.cross(c.pos - data.site_xpos[site], w) + tau
        own = data.site_xmat[site].reshape(3, 3).T
        loads.append((data.time, *(own @ force), *(own @ moment)))

    sample()
    loads.append((data.time, *np.zeros(6)))
    last_gain, last_bias = gain0.copy(), bias0.copy()

    def inputs():
        # Everything in data that the next step reads and only the harness may write.
        # Equality constraints (the gripper linkage) count as state: nothing may switch them.
        return {"state": (data.qpos.copy(), data.qvel.copy(), np.array([data.time]), data.eq_active.copy(),
                          data.mocap_pos.copy(), data.mocap_quat.copy(), data.act.copy()),
                "ctrl": (data.ctrl.copy(),),
                "force": (data.xfrc_applied.copy(), data.qfrc_applied.copy())}

    def audit_inputs(want):
        # Each group that differs from want counts once, in its own counter.
        now = inputs()
        moved = {k for k in now if not all(np.array_equal(a, b) for a, b in zip(now[k], want[k]))}
        audit.state_writes += "state" in moved
        audit.ctrl_mismatch += "ctrl" in moved
        audit.force_mismatch += "force" in moved

    left = inputs()

    def params_moved():
        return not (np.array_equal(model.actuator_gainprm[arm_act], last_gain)
                    and np.array_equal(model.actuator_biasprm[arm_act], last_bias)
                    and np.array_equal(model.actuator_gainprm[others], other_gain0)
                    and np.array_equal(model.actuator_biasprm[others], other_bias0))

    # Read before reset runs controller code, which could change the model.
    dt = model.opt.timestep
    # The torque cut and any tampering write the model, so it is restored however the run ends, reset included.
    try:
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            error = "the start state is not finite"
        else:
            try:
                controller.reset(_snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged))
            except Exception as exc:  # noqa: BLE001 - as in act(), a controller failure is a scored outcome.
                error = f"controller reset raised {type(exc).__name__}: {exc}"
            if machine is not None and error is None:
                try:
                    machine.reset()
                except Exception as exc:  # noqa: BLE001 - as for the controller.
                    error = f"machine reset raised {type(exc).__name__}: {exc}"
            audit_inputs(left)
        # Rounded down, so the last sample is never later than seconds.
        steps = 0 if error else int(np.floor(seconds / dt + 1e-9))
        for step in range(steps):
            command = None
            try:
                command = controller.act(_snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged))
            except Exception as exc:  # noqa: BLE001 - a controller failure is a scored outcome, not a crash.
                error = f"controller raised {type(exc).__name__}: {exc}"
            if command is not None and error is None:
                try:
                    arm_cmd, grip_cmd = command
                    # Copied, so the controller cannot change the command after the harness has read it.
                    arm_cmd, grip_cmd = np.array(arm_cmd, dtype=float), float(grip_cmd)
                    finite = np.all(np.isfinite(arm_cmd)) and np.isfinite(grip_cmd)
                    if arm_cmd.shape != (len(ARM_ACTUATORS),) or not finite:
                        raise ValueError(f"arm target of shape {arm_cmd.shape}, grip {grip_cmd}")
                except Exception as exc:  # noqa: BLE001 - reading the command runs controller code too.
                    error = f"controller returned a malformed command: {type(exc).__name__}: {exc}"
            driven = {}
            if machine is not None and command is not None and error is None:
                try:
                    poses = {name: data.qpos[a:a + 7].copy() for name, a in obj_q.items()}
                    driven = {machine_act[n]: float(v) for n, v in machine.act(float(data.time), poses).items()}
                    if not np.all(np.isfinite(list(driven.values()))):
                        raise ValueError("a control that is not finite")
                except Exception as exc:  # noqa: BLE001 - a machine failure is a scored outcome too.
                    error = f"machine raised {type(exc).__name__}: {exc}"
            # Whatever the controller wrote into data while it ran is seen here, before the harness writes it again.
            audit_inputs(left)
            if error is not None or command is None:
                break
            # Checked before the harness writes them again, so a change made while the controller ran is not erased.
            if not (np.array_equal(model.actuator_gainprm[arm_act], last_gain)
                    and np.array_equal(model.actuator_biasprm[arm_act], last_bias)):
                audit.param_mismatch += 1
            data.ctrl[arm_act] = arm_cmd
            data.ctrl[grip_act] = grip_cmd
            for a, v in driven.items():
                data.ctrl[a] = v
            cut = schedule.cut_at_step(step, dt)
            model.actuator_gainprm[arm_act] = 0.0 if cut else gain0
            model.actuator_biasprm[arm_act] = 0.0 if cut else bias0
            last_gain, last_bias = model.actuator_gainprm[arm_act].copy(), model.actuator_biasprm[arm_act].copy()
            for name, body in obj_body.items():
                data.xfrc_applied[body] = schedule.force_at_step(step, dt, name)
            if tamper is not None:
                tamper(model, data, step)
            # The audit compares what is about to be simulated with what the schedule and the last step allow.
            want = dict(left)
            ctrl = left["ctrl"][0].copy()
            ctrl[arm_act], ctrl[grip_act] = arm_cmd, grip_cmd
            for a, v in driven.items():
                ctrl[a] = v
            want["ctrl"] = (ctrl,)
            xfrc = np.zeros_like(data.xfrc_applied)
            for name, body in obj_body.items():
                xfrc[body] = schedule.force_at_step(step, dt, name)
            # The schedule only ever applies body wrenches, so generalized forces must stay zero.
            want["force"] = (xfrc, np.zeros_like(data.qfrc_applied))
            audit_inputs(want)
            want_gain, want_bias = (0.0 * gain0, 0.0 * bias0) if cut else (gain0, bias0)
            if not (np.array_equal(model.actuator_gainprm[arm_act], want_gain)
                    and np.array_equal(model.actuator_biasprm[arm_act], want_bias)):
                audit.param_mismatch += 1
            # No other actuator has a scheduled change, so its gain and bias must keep their starting values.
            elif not (np.array_equal(model.actuator_gainprm[others], other_gain0)
                      and np.array_equal(model.actuator_biasprm[others], other_bias0)):
                audit.param_mismatch += 1
            if watch.changed():
                audit.model_changed += 1
            resets = [data.warning[w].number for w in bad_state]
            mujoco.mj_step(model, data)
            # MuJoCo resets the data to a finite state when it meets a bad position, velocity or acceleration,
            # so finiteness alone misses it.
            if [data.warning[w].number for w in bad_state] != resets:
                error = "simulation became unstable (MuJoCo reset the state)"
                break
            if cut:
                audit.cut_force_max = max(audit.cut_force_max, float(np.abs(data.actuator_force[arm_act]).max()))
            if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
                error = "simulation became unstable"
                break
            left = inputs()
            load()
            # Collisions for the new state, so a sample's contacts and poses describe the same instant.
            mujoco.mj_fwdPosition(model, data)
            sample()
            if observe is not None:
                observe(data.time, data.qpos.copy(), data.ctrl.copy())
    finally:
        # The controller may have changed a parameter or a constraint and then left the loop early.
        if params_moved():
            audit.param_mismatch += 1
        model.actuator_gainprm[arm_act], model.actuator_biasprm[arm_act] = gain0, bias0
        model.actuator_gainprm[others], model.actuator_biasprm[others] = other_gain0, other_bias0
        changed = _differs(model, model0)
        # A change to the large arrays shows only here, so it is counted once.
        if changed and not audit.model_changed:
            audit.model_changed += 1
        _restore(model, model0, changed)
    return Episode({k: np.array(v) for k, v in streams.items()}, np.array(pinch), contacts, audit, error,
                   model.opt.timestep, np.array(grips), {k: np.array(v) for k, v in joint_streams.items()},
                   np.array(loads))


def _snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged):
    objects = {name: data.qpos[a:a + 7].copy() for name, a in obj_q.items()} if privileged else {}
    return Snapshot(float(data.time), data.qpos[arm_q].copy(), data.qvel[arm_v].copy(), float(data.ctrl[grip_act]),
                    MappingProxyType(objects))
