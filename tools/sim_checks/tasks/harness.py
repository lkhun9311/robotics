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
# Arrays above this size (the mesh and BVH geometry) are compared when the run ends, not every step.
PER_STEP_MAX_BYTES = 1 << 20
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


@dataclass
class Audit:
    state_writes: int = 0  # Steps whose starting qpos or qvel differed from where the previous step left them.
    force_mismatch: int = 0  # Steps whose applied body wrenches or generalized forces differed from the schedule.
    ctrl_mismatch: int = 0  # Steps whose actuator controls differed from what the controller commanded.
    param_mismatch: int = 0  # Steps whose arm actuator gain or bias differed from the schedule.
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
    The mesh and BVH arrays above PER_STEP_MAX_BYTES are compared only at the end, so a change to them that is undone
    within the run is not seen.
    """

    def __init__(self, model, state):
        self.model = model
        names = [k for k in state if not k.startswith("opt.") and 0 < state[k].nbytes <= PER_STEP_MAX_BYTES]
        opt_arrays = [k for k in state if k.startswith("opt.") and isinstance(getattr(model.opt, k[4:]), np.ndarray)]
        self.scalars = {k[4:]: state[k] for k in state if k.startswith("opt.") and k not in opt_arrays}
        self.views = [getattr(model, k).reshape(-1).view(np.uint8) for k in names]
        self.views += [getattr(model.opt, k[4:]).reshape(-1).view(np.uint8) for k in opt_arrays]
        self.base = np.concatenate(self.views)

    def changed(self):
        if not np.array_equal(np.concatenate(self.views), self.base):
            return True
        return any(getattr(self.model.opt, k) != v for k, v in self.scalars.items())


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
        tamper=None):
    """Runs controller for at most seconds and returns the Episode.

    objects names the free-jointed bodies the judge reads.
    tamper(model, data, step) is a test hook that stands for code which should not exist: anything it changes must
    show in the audit.
    A controller exception or a non-finite state ends the episode with error set, never with a raised exception.
    Any model array or simulation option the hook changes is counted and put back when the run ends.
    A second run on a model that is already in a run raises RuntimeError.
    """
    with _ACTIVE_LOCK:
        if id(model) in _ACTIVE:
            raise RuntimeError("this model is already in a run")
        _ACTIVE.add(id(model))
    try:
        return _run(model, controller, objects, seconds, schedule, observe, privileged, start_q, tamper)
    finally:
        with _ACTIVE_LOCK:
            _ACTIVE.discard(id(model))


def _run(model, controller, objects, seconds, schedule, observe, privileged, start_q, tamper):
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
    site = model.site(gripper.PINCH_SITE).id
    tracked = {g for g in range(model.ngeom)
               if gripper.is_gripper_geom(model, g) or model.body(model.geom_bodyid[g]).name in objects}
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
    pinch, contacts, grips = [], [], []
    error = None

    def sample():
        for name in objects:
            a = obj_q[name]
            streams[name].append((data.time, *data.qpos[a:a + 7]))
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, data.site_xmat[site])
        pinch.append((data.time, *data.site_xpos[site], *quat))
        grips.append(float(data.ctrl[grip_act]))
        found = []
        for c in data.contact[:data.ncon]:
            if c.geom1 in tracked or c.geom2 in tracked:
                found.append((model.geom(c.geom1).name, model.geom(c.geom2).name, c.pos.copy(), c.frame[:3].copy()))
        contacts.append(found)

    sample()
    left_q, left_v = data.qpos.copy(), data.qvel.copy()
    try:
        controller.reset(_snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged))
    except Exception as exc:  # noqa: BLE001 - as in act(), a controller failure is a scored outcome.
        error = f"controller reset raised {type(exc).__name__}: {exc}"
    # Rounded down, so the last sample is never later than seconds.
    steps = 0 if error else int(np.floor(seconds / model.opt.timestep + 1e-9))
    # The torque cut and any tampering write the model, so it is restored however the loop ends.
    try:
        for step in range(steps):
            try:
                command = controller.act(_snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged))
            except Exception as exc:  # noqa: BLE001 - a controller failure is a scored outcome, not a crash.
                error = f"controller raised {type(exc).__name__}: {exc}"
                break
            if command is None:
                break
            try:
                arm_cmd, grip_cmd = command
                arm_cmd, grip_cmd = np.asarray(arm_cmd, dtype=float), float(grip_cmd)
                finite = np.all(np.isfinite(arm_cmd)) and np.isfinite(grip_cmd)
                if arm_cmd.shape != (len(ARM_ACTUATORS),) or not finite:
                    raise ValueError(f"arm target of shape {arm_cmd.shape}, grip {grip_cmd}")
            except Exception as exc:  # noqa: BLE001 - reading the command runs controller code too.
                error = f"controller returned a malformed command: {type(exc).__name__}: {exc}"
                break
            data.ctrl[arm_act] = arm_cmd
            data.ctrl[grip_act] = grip_cmd
            cut = schedule.cut(data.time)
            model.actuator_gainprm[arm_act] = 0.0 if cut else gain0
            model.actuator_biasprm[arm_act] = 0.0 if cut else bias0
            for name, body in obj_body.items():
                data.xfrc_applied[body] = schedule.force_on(data.time, name)
            if tamper is not None:
                tamper(model, data, step)
            # The audit compares what is about to be simulated with what the schedule and the last step allow.
            if not (np.array_equal(data.qpos, left_q) and np.array_equal(data.qvel, left_v)):
                audit.state_writes += 1
            expected_xfrc = np.zeros_like(data.xfrc_applied)
            for name, body in obj_body.items():
                expected_xfrc[body] = schedule.force_on(data.time, name)
            # The schedule only ever applies body wrenches, so generalized forces must stay zero.
            if not np.array_equal(data.xfrc_applied, expected_xfrc) or data.qfrc_applied.any():
                audit.force_mismatch += 1
            if not (np.array_equal(data.ctrl[arm_act], arm_cmd) and data.ctrl[grip_act] == grip_cmd):
                audit.ctrl_mismatch += 1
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
            left_q, left_v = data.qpos.copy(), data.qvel.copy()
            # Collisions for the new state, so a sample's contacts and poses describe the same instant.
            mujoco.mj_fwdPosition(model, data)
            sample()
            if observe is not None:
                observe(data.time, data.qpos.copy(), data.ctrl.copy())
    finally:
        model.actuator_gainprm[arm_act], model.actuator_biasprm[arm_act] = gain0, bias0
        model.actuator_gainprm[others], model.actuator_biasprm[others] = other_gain0, other_bias0
        changed = _differs(model, model0)
        # A change to the large arrays shows only here, so it is counted once.
        if changed and not audit.model_changed:
            audit.model_changed += 1
        _restore(model, model0, changed)
    return Episode({k: np.array(v) for k, v in streams.items()}, np.array(pinch), contacts, audit, error,
                   model.opt.timestep, np.array(grips))


def _snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged):
    objects = {name: data.qpos[a:a + 7].copy() for name, a in obj_q.items()} if privileged else {}
    return Snapshot(float(data.time), data.qpos[arm_q].copy(), data.qvel[arm_v].copy(), float(data.ctrl[grip_act]),
                    MappingProxyType(objects))
