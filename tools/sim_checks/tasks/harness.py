# SPDX-License-Identifier: Apache-2.0
"""The harness that owns a task's simulation, steps it for a controller and keeps the integrity audit.

Only this module holds MjModel and MjData.
A controller gets a read-only Snapshot each physics step and returns actuator commands; an observer gets copies.
The audit records every change of physical state or of the model that no command and no scheduled intervention
explains, the contact stream of the task objects and the gripper, and the pinch-site pose.
"""
from dataclasses import dataclass, field
from types import MappingProxyType

import numpy as np

from expected import HOME, JOINTS

from . import gripper

ARM_ACTUATORS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
# Model arrays that shape the dynamics and must not change during a run.
# The arm actuators' gain and bias are checked separately, against the schedule, because the torque cut changes them.
WATCHED = ("body_mass", "body_inertia", "geom_friction", "geom_size", "geom_solref", "geom_solimp", "dof_damping",
           "dof_frictionloss", "dof_armature", "jnt_stiffness", "actuator_gear", "actuator_ctrlrange",
           "actuator_forcerange", "eq_data")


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
    model_changed: int = 0  # Steps where a watched model array differed from its value at the start.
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


def _watched(model):
    return {name: getattr(model, name).copy() for name in WATCHED}


def run(model, controller, *, objects, seconds, schedule=Schedule(), observe=None, privileged=True, start_q=HOME,
        tamper=None):
    """Runs controller for at most seconds and returns the Episode.

    objects names the free-jointed bodies the judge reads.
    tamper(model, data, step) is a test hook that stands for code which should not exist: anything it changes must
    show in the audit.
    A controller exception or a non-finite state ends the episode with error set, never with a raised exception.
    """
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
    grip_gain0, grip_bias0 = model.actuator_gainprm[grip_act].copy(), model.actuator_biasprm[grip_act].copy()
    watched0 = _watched(model)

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
    steps = 0 if error else int(round(seconds / model.opt.timestep))
    # The torque cut writes the model, so the arm's gain and bias are restored however the loop ends.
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
            except (TypeError, ValueError, OverflowError) as exc:
                error = f"controller returned a malformed command: {exc}"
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
            # The gripper has no scheduled change, so its gain and bias must keep their starting values.
            elif not (np.array_equal(model.actuator_gainprm[grip_act], grip_gain0)
                      and np.array_equal(model.actuator_biasprm[grip_act], grip_bias0)):
                audit.param_mismatch += 1
            if any(not np.array_equal(getattr(model, k), v) for k, v in watched0.items()):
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
    return Episode({k: np.array(v) for k, v in streams.items()}, np.array(pinch), contacts, audit, error,
                   model.opt.timestep, np.array(grips))


def _snapshot(data, arm_q, arm_v, grip_act, obj_q, privileged):
    objects = {name: data.qpos[a:a + 7].copy() for name, a in obj_q.items()} if privileged else {}
    return Snapshot(float(data.time), data.qpos[arm_q].copy(), data.qvel[arm_v].copy(), float(data.ctrl[grip_act]),
                    MappingProxyType(objects))
