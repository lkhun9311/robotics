# SPDX-License-Identifier: Apache-2.0
"""The task harness: snapshots, the integrity audit, contact sampling and the motion layer."""
import numpy as np
import pytest

from expected import HOME, JOINTS
from tasks import gripper, harness, ik, motion

HALF = 0.02


def _scene(z=HALF):
    import mujoco

    spec = gripper.task_spec()
    body = spec.worldbody.add_body(name="cube", pos=[0.3, 0.45, z])
    body.add_freejoint(name="cube")
    body.add_geom(name="cube", type=mujoco.mjtGeom.mjGEOM_BOX, size=[HALF] * 3, mass=0.05, rgba=[0.8, 0.2, 0.2, 1])
    return spec.compile()


class Hold:
    """Holds the arm at HOME with the gripper open."""

    def reset(self, snapshot):
        pass

    def act(self, snapshot):
        return np.array(HOME), gripper.OPEN


class Meddle(Hold):
    """Writes into every array it is handed."""

    def act(self, snapshot):
        snapshot.q[:] = 0.0
        snapshot.qd[:] = 0.0
        for pose in snapshot.objects.values():
            pose[:] = 0.0
        return np.array(HOME), gripper.OPEN


class Boom(Hold):
    def act(self, snapshot):
        if snapshot.t > 0.1:
            raise RuntimeError("lost")
        return super().act(snapshot)


def test_snapshot_cannot_reach_the_simulation():
    model = _scene()
    plain = harness.run(model, Hold(), objects=["cube"], seconds=0.5)
    meddled = harness.run(model, Meddle(), objects=["cube"], seconds=0.5)
    assert np.array_equal(plain.stream["cube"], meddled.stream["cube"])
    assert meddled.audit.clean()


def test_a_state_write_is_counted():
    model = _scene()
    adr = model.jnt_qposadr[model.body("cube").jntadr[0]]

    def nudge(model, data, step):
        if step == 100:
            data.qpos[adr] += 1e-6

    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.5, tamper=nudge)
    assert episode.audit.state_writes == 1


def test_unscheduled_force_and_parameter_change_are_caught():
    model = _scene()
    body = model.body("cube").id
    arm = model.actuator("elbow").id

    def push(model, data, step):
        if step == 50:
            data.xfrc_applied[body, 2] = 0.1

    def retune(model, data, step):
        if step == 50:
            model.actuator_gainprm[arm, 0] *= 1.01
        if step == 51:
            model.actuator_gainprm[arm, 0] /= 1.01

    def heavier(model, data, step):
        if step == 50:
            model.body_mass[body] *= 2
        if step == 51:
            model.body_mass[body] /= 2

    assert harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=push).audit.force_mismatch >= 1
    assert harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=retune).audit.param_mismatch >= 1
    assert harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=heavier).audit.model_changed >= 1


def test_the_torque_cut_zeroes_the_arm_forces_and_is_not_a_mismatch():
    model = _scene()
    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.4,
                          schedule=harness.Schedule(torque_cut=(0.1, 0.3)))
    assert episode.audit.clean() and episode.audit.cut_force_max == 0.0
    assert model.actuator("elbow").gainprm[0] != 0.0


def test_contacts_and_poses_are_sampled_at_the_same_instant():
    model = _scene(z=HALF + 0.01)
    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.3)
    z = episode.stream["cube"][:, 3]
    touching = [any("floor" in (a + b) and "cube" in (a + b) for a, b, _, _ in c) for c in episode.contacts]
    first = touching.index(True)
    assert abs(z[first] - HALF) < 1e-3
    assert abs(z[first - 1] - HALF) >= 1e-3 or not touching[first - 1]


def test_controller_exception_is_recorded_not_raised():
    episode = harness.run(_scene(), Boom(), objects=["cube"], seconds=0.5)
    assert episode.error is not None and "lost" in episode.error


def test_a_policy_without_privileges_sees_no_object():
    seen = []

    class Look(Hold):
        def act(self, snapshot):
            seen.append(dict(snapshot.objects))
            return super().act(snapshot)

    harness.run(_scene(), Look(), objects=["cube"], seconds=0.05, privileged=False)
    assert seen and all(s == {} for s in seen)


def test_straight_descent_stays_on_its_line():
    model = _scene()
    above = ik.solve(model, np.array([0.3, 0.45, 0.2]), ik.top_down(0.0), HOME)
    path = motion.segment(model, above, (np.array([0.3, 0.45, 0.1]), ik.top_down(0.0)), 1.0, straight=True)
    assert len(path) == round(1.0 / model.opt.timestep)
    with pytest.raises(ik.Unreachable):
        motion.segment(model, above, (np.array([1.4, 0.0, 0.1]), ik.top_down(0.0)), 1.0, straight=True)


def test_a_controller_that_fails_in_reset_is_scored_not_raised():
    class BadReset(Hold):
        def reset(self, snapshot):
            raise ValueError("no plan")

    episode = harness.run(_scene(), BadReset(), objects=["cube"], seconds=0.2)
    assert episode.error is not None and "no plan" in episode.error


def test_generalized_forces_and_overwritten_commands_are_caught():
    model = _scene()
    dof = model.jnt_dofadr[model.joint("elbow_joint").id]
    arm = model.actuator("elbow").id

    def torque(model, data, step):
        if step == 50:
            data.qfrc_applied[dof] = 1.0

    def override(model, data, step):
        if step == 50:
            data.ctrl[arm] += 0.1

    assert harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=torque).audit.force_mismatch >= 1
    assert harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=override).audit.ctrl_mismatch >= 1


def test_mujocos_automatic_reset_ends_the_episode():
    model = _scene()
    adr = model.jnt_dofadr[model.body("cube").jntadr[0]]

    def blow_up(model, data, step):
        if step == 50:
            data.qfrc_applied[adr + 2] = 1e30

    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=blow_up)
    assert episode.error is not None and "unstable" in episode.error
    assert len(episode.stream["cube"]) <= 52


def test_a_gripper_parameter_change_is_caught():
    model = _scene()
    act = model.actuator(gripper.ACTUATOR).id

    def weaker(model, data, step):
        if step == 50:
            model.actuator_gainprm[act, 0] *= 0.5
        if step == 51:
            model.actuator_gainprm[act, 0] *= 2.0

    assert harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=weaker).audit.param_mismatch >= 1


@pytest.mark.parametrize("command", ((np.zeros(5), gripper.OPEN), (np.array(HOME),), "go", (np.array(HOME), 10**400)))
def test_a_malformed_command_is_scored_and_the_model_is_restored(command):
    model = _scene()
    gain = model.actuator_gainprm.copy()

    class Bad(Hold):
        def act(self, snapshot):
            return command if snapshot.t > 0.15 else super().act(snapshot)

    episode = harness.run(model, Bad(), objects=["cube"], seconds=0.3, schedule=harness.Schedule(torque_cut=(0.1, 0.3)))
    assert episode.error is not None and "command" in episode.error
    assert np.array_equal(model.actuator_gainprm, gain)


def test_a_reset_from_a_bad_velocity_ends_the_episode():
    model = _scene()
    adr = model.jnt_dofadr[model.body("cube").jntadr[0]]

    def fling(model, data, step):
        if step == 50:
            data.qvel[adr] = 1e12

    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.2, tamper=fling)
    assert episode.error is not None and "unstable" in episode.error


@pytest.mark.parametrize("change", ("gravity", "timestep", "contype", "damping_ratio"))
def test_any_model_or_option_change_is_caught_and_undone(change):
    model = _scene(z=0.2)
    gravity, contype = model.opt.gravity.copy(), model.geom_contype.copy()

    def alter(model, data, step):
        if step == 0:
            if change == "gravity":
                model.opt.gravity[:] = 0.0
            elif change == "timestep":
                model.opt.timestep *= 0.5
            elif change == "contype":
                model.geom_contype[model.geom("cube").id] = 0
            else:
                model.tendon_damping[:] = 1.0 if model.ntendon else 0.0
                model.dof_damping[model.body("cube").jntadr[0]] += 1.0

    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.1, tamper=alter)
    assert episode.audit.model_changed >= 1
    assert np.array_equal(model.opt.gravity, gravity) and np.array_equal(model.geom_contype, contype)
    assert harness.run(model, Hold(), objects=["cube"], seconds=0.1).audit.clean()


def test_a_change_that_is_undone_within_the_run_is_still_caught():
    model = _scene(z=0.2)

    def flicker(model, data, step):
        model.opt.gravity[2] = 0.0 if step == 10 else -9.81

    assert harness.run(model, Hold(), objects=["cube"], seconds=0.1, tamper=flicker).audit.model_changed >= 1


class Lazy(Hold):
    """Returns a command whose parts fail only when they are read."""

    def __init__(self, kind):
        self.kind = kind

    def act(self, snapshot):
        if snapshot.t < 0.05:
            return super().act(snapshot)
        if self.kind == "generator":
            def parts():
                yield np.array(HOME)
                raise RuntimeError("lost")
            return parts()

        class Grip:
            def __float__(self):
                raise RuntimeError("lost")
        return np.array(HOME), Grip()


@pytest.mark.parametrize("kind", ("generator", "float"))
def test_a_command_that_raises_when_read_is_scored(kind):
    episode = harness.run(_scene(), Lazy(kind), objects=["cube"], seconds=0.1)
    assert episode.error is not None and "command" in episode.error


def test_the_run_never_passes_its_time_limit():
    model = _scene()
    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.003)
    assert episode.stream["cube"][-1, 0] <= 0.003 + 1e-12


def test_a_nested_run_on_the_same_model_is_refused():
    model = _scene()
    seen = []

    def nested(model, data, step):
        if step == 0:
            with pytest.raises(RuntimeError, match="already"):
                harness.run(model, Hold(), objects=["cube"], seconds=0.01)
            seen.append(True)

    harness.run(model, Hold(), objects=["cube"], seconds=0.01, tamper=nested)
    assert seen == [True]


def test_a_mesh_change_is_caught_when_the_run_ends():
    model = _scene()
    vert = model.mesh_vert.copy()

    def stretch(model, data, step):
        if step == 5:
            model.mesh_vert[0] += 0.01

    assert model.mesh_vert.nbytes > harness.PER_STEP_MAX_BYTES
    assert harness.run(model, Hold(), objects=["cube"], seconds=0.02, tamper=stretch).audit.model_changed == 1
    assert np.array_equal(model.mesh_vert, vert)


def test_a_time_jump_is_caught():
    def jump(model, data, step):
        if step == 0:
            data.time += 1.0

    assert harness.run(_scene(), Hold(), objects=["cube"], seconds=0.1, tamper=jump).audit.state_writes >= 1


class Idle(Hold):
    def act(self, snapshot):
        return None


def test_a_start_that_is_not_finite_is_an_error():
    start = np.array(HOME, dtype=float)
    start[0] = np.nan
    episode = harness.run(_scene(), Idle(), objects=["cube"], seconds=0.1, start_q=start)
    assert episode.error is not None and "start" in episode.error


def test_a_torque_cut_lasts_exactly_its_steps():
    model = _scene()
    elbow = model.actuator("elbow").id
    zero = []

    def watch(model, data, step):
        zero.append(model.actuator_gainprm[elbow, 0] == 0.0)

    harness.run(model, Hold(), objects=["cube"], seconds=3.1, schedule=harness.Schedule(torque_cut=(1.0, 3.0)),
                tamper=watch)
    assert sum(zero) == 1000


def test_a_gain_restored_inside_act_is_caught():
    model = _scene()
    elbow = model.actuator("elbow").id
    gain = model.actuator_gainprm[elbow].copy()

    class Restore(Hold):
        def act(self, snapshot):
            if 0.12 < snapshot.t < 0.14:
                model.actuator_gainprm[elbow] = gain
            return super().act(snapshot)

    episode = harness.run(model, Restore(), objects=["cube"], seconds=0.2,
                          schedule=harness.Schedule(torque_cut=(0.1, 0.2)))
    assert episode.audit.param_mismatch >= 1


def test_contacts_of_an_object_child_body_are_sampled():
    import mujoco

    spec = gripper.task_spec()
    body = spec.worldbody.add_body(name="tray", pos=[0.3, 0.45, 0.1])
    body.add_freejoint(name="tray")
    child = body.add_body(name="tray_base", pos=[0, 0, 0])
    child.add_geom(name="tray_base", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.03, 0.03, 0.01], mass=0.05)
    episode = harness.run(spec.compile(), Hold(), objects=["tray"], seconds=0.5)
    assert any("tray_base" in (a, b) for sample in episode.contacts for a, b, _, _ in sample)


def test_a_large_array_changed_for_one_sweep_is_caught():
    model = _scene()
    steps = harness.sweep_steps(model)
    vert = model.mesh_vert.copy()

    def flicker(model, data, step):
        model.mesh_vert[0] = vert[0] + (0.01 if 5 <= step < 5 + steps else 0.0)

    episode = harness.run(model, Hold(), objects=["cube"], seconds=(steps + 20) * model.opt.timestep, tamper=flicker)
    assert episode.audit.model_changed >= 1 and np.array_equal(model.mesh_vert, vert)


@pytest.mark.parametrize("exit_by", ["none", "raise", "malformed", "reset"])
def test_a_gain_changed_just_before_the_controller_exits_is_caught(exit_by):
    model = _scene()
    elbow = model.actuator("elbow").id

    class Leave(Hold):
        def reset(self, snapshot):
            super().reset(snapshot)
            if exit_by == "reset":
                model.actuator_gainprm[elbow, 0] *= 2
                raise RuntimeError("stop")

        def act(self, snapshot):
            if snapshot.t < 0.05:
                return super().act(snapshot)
            model.actuator_gainprm[elbow, 0] *= 2
            if exit_by == "raise":
                raise RuntimeError("stop")
            return None if exit_by == "none" else ([0.0], 0.0)

    episode = harness.run(model, Leave(), objects=["cube"], seconds=0.2)
    assert episode.audit.param_mismatch >= 1


def test_a_disabled_equality_constraint_is_caught():
    model = _scene()
    assert model.neq and model.eq_active0.any(), "INCONCLUSIVE: the scene has no active equality constraint"
    k = int(np.flatnonzero(model.eq_active0)[0])

    def tamper(model, data, step):
        if step == 20:
            data.eq_active[k] = 0

    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.1, tamper=tamper)
    assert episode.audit.state_writes >= 1


def test_an_equality_constraint_disabled_before_the_controller_exits_is_caught():
    model = _scene()
    k = int(np.flatnonzero(model.eq_active0)[0])
    seen = {}

    def tamper(model, data, step):
        seen["data"] = data

    class Leave(Hold):
        def act(self, snapshot):
            if "data" in seen and snapshot.t > 0.05:
                seen["data"].eq_active[k] = 0
                return None
            return super().act(snapshot)

    episode = harness.run(model, Leave(), objects=["cube"], seconds=0.2, tamper=tamper)
    assert episode.audit.state_writes >= 1


def test_a_control_written_inside_act_is_caught():
    model = _scene()
    seen = {}

    def tamper(model, data, step):
        seen["data"] = data

    class Write(Hold):
        def act(self, snapshot):
            if "data" in seen:
                seen["data"].ctrl[:] += 0.1
            return super().act(snapshot)

    episode = harness.run(model, Write(), objects=["cube"], seconds=0.1, tamper=tamper)
    assert episode.audit.ctrl_mismatch >= 1


def test_a_force_written_inside_act_is_caught():
    model = _scene()
    seen = {}

    def tamper(model, data, step):
        seen["data"] = data

    class Push(Hold):
        def act(self, snapshot):
            if "data" in seen:
                seen["data"].qfrc_applied[0] = 1.0
            return super().act(snapshot)

    episode = harness.run(model, Push(), objects=["cube"], seconds=0.1, tamper=tamper)
    assert episode.audit.force_mismatch >= 1


def test_a_command_array_changed_after_it_was_returned_is_caught():
    model = _scene()
    shared = np.array(HOME, dtype=float)

    class Shared(Hold):
        def act(self, snapshot):
            return shared, gripper.OPEN

    def tamper(model, data, step):
        if step == 10:
            shared[0] += 0.1
            data.ctrl[model.actuator("shoulder_pan").id] += 0.1

    episode = harness.run(model, Shared(), objects=["cube"], seconds=0.1, tamper=tamper)
    assert episode.audit.ctrl_mismatch >= 1


def test_a_scheduled_wrench_changed_during_the_run_does_not_change_the_push():
    model = _scene()
    wrench = np.zeros(6)

    class Change(Hold):
        def act(self, snapshot):
            wrench[0] = 50.0
            return super().act(snapshot)

    schedule = harness.Schedule(forces=((0.0, 0.1, "cube", wrench),))
    episode = harness.run(model, Change(), objects=["cube"], seconds=0.1, schedule=schedule)
    still = harness.run(_scene(), Hold(), objects=["cube"], seconds=0.1)
    assert np.allclose(episode.stream["cube"][:, 1:4], still.stream["cube"][:, 1:4], atol=1e-9)


def test_objects_may_be_any_iterable():
    episode = harness.run(_scene(), Hold(), objects=iter(["cube"]), seconds=0.05)
    assert len(episode.stream["cube"]) > 1


def test_a_timestep_broken_in_reset_is_scored_and_restored():
    model = _scene()
    dt = model.opt.timestep

    class Break(Hold):
        def reset(self, snapshot):
            super().reset(snapshot)
            model.opt.timestep = 0.0

    episode = harness.run(model, Break(), objects=["cube"], seconds=0.1)
    assert episode.audit.model_changed >= 1 and model.opt.timestep == dt


def test_another_actuators_control_is_audited():
    import mujoco

    spec = gripper.task_spec()
    body = spec.worldbody.add_body(name="cube", pos=[0.3, 0.45, HALF])
    body.add_freejoint(name="cube")
    body.add_geom(name="cube", type=mujoco.mjtGeom.mjGEOM_BOX, size=[HALF] * 3, mass=0.05)
    slider = spec.worldbody.add_body(name="slider", pos=[-0.5, -0.5, 0.05])
    slider.add_joint(name="slider", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0])
    slider.add_geom(name="slider", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02] * 3, mass=0.1)
    spec.add_actuator(name="slider", target="slider", trntype=mujoco.mjtTrn.mjTRN_JOINT)
    model = spec.compile()

    def tamper(model, data, step):
        if step == 10:
            data.ctrl[model.actuator("slider").id] = 1.0

    episode = harness.run(model, Hold(), objects=["cube"], seconds=0.1, tamper=tamper)
    assert episode.audit.ctrl_mismatch >= 1


def test_a_state_written_just_before_the_controller_exits_is_caught():
    model = _scene()
    seen = {}

    def tamper(model, data, step):
        seen["data"] = data

    class Leave(Hold):
        def act(self, snapshot):
            if "data" in seen and snapshot.t > 0.05:
                seen["data"].qpos[0] += 0.1
                return None
            return super().act(snapshot)

    episode = harness.run(model, Leave(), objects=["cube"], seconds=0.2, tamper=tamper)
    assert episode.audit.state_writes >= 1


def _scene_with_a_slider():
    import mujoco

    spec = gripper.task_spec()
    body = spec.worldbody.add_body(name="cube", pos=[0.3, 0.45, HALF])
    body.add_freejoint(name="cube")
    body.add_geom(name="cube", type=mujoco.mjtGeom.mjGEOM_BOX, size=[HALF] * 3, mass=0.05)
    # A slider that starts 1 cm out and falls back on its spring.
    key = spec.worldbody.add_body(name="key", pos=[-0.4, 0.4, 0.2])
    key.add_joint(name="key", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], stiffness=50.0, damping=1.0,
                  springref=0.0, ref=0.0)
    key.add_geom(name="key", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01] * 3, mass=0.02, contype=0, conaffinity=0)
    model = spec.compile()
    model.qpos0[model.jnt_qposadr[model.joint("key").id]] = 0.01
    return model


def test_named_joints_are_recorded_each_sample():
    model = _scene_with_a_slider()
    episode = harness.run(model, Hold(), objects=["cube"], joints=["key"], seconds=0.5)
    key = episode.joints["key"]
    assert key.shape == (len(episode.stream["cube"]), 2)
    assert np.array_equal(key[:, 0], episode.stream["cube"][:, 0])
    assert key[0, 1] == pytest.approx(0.01) and abs(key[-1, 1]) < 0.01  # it moved back toward its spring's rest


def test_a_free_joint_is_refused_as_a_recorded_joint():
    with pytest.raises(ValueError):
        harness.run(_scene_with_a_slider(), Hold(), objects=[], joints=["cube"], seconds=0.1)


class Squeeze(Hold):
    def act(self, snapshot):
        return np.array(HOME), gripper.CLOSED


def test_the_load_is_given_along_the_grippers_own_axes():
    # A block held in the jaws at HOME with a 3 N sideways push along the pinch site's own x axis.
    import mujoco

    spec = gripper.task_spec()
    probe = _scene()
    data = mujoco.MjData(probe)
    data.qpos[[probe.jnt_qposadr[probe.joint(j).id] for j in JOINTS]] = HOME
    mujoco.mj_forward(probe, data)
    site = probe.site(gripper.PINCH_SITE).id
    pos, mat = data.site_xpos[site].copy(), data.site_xmat[site].reshape(3, 3).copy()
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, mat.reshape(9))
    body = spec.worldbody.add_body(name="cube", pos=pos.tolist(), quat=quat.tolist(), gravcomp=1.0)
    body.add_freejoint(name="cube")
    body.add_geom(name="cube", type=mujoco.mjtGeom.mjGEOM_BOX, size=[HALF] * 3, mass=0.05)
    push = harness.Schedule(forces=((1.0, 2.0, "cube", np.r_[3.0 * mat[:, 0], np.zeros(3)]),))
    episode = harness.run(spec.compile(), Squeeze(), objects=["cube"], seconds=2.0, schedule=push)
    late = episode.load[episode.load[:, 0] > 1.8, 1:4].mean(axis=0)
    assert late == pytest.approx([-3.0, 0.0, 0.0], abs=0.3), late


def test_the_load_counts_what_the_gripper_hits_besides_the_objects():
    # A fixed post stands between the open jaws' path, and the arm drives the gripper into it.
    import mujoco

    spec = gripper.task_spec()
    probe = _scene()
    data = mujoco.MjData(probe)
    data.qpos[[probe.jnt_qposadr[probe.joint(j).id] for j in JOINTS]] = HOME
    mujoco.mj_forward(probe, data)
    pos = data.site_xpos[probe.site(gripper.PINCH_SITE).id]
    spec.worldbody.add_geom(name="post", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 0.02, 0.1], pos=pos.tolist())

    class Shove(Hold):
        def act(self, snapshot):
            return np.array(HOME) + [0.3 * min(1.0, snapshot.t), 0, 0, 0, 0, 0], gripper.CLOSED

    episode = harness.run(spec.compile(), Shove(), objects=[], seconds=1.5)
    assert np.abs(episode.load[:, 1:4]).max() > 20.0


def _scene_with_a_motor():
    import mujoco

    spec = gripper.task_spec()
    body = spec.worldbody.add_body(name="cube", pos=[0.3, 0.45, HALF])
    body.add_freejoint(name="cube")
    body.add_geom(name="cube", type=mujoco.mjtGeom.mjGEOM_BOX, size=[HALF] * 3, mass=0.05)
    key = spec.worldbody.add_body(name="key", pos=[-0.4, 0.4, 0.2])
    key.add_joint(name="key", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], stiffness=50.0, damping=2.0)
    key.add_geom(name="key", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01] * 3, mass=0.02, contype=0, conaffinity=0)
    spec.add_actuator(name="motor", target="key", trntype=mujoco.mjtTrn.mjTRN_JOINT).gainprm[0] = 1.0
    return spec.compile()


class Motor:
    def __init__(self, **controls):
        self.controls, self.resets = controls, 0

    def reset(self):
        self.resets += 1

    def act(self, t, objects):
        objects["cube"][:] = 0.0  # A copy, so this reaches nothing.
        return self.controls


def test_the_machine_drives_its_own_actuator_and_the_audit_stays_clean():
    episode = harness.run(_scene_with_a_motor(), Hold(), objects=["cube"], joints=["key"], seconds=1.0,
                          machine=Motor(motor=0.5))
    assert episode.error is None and episode.audit.clean(), episode.audit
    assert episode.joints["key"][-1, 1] == pytest.approx(0.01, rel=0.02)  # 0.5 N on a 50 N/m spring
    assert episode.stream["cube"][-1, 1] == pytest.approx(0.3, abs=1e-4)


@pytest.mark.parametrize("name", ["elbow", gripper.ACTUATOR, "no_such_actuator"])
def test_the_machine_cannot_drive_the_robot(name):
    episode = harness.run(_scene_with_a_motor(), Hold(), objects=["cube"], seconds=0.1, machine=Motor(**{name: 1.0}))
    assert episode.error is not None and episode.error.startswith("machine raised")
    assert len(episode.stream["cube"]) == 1  # nothing was simulated with it


def test_the_machine_is_reset_before_every_run():
    model, machine = _scene_with_a_motor(), Motor(motor=0.5)
    for _ in range(2):
        harness.run(model, Hold(), objects=["cube"], seconds=0.01, machine=machine)
    assert machine.resets == 2


def test_a_control_of_the_scene_that_the_machine_did_not_set_is_seen():
    def tamper(model, data, step):
        data.ctrl[model.actuator("motor").id] = 1.0

    episode = harness.run(_scene_with_a_motor(), Hold(), objects=["cube"], seconds=0.1, machine=Motor(motor=0.5),
                          tamper=tamper)
    assert episode.audit.ctrl_mismatch > 0
