# SPDX-License-Identifier: Apache-2.0
"""The task harness: snapshots, the integrity audit, contact sampling and the motion layer."""
import numpy as np
import pytest

from expected import HOME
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
