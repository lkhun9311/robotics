# SPDX-License-Identifier: Apache-2.0
"""Press brew: the scene, the machine, the expert on its seeds and the negative controls.

The runs use a short dose; the clip uses brew.DOSE_S.
"""
import dataclasses

import numpy as np
import pytest

from tasks import brew, brew_judge, gripper, harness, ik
from tasks import espresso_lock as el

DOSE_S = brew.MIN_DOSE_S


@pytest.fixture(scope="module")
def model():
    return brew.build()


def test_the_seeds_move_the_spout_the_button_and_the_cup():
    for name in ("spout", "button_side", "button_z", "cup_offset"):
        assert len({getattr(s, name) for s in brew.SEEDS}) == len(brew.SEEDS), name


def test_the_button_is_the_real_one(model):
    joint = model.joint(brew.BUTTON_JOINT)
    assert 0.019 <= 2 * model.geom(brew.BUTTON_GEOM).size[0] <= 0.022
    assert joint.range[1] == pytest.approx(0.0018)
    force = [joint.stiffness[0] * (x - model.qpos_spring[joint.qposadr[0]]) for x in (0.0, brew.SWITCH_AT, 0.0018)]
    assert force[1] == pytest.approx(4.5)
    assert force[0] == pytest.approx(3.0) and force[2] <= 6.0


def test_the_button_drives_nothing_and_nothing_drives_it(model):
    button, joint = model.body("brew_button").id, model.joint(brew.BUTTON_JOINT).id
    assert [model.geom(g).name for g in range(model.ngeom) if model.geom_bodyid[g] == button] == [brew.BUTTON_GEOM]
    assert all(model.actuator_trnid[a][0] != joint for a in range(model.nu))
    body_side = {int(b) for i in range(model.neq) for b in (model.eq_obj1id[i], model.eq_obj2id[i])}
    assert button not in body_side


def test_only_contact_holds_the_cup_and_the_espresso(model):
    for name in [brew.CUP, *brew.shot_names()]:
        body = model.body(name).id
        assert model.body_jntnum[body] == 1 and model.jnt_type[model.body_jntadr[body]] == 0, name
        assert model.body_weldid[body] == body, name
    mass = sum(model.body(n).mass[0] for n in brew.shot_names())
    assert mass == pytest.approx(0.036)


def test_the_espresso_stays_in_the_machine_until_a_press(model):
    import mujoco

    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, int(2.0 / model.opt.timestep))
    assert min(data.xpos[model.body(n).id][2] for n in brew.shot_names()) > brew.PLATE_TOP


def _machine(model, travels, dose_s=DOSE_S):
    """Whether the valve is driven open after each (time, button travel)."""
    machine, qpos, out = brew.Machine(model, dose_s), model.qpos0.copy(), []
    for t, x in travels:
        qpos[machine.button] = x
        machine.sense(qpos)
        out.append(machine.act(t, {})[brew.VALVE_JOINT] > 0)
    return out


def test_one_press_starts_one_timed_shot(model):
    out, into = 0.0, brew.BUTTON_TRAVEL
    assert _machine(model, [(0, out), (1, brew.SWITCH_AT - 1e-5), (2, out)]) == [False] * 3
    assert _machine(model, [(0, out), (1, into), (2, out), (4.9, out), (5.0, out), (9, out)]) == [
        False, True, True, True, False, False]
    # Kept in, it does not start again, and a second press during the shot changes nothing.
    assert _machine(model, [(0, out), (1, into), (5.1, into), (9, into)]) == [False, True, False, False]
    assert _machine(model, [(0, out), (1, into), (2, out), (3, into), (4.9, into), (5.1, into)]) == [
        False, True, True, True, True, False]
    # A button that is in when the power comes on starts nothing.
    assert _machine(model, [(0, into), (1, into)]) == [False, False]


def test_a_dose_too_short_for_the_funnel_is_refused(model):
    with pytest.raises(ValueError):
        brew.Machine(model, brew.MIN_DOSE_S - 0.1)


def test_without_a_turn_the_machine_faces_the_robot():
    for seed in brew.SEEDS:
        lay = brew.layout(seed)
        assert np.allclose(lay.back[:2], np.array(seed.spout) / np.linalg.norm(seed.spout))
        assert (seed.yaw_deg, seed.panel, seed.jaws_up, seed.fittings) == (0.0, brew.FACE_BACK, False, ())


def test_the_cafe_seed_puts_the_button_in_the_place_of_the_right_hand_switch():
    # The world box of the switch's bezel as the café's renderer wrote it, in metres, robot base at the origin.
    low, high = np.array([0.011, 0.648, 0.381]), np.array([0.031, 0.666, 0.399])
    lay = brew.layout(brew.CAFE)
    on_panel = lay.button + lay.back * brew.BUTTON_PROUD
    bezel = on_panel - lay.back * 0.00175  # The bezel reaches from 4 mm in front of the panel to 0.5 mm into it.
    assert np.all(np.abs(bezel - (low + high) / 2) <= 0.001), bezel
    # The café's machine faces along the lock direction of its group head, which the portafilter's handle points.
    lock = el.layout(el.Seed())
    assert np.allclose(lay.back, lock.back) and np.allclose(lay.spout[:2], lock.centre[:2])


def test_the_cafe_seed_has_the_heights_of_the_cafe_and_the_others_the_sourced_ones():
    for seed in brew.SEEDS:
        assert (seed.tray_z, seed.spout_z) == (0.145, 0.235)
    model = brew.build(brew.CAFE)
    tray, tip, cup = model.geom("drip_tray"), model.geom("spout_f"), model.body(brew.CUP)
    assert tray.pos[2] + tray.size[2] == pytest.approx(0.0445)
    assert tip.pos[2] - tip.size[2] == pytest.approx(0.202)
    # The next scene takes the cup from here.
    assert np.allclose(cup.pos, (0.0, 0.55, 0.0445), atol=0.0003)
    # The store, the valve and the portafilter hang as high above the spout as in the other seeds.
    other = brew.build(brew.SEEDS[0])
    for name in ("machine_portafilter", "machine_handle", "funnel_0", "cell_x0"):
        assert model.geom(name).pos[2] - other.geom(name).pos[2] == pytest.approx(0.202 - 0.235), name
    for name in (brew.VALVE_JOINT, brew.PUMP_JOINT, *brew.shot_names()):
        assert model.body(name).pos[2] - other.body(name).pos[2] == pytest.approx(0.202 - 0.235), name


def test_the_cup_is_the_one_of_the_pouring_task(model):
    # Base and top diameter, height, wall, floor and mass of pour.VESSELS["cup"].
    assert (2 * brew.CUP_R_BOTTOM, 2 * brew.CUP_R_TOP, brew.CUP_H, brew.CUP_WALL, brew.CUP_BASE) == pytest.approx(
        (0.048, 0.062, 0.058, 0.004, 0.006))
    assert model.body(brew.CUP).mass[0] == pytest.approx(0.130)


def test_a_frame_gives_the_button_the_cup_and_the_espresso(model):
    import mujoco

    data = mujoco.MjData(model)
    data.qpos[model.jnt_qposadr[model.joint(brew.BUTTON_JOINT).id]] = 0.001
    start = model.jnt_qposadr[model.joint(brew.CUP).id]
    data.qpos[start:start + 7] = (0.1, 0.2, 0.3, 0.6, 0.0, 0.0, 0.8)
    mujoco.mj_kinematics(model, data)
    travel, cup, shots = brew.frame(model, data.qpos)
    back = brew.layout(brew.SEEDS[0])
    assert np.allclose(data.xpos[model.body("brew_button").id], back.button + travel * back.back)
    body = model.body(brew.CUP).id
    assert np.allclose(cup, [*data.xpos[body], *data.xquat[body]])
    assert np.allclose(shots, [data.xpos[model.body(n).id] for n in brew.shot_names()])
    cup[:], shots[:] = 0.0, 0.0
    assert data.qpos[start] == 0.1  # Copies, so a renderer cannot change the state.


def test_the_way_to_the_cafe_button_keeps_clear_of_the_machine():
    arm, scene = gripper.task_spec().compile(), brew.build(brew.CAFE, shots=False)
    q = brew.start_q(arm, scene, brew.CAFE)
    reach = brew.fingertip_reach(arm, q)
    assert brew._way_is_clear(arm, scene, q, brew.CAFE, reach)
    # With the jaws level the gripper is too wide to pass beside the group head.
    wide = dataclasses.replace(brew.CAFE, jaws_up=False)
    with pytest.raises(ik.Unreachable):
        brew.start_q(arm, brew.build(wide, shots=False), wide)


@pytest.mark.parametrize("seed", [*brew.SEEDS, brew.CAFE], ids=["seed0", "seed1", "seed2", "cafe"])
def test_the_expert_presses_and_the_cup_fills(seed):
    _, episode, record = brew.run(seed, dose_s=DOSE_S)
    assert episode.error is None and episode.audit.clean(), (episode.error, episode.audit)
    v = brew.verdict(seed, episode, record, DOSE_S)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name", brew.CONTROLS)
def test_the_judge_rejects_each_negative_control(name):
    episode, v = brew.control(name, dose_s=DOSE_S)
    assert episode.error is None and episode.audit.clean(), (episode.error, episode.audit)
    assert v.verdict == "FAIL" and brew.CONTROLS[name][1] <= set(v.failed), v


def test_the_controls_fail_every_stage():
    assert set().union(*(stages for _, stages in brew.CONTROLS.values())) == set(brew_judge.STAGES)


@pytest.mark.parametrize("error, audit", [("controller raised", harness.Audit()),
                                          (None, harness.Audit(state_writes=1))], ids=["error", "tampered"])
def test_a_run_with_an_error_or_a_dirty_audit_never_passes(monkeypatch, error, audit):
    monkeypatch.setattr(brew_judge, "judge", lambda *_: brew_judge.Verdict("PASS"))
    episode = harness.Episode({brew.CUP: None}, np.zeros((0, 8)), [], audit, error, 0.002,
                              joints={brew.BUTTON_JOINT: None, brew.VALVE_JOINT: None})
    v = brew.verdict(brew.SEEDS[0], episode, brew.Record())
    assert v.verdict == "FAIL" and v.failed == ["integrity"], v


def test_an_episode_without_the_cup_or_the_joints_is_inconclusive():
    episode = harness.Episode({}, np.zeros((0, 8)), [], harness.Audit(), None, 0.002)
    assert brew.verdict(brew.SEEDS[0], episode, brew.Record()).verdict == "INCONCLUSIVE"
