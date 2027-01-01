# SPDX-License-Identifier: Apache-2.0
"""Brew and serve (#126): the scene, the side-grasp expert on its seeds and the negative controls."""
import numpy as np
import pytest

from tasks import espresso_serve as es
from tasks import harness, serve_judge


def test_the_seeds_move_every_station():
    lays = [es.layout(s) for s in es.SEEDS]
    for name in ("spout", "cup", "board"):
        assert len({tuple(getattr(lay, name)) for lay in lays}) == len(es.SEEDS), name
    assert len({s.cup_yaw_deg for s in es.SEEDS}) == len(es.SEEDS)


def test_only_contact_holds_the_cup_and_the_shots():
    model = es.build()
    for name in [es.CUP, *es.shot_names()]:
        body = model.body(name).id
        assert model.body_jntnum[body] == 1 and model.jnt_type[model.body_jntadr[body]] == 0, name
        assert model.body_weldid[body] == body, name
        assert all(body not in (model.eq_obj1id[i], model.eq_obj2id[i]) for i in range(model.neq)), name


def test_the_gate_is_the_button():
    # The plate that holds the shots moves with the button and with nothing else.
    model = es.build()
    btn = model.body("brew_button").id
    assert model.geom_bodyid[model.geom("gate_plate").id] == btn
    j = model.joint(es.BUTTON_JOINT)
    assert model.jnt_bodyid[j.id] == btn and int(model.jnt_type[j.id]) == 2  # slide
    assert j.range[1] > es.GATE_OPEN_AT and model.jnt_stiffness[j.id] > 0
    # The harness drives only the arm and the gripper; no actuator reaches the button.
    assert all(model.actuator_trnid[a][0] != j.id for a in range(model.nu))


def test_the_shots_rest_in_the_tube_until_pressed():
    import mujoco

    model = es.build()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    for _ in range(int(2.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    z = [data.xpos[model.body(n).id][2] for n in es.shot_names()]
    assert min(z) > es.TUBE_BOTTOM


@pytest.mark.parametrize("seed", es.SEEDS, ids=[f"seed{i}" for i in range(len(es.SEEDS))])
def test_the_expert_brews_and_serves(seed):
    _, episode = es.run(seed)
    assert episode.error is None
    assert episode.audit.clean(), episode.audit
    v = es.verdict(seed, episode)
    assert v.verdict == "PASS", v
    assert v.detail["brewed"] == es.SHOTS and v.detail["kept"] == es.SHOTS


@pytest.mark.parametrize("name", es.CONTROLS)
def test_the_judge_rejects_each_negative_control(name):
    episode, v = es.control(name)
    assert episode.error is None and episode.audit.clean(), episode.audit
    assert v.verdict == "FAIL" and es.CONTROLS[name][1] <= set(v.failed), v
    assert np.isfinite(v.detail["max_travel"])


@pytest.mark.parametrize("error, audit", [("controller raised", harness.Audit()),
                                          (None, harness.Audit(state_writes=1))], ids=["error", "tampered"])
def test_a_run_with_an_error_or_a_dirty_audit_never_passes(monkeypatch, error, audit):
    monkeypatch.setattr(serve_judge, "judge", lambda *_: serve_judge.Verdict("PASS"))
    streams = {n: None for n in [es.CUP, *es.shot_names()]}
    episode = harness.Episode(streams, None, [], audit, error, 0.002, joints={es.BUTTON_JOINT: None})
    v = es.verdict(es.SEEDS[0], episode)
    assert v.verdict == "FAIL" and v.failed == ["integrity"], v
