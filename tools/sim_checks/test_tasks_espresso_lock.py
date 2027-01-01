# SPDX-License-Identifier: Apache-2.0
"""The portafilter lock (#124): the scene, the side-grasp expert on its seeds and the negative controls."""
import numpy as np
import pytest

from tasks import espresso_lock as el
from tasks import lock_judge


def test_the_seeds_lie_in_the_reachable_window():
    # The feasibility sweep reached the head at 0.40 to 0.63 m from the base axis and 0.25 to 0.35 m high.
    assert el.WINDOW_R == (0.40, 0.63) and el.WINDOW_Z == (0.25, 0.35)
    for seed in el.SEEDS:
        x, y, z = seed.head
        assert el.WINDOW_R[0] <= np.hypot(x, y) <= el.WINDOW_R[1]
        assert el.WINDOW_Z[0] <= z <= el.WINDOW_Z[1]
        assert abs(seed.yaw_off_deg) == el.YAW_OFF_DEG and np.sign(seed.rot) == np.sign(seed.yaw_off_deg)
    # Both turn directions, more than one height and a start pose that is neither centred nor square.
    assert {np.sign(s.rot) for s in el.SEEDS} == {-1.0, 1.0}
    assert len({s.head[2] for s in el.SEEDS}) > 1
    assert any(s.holder_side_m or s.holder_back_m for s in el.SEEDS)
    assert any(s.holder_yaw_deg for s in el.SEEDS)


def test_only_contact_can_hold_the_portafilter():
    model = el.build()
    pf = model.body(el.PF).id
    assert model.body_jntnum[pf] == 1 and model.jnt_type[model.body_jntadr[pf]] == 0  # One free joint.
    assert all(pf not in (model.eq_obj1id[i], model.eq_obj2id[i]) for i in range(model.neq))
    assert model.body_weldid[pf] == pf  # Welded to nothing: it is its own root.
    head = [model.geom(g).name for g in range(model.ngeom) if model.geom(g).name.startswith(el.HEAD_PREFIX)]
    for part in ("gasket", "ledge", "chamfer", "stop", "wall"):
        assert any(n.startswith(el.HEAD_PREFIX + part) for n in head), part
    bodies = {n: model.body(model.geom_bodyid[model.geom(n).id]).name for n in head}
    assert bodies.pop(el.HEAD_PREFIX + "gasket") == "gasket" and set(bodies.values()) == {"grouphead"}
    # The gasket gives on its spring alone, and no actuator reaches it.
    j = model.joint("gasket")
    assert model.jnt_stiffness[j.id] == el.GASKET_K and all(model.actuator_trnid[a][0] != j.id for a in range(model.nu))


def test_the_lock_tolerance_keeps_the_lugs_under_the_ledges():
    lug_half = np.arctan2(el.LUG_HALF[1], el.LUG_R)
    # At the edge of the tolerance the lug's near edge has just passed the notch edge.
    assert np.radians(el.ROT_DEG) - el.NOTCH_HALF - lug_half >= lock_judge.LOCK_ANGLE
    # Inside the insert tolerance the lug's widest point, at its inner corner, still clears the notch.
    inner_half = np.arctan2(el.LUG_HALF[1], el.LUG_R - el.LUG_HALF[0])
    assert inner_half + lock_judge.INSERT_ANGLE <= el.NOTCH_HALF
    assert el.LEDGE_IN - (el.RIM_R + el.RIM_HALF[0]) <= lock_judge.LATERAL


@pytest.mark.parametrize("seed", el.SEEDS, ids=[f"seed{i}" for i in range(len(el.SEEDS))])
def test_the_expert_locks_the_portafilter(seed):
    _, episode = el.run(seed)
    assert episode.error is None
    assert episode.audit.clean(), episode.audit
    v = el.verdict(seed, episode)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name", el.CONTROLS)
def test_the_judge_rejects_each_negative_control(name):
    episode, v = el.control(name)
    assert episode.error is None and episode.audit.clean(), episode.audit
    assert v.verdict == "FAIL" and el.CONTROLS[name][1] <= set(v.failed), v
