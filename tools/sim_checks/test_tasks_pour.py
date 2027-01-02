# SPDX-License-Identifier: Apache-2.0
"""Pouring a drink: the judge on synthetic streams, the scene, the expert on its seeds and the negative controls."""
import numpy as np
import pytest

from tasks import harness
from tasks import pour as P
from tasks import pour_judge as pj

DT = 0.01
N = 1000  # 10 s
SPOT, PLACE = (0.3, 0.4), (0.55, 0.26)
GEO = pj.Geometry(P.VESSELS["pitcher"].body.hollow(), P.TUMBLER.hollow(), SPOT, PLACE, 100, 3, P.ICE_HALF)
HOLD_ROW, REST_ROW = N - 1 - round(pj.HOLD_S / DT), N - 1 - round(pj.REST_S / DT)  # The samples exactly then.
IDS = [f"seed{i}" for i in range(len(P.SEEDS))]


def _pose(t, pos):
    s = np.zeros((len(t), 8))
    s[:, 0], s[:, 1:4], s[:, 4] = t, pos, 1.0
    return s


def _tip(stream, rows, deg):
    a = np.radians(deg) / 2
    stream[rows, 4:8] = (np.cos(a), 0.0, np.sin(a), 0.0)


def _good():
    """A run that passes: grasped at 1 s, over the glass from 3 s to 6 s, back on its spot at 7 s, let go at 7.5 s."""
    t = np.arange(N) * DT
    vessel, glass = _pose(t, (*SPOT, 0.0)), _pose(t, (*PLACE, 0.0))
    vessel[150:300, 1:4] = (0.35, 0.37, 0.10)
    vessel[300:600, 1:4] = (0.48, 0.26, 0.20)
    vessel[600:700, 1:4] = (0.35, 0.37, 0.10)
    _tip(vessel, slice(400, 500), 110.0)
    ice = {f"ice_{k}": _pose(t, (*PLACE, 0.03 + 0.02 * k)) for k in range(3)}
    liquid = np.repeat(vessel[:, None, 1:4] + np.array([0, 0, 0.02]), 110, axis=1)
    liquid[420:] = (*PLACE, 0.05)
    liquid[:, 100:] = (*PLACE, 0.04)  # An earlier drink.
    contacts = [[("floor", "glass_base"), ("glass_wall3", "ice_0"), ("liquid_001", "glass_wall2")] for _ in t]
    for i in range(100, 750):
        contacts[i].append(("vessel_wall1", "gripper/left_pad1"))
    load = np.zeros((N, 7))
    load[:, 0] = t
    pinch = _pose(t, (0.2, 0.3, 0.05))
    return dict(vessel=vessel, glass=glass, ice=ice, liquid=liquid, liquid_t=t.copy(), contacts=contacts, load=load,
                pinch=pinch, arm=[[] for _ in t])


def _judge(run):
    return pj.judge(**run, geo=GEO, dt=DT)


def test_a_good_run_passes():
    v = _judge(_good())
    assert v.verdict == "PASS", v
    assert v.detail["in_glass"] == v.detail["left_vessel"] == 100


def _starts_tilted(r):
    _tip(r["vessel"], slice(0, 50), 5.0)


def _carried_tilted(r):
    _tip(r["vessel"], slice(200, 250), 20.0)


def _lost_on_the_way(r):
    r["liquid"][200:, 0] = (0.35, 0.37, 0.002)


def _some_left_behind(r):
    r["liquid"][:, :6] = r["vessel"][:, None, 1:4] + np.array([0, 0, 0.005])


def _stream_misses(r):
    r["liquid"][420:, :6] = (0.65, 0.26, 0.005)


def _three_splash_out(r):
    r["liquid"][420:, :3] = (0.65, 0.26, 0.005)


def _glass_slides(r):
    r["glass"][350:, 1] += 0.004
    for s in r["ice"].values():
        s[350:, 1] += 0.004


def _glass_tips(r):
    _tip(r["glass"], slice(450, 460), 3.0)


def _ice_leaves(r):
    r["ice"]["ice_2"][450:460, 3] = 0.16


def _earlier_drink_leaves(r):
    r["liquid"][450:, 105] = (0.65, 0.26, 0.005)


def _put_down_elsewhere(r):
    r["vessel"][700:, 1] += 0.015


def _still_rocking(r):
    _tip(r["vessel"], slice(900, None), 2.0)


def _gripper_on(name):
    def change(r):
        r["contacts"][450].append(("gripper/right_pad1", name))
    return change


def _vessel_on_glass(r):
    r["contacts"][450].append(("vessel_wall4", "glass_wall1"))


def _arm_on_glass(r):
    r["contacts"][450].append(("glass_wall1", ""))


def _wrist_on_the_counter(r):
    r["arm"][100].append(("floor", ""))


def _still_held(r):
    r["contacts"][-1].append(("gripper/right_pad1", "vessel_wall1"))


def _held_as_the_hold_starts(r):
    # Another part of the hand on another part of the vessel, named the other way round.
    r["contacts"][HOLD_ROW].append(("gripper/base_geom3", "vessel_base"))


def _turn_about(axis, row, stream):
    """Turns stream by 2 degrees about axis from 7 s, when the vessel is back, up to and including row."""
    a = np.radians(2.0) / 2
    stream[700:row + 1, 4:8] = (np.cos(a), *(np.sin(a) * np.eye(3)[axis]))


def _yaws(name):
    def change(r):
        _turn_about(2, REST_ROW, r["ice"][name] if name in r["ice"] else r[name])
    change.__name__ = f"{name}_turns_in_the_last_second"
    return change


def _ice_slides_at_the_end(r):
    r["ice"]["ice_1"][:REST_ROW + 1, 1] += 0.002


def _corner_above_the_rim(r):
    # The middle is 10 mm below the rim and the upper face 6 mm above it.
    r["ice"]["ice_2"][450:460, 3] = P.TUMBLER.height - 0.010


def _hand_too_near(r):
    r["pinch"][:, 1:4] = (SPOT[0] - 0.05, SPOT[1], 0.05)


def _hand_still_moving(r):
    r["pinch"][900:, 3] += 0.01


def _pushes_too_hard(r):
    r["load"][450, 2] = 51.0


def _twists_too_hard(r):
    r["load"][450, 6] = 3.1


@pytest.mark.parametrize("change, failed", [
    (_starts_tilted, {"started"}), (_carried_tilted, {"carried"}), (_lost_on_the_way, {"carried"}),
    (_some_left_behind, {"poured"}), (_stream_misses, {"poured", "aimed", "spill_within_limit"}),
    (_three_splash_out, {"spill_within_limit"}), (_glass_slides, {"glass_still"}), (_glass_tips, {"glass_still"}),
    (_ice_leaves, {"contents_stayed"}), (_earlier_drink_leaves, {"contents_stayed"}),
    (_put_down_elsewhere, {"returned"}), (_still_rocking, {"returned", "at_rest"}),
    (_gripper_on("glass_wall1"), {"only_the_vessel"}), (_gripper_on("ice_0"), {"only_the_vessel"}),
    (_gripper_on("liquid_001"), {"only_the_vessel"}), (_vessel_on_glass, {"only_the_vessel"}),
    (_arm_on_glass, {"only_the_vessel"}), (_wrist_on_the_counter, {"arm_free"}),
    (_still_held, {"let_go"}), (_held_as_the_hold_starts, {"let_go"}), (_yaws("vessel"), {"returned", "at_rest"}),
    (_yaws("glass"), {"at_rest"}), (_yaws("ice_0"), {"at_rest"}), (_ice_slides_at_the_end, {"at_rest"}),
    (_corner_above_the_rim, {"contents_stayed"}), (_hand_too_near, {"clear"}),
    (_hand_still_moving, {"clear"}), (_pushes_too_hard, {"within_rating"}), (_twists_too_hard, {"within_rating"}),
], ids=lambda x: x.__name__.strip("_") if callable(x) else "")
def test_each_fault_fails_its_own_check(change, failed):
    run = _good()
    change(run)
    v = _judge(run)
    assert v.verdict == "FAIL" and set(v.failed) == failed, v


def test_a_vessel_that_was_never_moved_fails():
    run = _good()
    run["vessel"] = _pose(run["vessel"][:, 0], (*SPOT, 0.0))
    run["liquid"][:, :100] = (*SPOT, 0.02)
    assert {"carried", "poured", "aimed"} <= set(_judge(run).failed)


@pytest.mark.parametrize("key, value", [
    ("vessel", None), ("glass", np.zeros((N, 8))), ("ice", {}), ("liquid", np.full((N, 110, 3), np.nan)),
    ("contacts", [[("floor",)]] * N), ("load", np.zeros((N - 1, 7))), ("pinch", "text"), ("arm", None)])
def test_a_malformed_stream_is_inconclusive(key, value):
    run = _good()
    run[key] = value
    assert _judge(run).verdict == "INCONCLUSIVE"


def _with(samples, value):
    return samples[:500] + [value] + samples[501:]


@pytest.mark.parametrize("key", ["contacts", "arm"])
@pytest.mark.parametrize("sample", [None, 3, "floor", {"floor": "glass_base"}, [None], [("floor",)], ["ab"], [(1, 2)]],
                         ids=str)
def test_a_broken_contact_sample_is_inconclusive(key, sample):
    run = _good()
    run[key] = _with(run[key], sample)
    assert _judge(run).verdict == "INCONCLUSIVE"


STREAMS = ("vessel", "glass", "ice", "liquid", "liquid_t", "contacts", "load", "pinch", "arm")


def _cut(value, rows):
    """value without the samples in rows."""
    keep = [i for i in range(N) if i not in rows]
    if isinstance(value, dict):
        return {k: (_cut(v, rows) if k == "ice_1" else v) for k, v in value.items()}
    return [value[i] for i in keep] if isinstance(value, list) else value[keep]


@pytest.mark.parametrize("key", STREAMS)
def test_a_record_that_is_one_sample_short_is_inconclusive(key):
    run = _good()
    run[key] = _cut(run[key], {N - 1})
    assert _judge(run).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("rows", [range(520, 525), range(100)], ids=["in_the_middle", "at_the_start"])
def test_a_gap_in_every_record_is_inconclusive(rows):
    run = _good()
    assert _judge({key: _cut(value, set(rows)) if key != "ice" else
                   {k: _cut(v, set(rows)) for k, v in value.items()} for key, value in run.items()}
                  ).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("key", ["vessel", "glass", "ice", "liquid_t", "load", "pinch"])
def test_a_record_on_another_clock_is_inconclusive(key):
    run = _good()
    record = run[key]["ice_1"] if key == "ice" else run[key]
    record[..., 0 if record.ndim > 1 else slice(None)] += DT
    assert _judge(run).verdict == "INCONCLUSIVE"


def test_a_missing_cube_is_inconclusive():
    run = _good()
    del run["ice"]["ice_1"]
    assert _judge(run).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("seed", P.SEEDS, ids=IDS)
@pytest.mark.parametrize("with_water", [False, True])
def test_the_five_cubes_settle_below_the_rim(seed, with_water):
    ice, _ = P.settled_glass(seed.ice, with_water)
    assert len(ice) == P.ICE_COUNT == 5
    assert P.ice_top(ice) < P.TUMBLER.height


def test_the_seeds_move_everything():
    for name in ("spot", "glass", "yaw_deg", "ice"):
        assert len({getattr(s, name) for s in P.SEEDS}) == len(P.SEEDS), name


@pytest.mark.parametrize("vessel", P.VESSELS)
def test_only_contact_holds_the_bodies_and_the_masses_are_right(vessel):
    model = P.build(vessel)
    v = P.VESSELS[vessel]
    for name, mass in ((P.VESSEL, v.body.mass), (P.GLASS, P.TUMBLER.mass), *((n, P.ICE_MASS) for n in P.ice_names())):
        body = model.body(name).id
        assert model.body_jntnum[body] == 1 and model.jnt_type[model.body_jntadr[body]] == 0, name
        assert model.body_mass[body] == pytest.approx(mass), name
        assert all(body not in (model.eq_obj1id[i], model.eq_obj2id[i]) for i in range(model.neq)), name
    particles = [model.body(f"liquid_{k:03d}").id for k in range(v.particles)]
    assert sum(model.body_mass[particles]) == pytest.approx(v.liquid_mass)
    assert all(model.body_jntnum[b] == 3 and model.body_parentid[b] == 0 for b in particles)
    # No actuator reaches anything but the arm and the gripper.
    assert model.nu == len(harness.ARM_ACTUATORS) + 1


@pytest.mark.parametrize("vessel", P.VESSELS)
@pytest.mark.parametrize("seed", P.SEEDS, ids=IDS)
def test_the_expert_pours_the_drink(vessel, seed):
    _, result = P.run(vessel, seed)
    assert result.episode.error is None and result.episode.audit.clean(), result.episode.audit
    v = P.verdict(vessel, seed, result)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name", P.CONTROLS)
def test_the_judge_rejects_each_negative_control(name):
    result, v = P.control(name)
    assert result.episode.error is None and result.episode.audit.clean(), result.episode.audit
    assert v.verdict == "FAIL" and P.CONTROLS[name][1] <= set(v.failed), v


@pytest.mark.parametrize("error, audit", [("controller raised", harness.Audit()),
                                          (None, harness.Audit(state_writes=1))], ids=["error", "tampered"])
def test_a_run_with_an_error_or_a_dirty_audit_never_passes(monkeypatch, error, audit):
    monkeypatch.setattr(pj, "judge", lambda *_: pj.Verdict("PASS"))
    episode = harness.Episode({P.VESSEL: None}, None, [], audit, error, 0.002)
    v = P.verdict("pitcher", P.SEEDS[0], P.Run(episode, None, {}, None, None, []))
    assert v.verdict == "FAIL" and v.failed == ["integrity"], v
