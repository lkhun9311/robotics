# SPDX-License-Identifier: Apache-2.0
"""Serving the straw: the scene, the expert on its layouts, the negative controls and the judge on changed records."""
import itertools

import numpy as np
import pytest

from tasks import espresso_lock as el
from tasks import harness, ice, ik, pour
from tasks import straw as S
from tasks import straw_judge as sj

LAYOUTS = [*S.SEEDS, S.CAFE]
IDS = [*(f"seed{i}" for i in range(len(S.SEEDS))), "cafe"]


@pytest.fixture(scope="module")
def served():
    """The café's run, which the judge's tests change one thing of."""
    return S.run(S.CAFE)


def _record(served):
    """A copy of what the judge gets from the café's run, safe to change."""
    e, arm = served[1].episode, served[1].arm
    return dict(streams={k: v.copy() for k, v in e.stream.items()}, contacts=list(e.contacts), arm=list(arm),
                load=e.load.copy(), pinch=e.pinch.copy(), geo=S.geometry(S.CAFE), dt=e.dt, seconds=S.plan_seconds())


def _judge(record):
    return sj.judge(**record)


def test_the_bin_stands_where_the_ice_task_has_it():
    """The pour's and the straw's café have the ice task's bin, turned the same way, as an obstacle."""
    def footprint(model, names):
        corners = []
        for name in names:
            g = model.geom(name)
            turn = el.mat_of(g.quat)[:2, :2]
            corners += [g.pos[:2] + turn @ (g.size[:2] * (a, b)) for a in (-1, 1) for b in (-1, 1)]
        return np.array(corners)

    bin_ = footprint(ice.build(), ("bin_l", "bin_r", "bin_b", "bin_f"))
    for model in (S.build(S.CAFE), pour.build("pitcher", pour.CAFE["pitcher"], loose=False)):
        box = footprint(model, ("cafe_bin",))
        for axis in (box[1] - box[0], box[2] - box[0]):
            unit = axis / np.linalg.norm(axis)
            assert abs(np.ptp(bin_ @ unit) - np.ptp(box @ unit)) < 0.006


def test_the_cafe_layout_passes(served):
    v = S.verdict(S.CAFE, served[1])
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("seed", S.SEEDS, ids=IDS[:-1])
def test_the_other_layouts_pass(seed):
    _, result = S.run(seed)
    v = S.verdict(seed, result)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name", S.CONTROLS)
def test_a_negative_control_fails_its_checks(name):
    result, v = S.control(name)
    assert result.episode.error is None and result.episode.audit.clean(), result.episode.audit
    assert v.verdict == "FAIL" and S.CONTROLS[name][1] <= set(v.failed), v


# -- the judge on the café's record with one thing changed
# s: the straw is free in the glass, the final hold, its last second, and the end.
LET_GO, EARLY, LATE, END = 14.5, 16.8, 17.8, 18.4
ONE = 0.002  # s, one sample.


def _rows(start, seconds):
    a = int(round(start / ONE))
    return slice(a, a + int(round(seconds / ONE)))


def _shift(name, start, seconds, by):
    def change(r):
        (r["pinch"] if name == "pinch" else r["streams"][name])[_rows(start, seconds), 1:4] += by
    return change


def _turn(name, start, seconds, deg, axis=2):
    def change(r):
        s = (r["pinch"] if name == "pinch" else r["streams"][name])
        a = np.radians(deg)
        turn = S.rotvec(a * np.eye(3)[axis])
        for i in range(*_rows(start, seconds).indices(len(s))):
            s[i, 4:8] = el.quat_of(turn @ el.mat_of(s[i, 4:8]))
    return change


def _both(*changes):
    def change(r):
        for c in changes:
            c(r)
    return change


def _touch(start, *pair, key="contacts"):
    def change(r):
        i = _rows(start, ONE).start
        r[key][i] = [*r[key][i], pair]
    return change


def _without(start, seconds, finger):
    def change(r):
        for i in range(*_rows(start, seconds).indices(len(r["contacts"]))):
            r["contacts"][i] = [p for p in r["contacts"][i] if not any(x.startswith(finger) for x in p[:2])]
    return change


def _push(start, column, value):
    def change(r):
        r["load"][_rows(start, ONE), column] = value
    return change


def _touched_and_then_shoved(r):
    # One finger brushes the straw, and half a second later it slides by itself on the napkin.
    _touch(0.5, "gripper/left_pad1", "straw")(r)
    _shift("straw", 1.0, 0.1, (0, 0.004, 0))(r)


def _slack_and_then_open(r):
    # For 10 ms the pads touch without any force, and for 14 ms more they do not touch at all.
    # The step that ends with the first new touch began without one, so its load is zero too.
    r["load"][_rows(8.0, 0.026), 1:] = 0.0
    _without(8.010, 0.014, "gripper/")(r)


def _juggle(r):
    # No single lapse is longer than 10 ms, and together they are 30 ms.
    for start in (8.0, 8.1, 8.2):
        _without(start, 0.010, "gripper/left_")(r)


def _sink_into_the_wall(r):
    # It leans on the wall, and 2.8 mm farther its side is most of the way through the glass.
    s, i = r["streams"]["straw"], _rows(EARLY, ONE).start
    up = el.mat_of(s[i, 4:8])[:, 2]
    s[i, 1:3] += 0.0028 * up[:2] / np.linalg.norm(up[:2])


def _poke_through_the_wall(r):
    # Its lower end stays where it is, and it leans over so far that it would have to go through the glass.
    s, i = r["streams"]["straw"], _rows(LET_GO, ONE).start
    up = el.mat_of(s[i, 4:8])[:, 2]
    low = s[i, 1:4] - up * S.STRAW_LEN / 2
    turn = S.rotvec(np.radians(25.0) * np.cross([0.0, 0.0, 1.0], up) / np.linalg.norm(up[:2]))
    s[i, 1:4], s[i, 4:8] = low + turn @ up * S.STRAW_LEN / 2, el.quat_of(turn @ el.mat_of(s[i, 4:8]))


@pytest.mark.parametrize("change, failed", [
    (_shift("straw", 0.0, 0.1, (0.006, 0, 0)), {"started", "held"}),
    (_turn("straw", 0.0, 0.1, 4.0, 1), {"started", "held"}),
    (_touch(0.0, "gripper/left_pad1", "straw"), {"started"}), (_shift("straw", 1.0, 0.1, (0, 0.004, 0)), {"held"}),
    (_touched_and_then_shoved, {"held"}), (_turn("straw", 0.0, 1.0, 20.0), {"started", "held"}),
    (_shift("straw", LET_GO, ONE, (0, 0, -0.0028)), {"stays_in"}), (_sink_into_the_wall, {"stays_in", "stands"}),
    (_without(8.0, 0.03, "gripper/left_"), {"held"}), (_without(8.0, 0.03, "gripper/right_"), {"held"}),
    (_juggle, {"held"}), (_slack_and_then_open, {"held"}),
    (_shift("straw", LET_GO, ONE, (0, 0, 0.15)), {"held", "stays_in"}),
    (_shift("straw", LET_GO, ONE, (0.025, 0, 0)), {"held", "stays_in"}), (_poke_through_the_wall, {"held", "stays_in"}),
    (_shift("straw", 16.0, 9.0, (0, 0, 0.012)), {"stands"}),
    (_shift("glass", 9.0, 9.9, (0.004, 0, 0)), {"glass_still", "ice_stayed"}),
    (_both(_shift("glass", 8.0, 1.0, (0.002, 0, 0)), _shift("glass", 9.0, 1.0, (-0.002, 0, 0))), {"glass_still"}),
    (_turn("glass", 9.0, ONE, 2.5, 0), {"glass_still"}), (_turn("glass", 9.0, 9.9, 2.5), {"glass_still"}),
    (_shift("ice_0", 9.0, ONE, (0.013, 0, 0)), {"ice_stayed"}),
    (_shift("ice_0", 9.0, ONE, (0, 0, -0.004)), {"ice_stayed"}),
    (_shift("ice_2", 9.0, ONE, (0, 0, 0.060)), {"ice_stayed"}),
    (_shift("ice_0", 9.0, ONE, (0.060, 0, 0)), {"ice_stayed"}),
    (_touch(9.0, "gripper/left_pad1", "glass_wall3"), {"only_the_straw"}),
    (_touch(9.0, "ice_1", "gripper/left_pad1"), {"only_the_straw"}),
    (_touch(9.0, "straw", "cafe_board"), {"only_the_straw"}),
    (_touch(9.0, "glass_wall1", "napkin"), {"only_the_straw"}),
    (_shift("pinch", 11.8, ONE, (0, 0, -0.020)), {"outside_the_glass"}),
    (_touch(9.0, "cafe_guard_r", "forearm_link", key="arm"), {"arm_free"}),
    (_touch(END - sj.HOLD_S, "straw", "gripper/base_geom1"), {"let_go"}),
    (_shift("pinch", EARLY, 0.2, (0, 0, 0.003)), {"clear"}), (_turn("pinch", EARLY, 0.2, 2.0), {"clear"}),
    (_both(_shift("pinch", 16.5, 0.1, (0.0015, 0, 0)), _shift("pinch", 16.6, 0.1, (-0.0015, 0, 0))), {"clear"}),
    (_shift("straw", LATE, 0.1, (0, 0.0015, 0)), {"at_rest"}), (_turn("straw", LATE, 0.1, 2.0), {"at_rest"}),
    (_shift("glass", LATE, 0.1, (0, 0.0015, 0)), {"at_rest"}), (_turn("glass", LATE, 0.1, 1.5), {"at_rest"}),
    (_shift("ice_3", LATE, 0.1, (0, 0.0015, 0)), {"at_rest"}), (_turn("ice_3", LATE, 0.1, 2.0), {"at_rest"}),
    (_both(_shift("glass", LATE, 0.1, (0.0009, 0, 0)), _shift("glass", LATE + 0.1, 0.1, (-0.0009, 0, 0))), {"at_rest"}),
    (_shift("ice_3", 9.0, END - sj.REST_S - 9.0 + ONE, (0, 0.0015, 0)), {"at_rest"}),
    (_push(9.0, 2, 51.0), {"within_rating"}), (_push(9.0, 4, 5.1), {"within_rating"}),
    (_push(9.0, 6, 3.1), {"within_rating"}),
])
def test_one_fault_fails_its_own_check(served, change, failed):
    record = _record(served)
    change(record)
    v = _judge(record)
    assert v.verdict == "FAIL" and set(v.failed) == failed, v


def _hand_far_along_the_straw(r):
    i = _rows(8.0, ONE).start
    r["pinch"][i, 1:4] = r["streams"]["straw"][i, 1:4] + el.mat_of(r["streams"]["straw"][i, 4:8])[:, 2] * 1.0


def _one_cube_twice(r):
    i = _rows(9.0, ONE)
    r["streams"]["ice_1"][i] = r["streams"]["ice_0"][i]


def _load_as_the_first_touch_appears(r):
    touch = [any(any(x.startswith("gripper/") for x in p[:2]) for p in pairs) for pairs in r["contacts"]]
    r["load"][touch.index(True), 3] = 2.0


def _no_load(r):
    r["load"][:, 1:] = 0.0


def _no_load_for_one_sample(r):
    r["load"][_rows(8.0, ONE), 1:] = 0.0


def _no_load_for_long_before_it_opens(r):
    r["load"][_rows(8.0, 0.034), 1:] = 0.0
    _without(8.030, 0.004, "gripper/")(r)


def _five_percent_too_light(r):
    r["load"][:, 1:] *= 0.95


def _finger_touches_from_afar(r):
    _touch(0.5, "gripper/left_pad1", "straw")(r)
    _shift("pinch", 0.5, ONE, (0, 0, 0.3))(r)


@pytest.mark.parametrize("change", [
    _shift("pinch", 4.6, ONE, (0, 0.05, 0)), _shift("pinch", 8.0, ONE, (0, 0.05, 0)), _hand_far_along_the_straw,
    _one_cube_twice, _no_load, _push(17.0, 3, 2.0), _load_as_the_first_touch_appears,
    _push(0.0, 3, 1e-6), _push(0.0, 5, 1e-6), _no_load_for_one_sample, _five_percent_too_light,
    _no_load_for_long_before_it_opens,
    _finger_touches_from_afar])
def test_records_that_contradict_each_other_are_inconclusive(served, change):
    record = _record(served)
    change(record)
    assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("broken", [
    dict(streams=None), dict(streams={}), dict(contacts=None), dict(arm=None), dict(load=None), dict(pinch="text"),
    dict(dt=None), dict(dt=0.0), dict(dt=float("nan")), dict(dt="0.002"), dict(dt=True), dict(dt=0.002 + 0j),
    dict(dt=10 ** 400), dict(dt=1e-320), dict(seconds=None), dict(seconds=float("inf")), dict(seconds="18.4"),
    dict(seconds=18.4 + 0j), dict(seconds=18.0)], ids=str)
def test_a_malformed_input_is_inconclusive(served, broken):
    assert _judge({**_record(served), **broken}).verdict == "INCONCLUSIVE"


KEYS = ("straw", "glass", "ice_1", "load", "pinch")


def _put(record, key, change):
    """Replaces one record of arrays or lists by change of it."""
    home = record["streams"] if key in record["streams"] else record
    home[key] = change(home[key])


@pytest.mark.parametrize("key", KEYS)
@pytest.mark.parametrize("dtype", [complex, bool, str, object])
def test_a_record_of_anything_but_real_numbers_is_inconclusive(served, key, dtype):
    record = _record(served)
    _put(record, key, lambda a: a[:].astype(dtype))
    assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("key", KEYS)
def test_a_value_that_is_not_finite_or_a_shifted_clock_is_inconclusive(served, key):
    for column, value in ((2, np.nan), (0, 5.0)):
        record = _record(served)
        (record["streams"] if key in record["streams"] else record)[key][700, column] = value
        assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("key", [*KEYS, "contacts", "arm"])
def test_a_record_one_sample_short_is_inconclusive(served, key):
    record = _record(served)
    _put(record, key, lambda a: a[:-1])
    assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("cut", [slice(-500, None), slice(0, 500), slice(4000, 4100)], ids=["end", "start", "middle"])
def test_a_stretch_missing_from_every_record_is_inconclusive(served, cut):
    record = _record(served)
    keep = np.ones(len(record["load"]), dtype=bool)
    keep[cut] = False
    rows = np.flatnonzero(keep)
    for key in [*record["streams"], "load", "pinch", "contacts", "arm"]:
        _put(record, key, lambda a: a[rows] if isinstance(a, np.ndarray) else [a[i] for i in rows])
    assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("seconds", [1e308, 1e-308])
def test_an_absurd_plan_is_inconclusive(served, seconds):
    assert _judge({**_record(served), "seconds": seconds}).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("late", [-1.5e-6, 1.5e-6])
@pytest.mark.parametrize("which", ["last", "boundary"])
def test_the_hold_starts_on_its_sample_however_the_times_jitter(served, late, which):
    # The times stay within the clock's tolerance, and the gripper lets go of the straw one sample before the hold.
    boundary = _rows(END - sj.HOLD_S, ONE).start
    for touch, failed in ((boundary - 1, []), (boundary, ["let_go"])):
        record = _record(served)
        for s in (*record["streams"].values(), record["load"], record["pinch"]):
            s[-1 if which == "last" else boundary, 0] += late
        _touch(touch * ONE, "gripper/base_geom1", "straw")(record)
        v = _judge(record)
        assert v.verdict != "INCONCLUSIVE" and v.failed == failed, v


@pytest.mark.parametrize("late", [-1.5e-6, 1.5e-6])
def test_the_rest_starts_on_its_sample_however_the_times_jitter(served, late):
    boundary = _rows(END - sj.REST_S, ONE).start
    for last, failed in ((boundary - 1, []), (boundary, ["at_rest"])):
        record = _record(served)
        for s in (*record["streams"].values(), record["load"], record["pinch"]):
            s[-1, 0] += late
        record["streams"]["ice_3"][5000:last + 1, 2] += 0.0015
        v = _judge(record)
        assert v.verdict != "INCONCLUSIVE" and v.failed == failed, v


def test_a_hand_that_circles_is_as_far_out_as_its_circle_is_wide(served):
    """A circle of 1.8 mm is within the 2 mm the hand may drift, and its box's diagonal is not; one of 2.2 mm is out."""
    def judged(width):
        r = _record(served)
        n = int(round(sj.HOLD_S / r["dt"])) - 10
        a = np.linspace(0, 2 * np.pi, n)
        r["pinch"][-n:, 1:3] += width / 2 * (np.column_stack([np.cos(a), np.sin(a)]) - [1.0, 0.0])
        return _judge(r)

    assert judged(0.0018).verdict == "PASS", judged(0.0018)
    assert judged(0.0022).failed == ["clear"]


def test_a_clock_that_runs_slightly_fast_is_inconclusive(served):
    r = _record(served)
    r["streams"] = {k: v * np.r_[0.9995, np.ones(7)] for k, v in r["streams"].items()}
    r["load"], r["pinch"] = r["load"] * np.r_[0.9995, np.ones(6)], r["pinch"] * np.r_[0.9995, np.ones(7)]
    assert _judge(r).verdict == "INCONCLUSIVE"


def test_a_clock_that_jumps_in_every_record_is_inconclusive(served):
    # The number of samples is right, and a tenth of a second is missing between two of them.
    record = _record(served)
    for s in (*record["streams"].values(), record["load"], record["pinch"]):
        s[4000:, 0] += 0.1
    assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("key", ["contacts", "arm"])
@pytest.mark.parametrize("sample", [None, 3, "floor", {"straw": "napkin"}, [None], [("straw",)], ["ab"], [(1, 2)]],
                         ids=str)
def test_a_broken_contact_sample_is_inconclusive(served, key, sample):
    record = _record(served)
    record[key][500] = sample
    assert _judge(record).verdict == "INCONCLUSIVE"


def test_a_stream_under_another_name_is_inconclusive(served):
    record = _record(served)
    record["streams"]["cube_1"] = record["streams"].pop("ice_1")
    assert _judge(record).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("error, audit", [("controller raised", harness.Audit()),
                                          (None, harness.Audit(state_writes=1))], ids=["error", "tampered"])
def test_a_run_with_an_error_or_a_dirty_audit_never_passes(monkeypatch, error, audit):
    monkeypatch.setattr(sj, "judge", lambda *_: sj.Verdict("PASS"))
    v = S.verdict(S.CAFE, S.Run(harness.Episode({}, None, [], audit, error, 0.002), []))
    assert v.verdict == "FAIL" and v.failed == ["integrity"], v


def test_the_straw_is_let_go_as_far_above_the_floor_as_planned(served):
    e = served[1].episode
    last = max(i for i, pairs in enumerate(e.contacts)
               if {"left", "right"} <= {x.split("/")[1].split("_")[0] for p in pairs if "straw" in p[:2] for x in p[:2]
                                        if x.startswith("gripper/")})
    s, g = e.stream["straw"][last], e.stream["glass"][last]
    end = s[1:4] - el.mat_of(s[4:8])[:, 2] * S.STRAW_LEN / 2
    assert end[2] - g[3] - ice.GLASS_BASE == pytest.approx(S.LET_GO, abs=0.0015)


# -- the scene
def test_the_seeds_move_everything():
    for name in ("straw", "angle_deg", "glass", "ice"):
        assert len({getattr(s, name) for s in S.SEEDS}) == len(S.SEEDS), name


@pytest.mark.parametrize("seed", LAYOUTS, ids=IDS)
def test_only_contact_holds_the_bodies_and_the_ice_is_below_the_rim(seed):
    model = S.build(seed)
    for name in (S.STRAW, S.GLASS, *ice.ice_names()):
        body = model.body(name).id
        assert model.body_jntnum[body] == 1 and model.jnt_type[model.body_jntadr[body]] == 0, name
        assert all(body not in (model.eq_obj1id[i], model.eq_obj2id[i]) for i in range(model.neq)), name
    assert model.nu == len(harness.ARM_ACTUATORS) + 1
    for p in S.settled_ice(seed.ice):
        assert p[2] + np.abs(el.mat_of(p[3:])[2]) @ ice.ICE_HALF < S.RIM


def test_the_straw_weighs_and_turns_as_a_paper_tube():
    model = S.build()
    body = model.body(S.STRAW).id
    # A thin tube: m r^2 about its length, and m (r^2 / 2 + L^2 / 12) across it.
    r = S.STRAW_R - S.STRAW_WALL / 2
    assert model.body_mass[body] == pytest.approx(0.0013)
    assert sorted(model.body_inertia[body]) == pytest.approx(
        [0.0013 * r ** 2, *[0.0013 * (r ** 2 / 2 + S.STRAW_LEN ** 2 / 12)] * 2], rel=0.02)
    assert model.body_ipos[body] == pytest.approx([0.0, 0.0, 0.0])


def test_the_straw_lies_still_on_the_napkin():
    import mujoco

    model = S.build()
    data = mujoco.MjData(model)
    for _ in range(1500):
        mujoco.mj_step(model, data)
    assert np.linalg.norm(data.body(S.STRAW).xpos - model.body(S.STRAW).pos) < 3e-4


class _Nothing:
    """A controller that ends the run at once."""

    def reset(self, snap):
        pass

    def act(self, snap):
        return None


def _start(monkeypatch, q):
    monkeypatch.setattr(S, "start_q", lambda model, seed: np.array(q))
    monkeypatch.setattr(S, "Expert", lambda *_: _Nothing())


@pytest.mark.parametrize("q, pair", [([np.pi / 2, 0, 0, 0, 0, 0], ("forearm_link", "cafe_guard_l")),
                                     ([np.pi / 2, -1.57, 2.8, 0, 0, 0], ("upper_arm_link", "wrist_2_link"))],
                         ids=["guard", "itself"])
def test_the_judge_sees_what_the_arm_touches(monkeypatch, q, pair):
    _start(monkeypatch, q)
    _, result = S.run(S.CAFE, seconds=0.01)
    assert pair in result.arm[0] or pair[::-1] in result.arm[0], result.arm


def _hand_at(model, at):
    """A posture with the hand pointing down and its pinch point at at."""
    for lift, elbow, w1, w2 in itertools.product((-2.0, -1.0), (1.6, -1.6), (-3.1, -1.5, 0.0, 1.5), (-1.57, 1.57)):
        for turn in (0.0, np.pi):
            try:
                return ik.solve(model, at, ik.top_down(0.0),
                                np.array([np.arctan2(at[1], at[0]) - turn, lift, elbow, w1, w2, 0.0]))
            except ik.Unreachable:
                continue
    raise AssertionError(at)


@pytest.mark.parametrize("vessel, q", [("cafe_pitcher", [np.radians(-133), 0.3, 0, 0, 0, 0]),
                                       ("cafe_cup", [np.radians(-90), 0.2, 0, 0, 0, 0])])
def test_the_judge_sees_the_vessels_of_the_earlier_clips(served, monkeypatch, vessel, q):
    at = S.pour.spot_of(S.pour.CAFE[vessel[len("cafe_"):]])
    model = served[0]
    assert model.geom(vessel).pos[:2] == pytest.approx(at[:2])
    assert model.geom(vessel).pos[2] - model.geom(vessel).size[1] == pytest.approx(at[2])
    _start(monkeypatch, q)
    _, result = S.run(S.CAFE, seconds=0.01)
    assert any(vessel in pair for pair in result.arm[0]), result.arm
    # And the hand, pointing down with one finger in it.
    _start(monkeypatch, _hand_at(model, at + [0.035, 0, 0.06]))
    _, result = S.run(S.CAFE, seconds=0.01)
    found = [pair for pair in result.episode.contacts[0] if vessel in pair[:2]]
    assert found and all(x == vessel or x.startswith("gripper/") for pair in found for x in pair[:2])
    record = _record(served)
    record["contacts"][0] = [*record["contacts"][0], found[0]]
    assert "only_the_straw" in _judge(record).failed


def test_the_renderer_gets_every_pose_from_the_start_on(monkeypatch):
    _start(monkeypatch, [0, -1.5, 0, 0, 0, 0])
    seen = []
    model, result = S.run(S.CAFE, seconds=0.01, observe=lambda *x: seen.append(x))
    t, qpos, ctrl = seen[0]
    poses = S.frame(model, qpos)
    assert t == 0.0 and ctrl[1] == -1.5 and result.arm == [[]]
    assert set(poses) == {"straw", "glass", *ice.ice_names()}
    for name, pose in poses.items():
        assert pose == pytest.approx(np.concatenate([model.body(name).pos, model.body(name).quat])), name
