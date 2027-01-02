# SPDX-License-Identifier: Apache-2.0
"""The ice task: three layouts pass, every negative control fails its check, and the judge catches altered records."""
import copy

import numpy as np
import pytest

from tasks import ice, ice_judge


@pytest.fixture(scope="module")
def episode():
    return ice.run(ice.SEEDS[0])[1]


def judged(episode, *, streams=None, arms=None, contacts=None, load=None):
    return ice_judge.judge(streams or episode.stream, arms or episode.joints, contacts or episode.contacts,
                           episode.load if load is None else load, ice.geometry(), episode.dt, ice.plan_seconds())


def moved(episode, name, rows, offset):
    streams = copy.deepcopy(episode.stream)
    streams[name][rows, 1:4] += offset
    return streams


def test_the_first_layout_passes(episode):
    v = ice.verdict(ice.SEEDS[0], episode)
    assert v.outcome == "PASS", (v.failed, v.detail)


@pytest.mark.parametrize("seed", ice.SEEDS[1:])
def test_the_other_layouts_pass(seed):
    v = ice.verdict(seed, ice.run(seed)[1])
    assert v.outcome == "PASS", (v.failed, v.detail)


@pytest.mark.parametrize("name", ice.CONTROLS)
def test_a_negative_control_fails_its_check(name):
    _, v = ice.control(name)
    assert v.outcome == "FAIL" and ice.CONTROLS[name][1] <= set(v.failed), (v.failed, v.detail)


def test_nothing_ties_the_tongs_or_the_ice_to_anything():
    model = ice.build()
    # Connect and weld constraints name bodies; the gripper's own joint coupling names joints.
    ties = [i for i in range(model.neq) if model.eq_type[i] in (0, 1)]
    tied = {model.body(b).name for i in ties for b in (model.eq_obj1id[i], model.eq_obj2id[i])}
    assert ties and all(name.startswith("gripper/") for name in tied), tied
    assert all(model.jnt_stiffness[model.joint(j).id] > 0 for j in ice.ARM_JOINTS)


def test_a_cube_that_jumps_out_of_the_glass_fails_kept(episode):
    n = len(episode.stream["ice_0"])
    v = judged(episode, streams=moved(episode, "ice_0", slice(n // 2, n // 2 + 5), [0.2, 0, 0]))
    assert v.failed == ["kept"]


def test_a_glass_pushed_4_mm_fails_glass_still(episode):
    streams = copy.deepcopy(episode.stream)
    half = len(streams["glass"]) // 2
    for name in ("glass", *ice.ice_names()):
        streams[name][half:, 1] += 0.004
    assert "glass_still" in judged(episode, streams=streams).failed


def test_a_lapse_of_30_ms_while_carrying_fails_tongs_held(episode):
    contacts = list(episode.contacts)
    at, n = len(contacts) // 2, int(round(0.030 / episode.dt))
    for i in range(at, at + n):
        contacts[i] = [c for c in contacts[i] if not any(x.startswith("gripper/") for x in c[:2])]
    assert judged(episode, contacts=contacts).failed == ["tongs_held"]


@pytest.mark.parametrize("pair", [("gripper/left_pad1", "ice_3"), ("ice_2", "floor"),
                                  ("tong_left_plate", "glass_wall3"), ("forearm", "glass_wall3")])
def test_one_stray_contact_fails(episode, pair):
    contacts = list(episode.contacts)
    contacts[100] = [*contacts[100], (*pair, np.zeros(3), np.zeros(3))]
    assert judged(episode, contacts=contacts).failed == ["no_stray_contact"]


@pytest.mark.parametrize("column, value", [(2, 51.0), (4, 5.1), (6, 3.1)])
def test_a_load_past_the_grippers_rating_fails(episode, column, value):
    load = episode.load.copy()
    load[200, column] = -value
    assert judged(episode, load=load).failed == ["within_rating"]


def test_tongs_that_end_off_the_peg_fail_hung_up(episode):
    n = len(episode.stream["tong"])
    v = judged(episode, streams=moved(episode, "tong", slice(n - 600, n), [0, 0, -0.01]))
    assert v.failed == ["hung_up"]


@pytest.mark.parametrize("part", ["tong_left_plate", "tong_bend"])
def test_a_gripper_still_touching_the_hung_tongs_fails_hung_up(episode, part):
    contacts = list(episode.contacts)
    at = -int(round(ice_judge.STILL_S / episode.dt)) - 1  # Exactly one second before the end.
    contacts[at] = [*contacts[at], ("gripper/left_pad1", part, np.zeros(3), np.zeros(3))]
    assert judged(episode, contacts=contacts).failed == ["hung_up"]


@pytest.mark.parametrize("name, check", [("tong", "hung_up"), ("ice_2", "delivered"), ("glass", "glass_still")])
def test_a_body_that_still_turns_at_the_end_is_not_at_rest(episode, name, check):
    streams = copy.deepcopy(episode.stream)
    half = np.radians(3.0) / 2
    w, x, y, z = streams[name][-200, 4:8]
    # The recorded orientation turned by 3 degrees about the world's vertical axis.
    c, s = np.cos(half), np.sin(half)
    streams[name][-200, 4:8] = [c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w]
    assert judged(episode, streams=streams).failed == [check]


@pytest.mark.parametrize("sample", [None, [("ice_0",)], [(3, "ice_0")]])
def test_a_broken_contact_sample_is_inconclusive(episode, sample):
    contacts = list(episode.contacts)
    contacts[300] = sample
    assert judged(episode, contacts=contacts).outcome == "INCONCLUSIVE"


@pytest.mark.parametrize("joint", ice.ARM_JOINTS)
def test_an_arm_that_still_swings_on_its_hinge_fails_hung_up(episode, joint):
    arms = copy.deepcopy(episode.joints)
    arms[joint][-200, 1] += np.radians(3.0)
    assert judged(episode, arms=arms).failed == ["hung_up"]


def test_a_cube_that_flies_without_the_tongs_fails_carried(episode):
    cube = episode.stream["ice_2"]
    lifted = int(np.argmax(cube[:, 3] > cube[0, 3] + 0.1))
    contacts, n = list(episode.contacts), int(round(0.030 / episode.dt))
    for i in range(lifted, lifted + n):
        contacts[i] = [c for c in contacts[i] if "ice_2" not in c[:2]]
    assert judged(episode, contacts=contacts).failed == ["carried"]


@pytest.mark.parametrize("broken", [
    {"streams": None}, {"arms": None}, {"arms": 3}, {"contacts": None}, {"load": None}, {"dt": None}, {"dt": True},
    {"dt": 0.0}, {"dt": float("nan")}, {"dt": "0.002"}, {"seconds": None}, {"seconds": float("inf")},
])
def test_a_malformed_input_is_inconclusive(episode, broken):
    given = {"streams": episode.stream, "arms": episode.joints, "contacts": episode.contacts, "load": episode.load,
             "geo": ice.geometry(), "dt": episode.dt, "seconds": ice.plan_seconds(), **broken}
    assert ice_judge.judge(**given).outcome == "INCONCLUSIVE"


@pytest.mark.parametrize("which", ["streams", "arms", "load"])
def test_a_complex_record_is_inconclusive(episode, which):
    given = {"streams": dict(episode.stream), "arms": dict(episode.joints), "load": episode.load}
    if which == "load":
        given["load"] = episode.load + 0j
    else:
        name = next(iter(given[which]))
        given[which][name] = given[which][name] + 0j
    assert judged(episode, **given).outcome == "INCONCLUSIVE"


def test_a_cube_that_rests_across_the_rim_fails_delivered(episode):
    # Its centre ends 10 mm below the rim, so its top stands above it.
    cube = episode.stream["ice_3"]
    lift = ice.BOARD_TOP + ice.GLASS_H - 0.010 - cube[-1, 3]
    n = int(round(2 / episode.dt))
    assert judged(episode, streams=moved(episode, "ice_3", slice(-n, None), [0, 0, lift])).failed == ["delivered"]


def test_a_cube_lifted_before_the_tongs_hold_it_fails_carried(episode):
    cube = episode.stream["ice_1"]
    rise = int(np.argmax(cube[:, 3] > cube[0, 3] + 0.003))
    assert np.linalg.norm(cube[rise, 1:4] - cube[0, 1:4]) < 0.02
    contacts = list(episode.contacts)
    for i in range(rise, rise + int(round(0.030 / episode.dt))):
        contacts[i] = [c for c in contacts[i] if "ice_1" not in c[:2]]
    assert judged(episode, contacts=contacts).failed == ["carried"]


def test_a_clock_that_runs_slightly_fast_is_inconclusive(episode):
    def scaled(a):
        out = a.copy()
        out[:, 0] *= 0.9995
        return out

    v = judged(episode, streams={k: scaled(a) for k, a in episode.stream.items()},
               arms={k: scaled(a) for k, a in episode.joints.items()}, load=scaled(episode.load))
    assert v.outcome == "INCONCLUSIVE"


def test_two_short_lapses_with_a_stop_at_the_peg_between_them_pass(episode):
    # 12 ms without the gripper, 12 ms hanging at the peg, and 12 ms without the gripper again.
    at, n = len(episode.contacts) // 2, int(round(0.012 / episode.dt))
    streams, contacts = copy.deepcopy(episode.stream), list(episode.contacts)
    streams["tong"][at + n:at + 2 * n, 1:4] = ice.geometry().peg
    for i in (*range(at, at + n), *range(at + 2 * n, at + 3 * n)):
        contacts[i] = [c for c in contacts[i] if not any(x.startswith("gripper/") for x in c[:2])]
    v = judged(episode, streams=streams, contacts=contacts)
    assert v.outcome == "PASS", (v.failed, v.detail)


def test_a_hinge_record_under_another_name_is_inconclusive(episode):
    arms = {"tong_right": episode.joints["tong_right"], "other": episode.joints["tong_right"]}
    assert judged(episode, arms=arms).outcome == "INCONCLUSIVE"


def test_a_record_cut_before_its_end_is_inconclusive(episode):
    n = len(episode.contacts) - 500
    v = judged(episode, streams={k: a[:n] for k, a in episode.stream.items()}, contacts=episode.contacts[:n],
               arms={k: a[:n] for k, a in episode.joints.items()}, load=episode.load[:n])
    assert v.outcome == "INCONCLUSIVE"


def test_a_load_record_shorter_than_the_run_is_inconclusive(episode):
    assert judged(episode, load=episode.load[:1]).outcome == "INCONCLUSIVE"


def test_a_stretch_cut_out_of_every_record_is_inconclusive(episode):
    # The quiet end is repeated, so the records keep their length and only their clock tells.
    n = len(episode.contacts)
    keep = np.r_[0:5000, 5010:n, n - 10:n]
    v = judged(episode, streams={k: a[keep] for k, a in episode.stream.items()},
               arms={k: a[keep] for k, a in episode.joints.items()},
               contacts=[episode.contacts[i] for i in keep], load=episode.load[keep])
    assert v.outcome == "INCONCLUSIVE"


def test_a_missing_or_broken_stream_is_inconclusive(episode):
    streams = copy.deepcopy(episode.stream)
    streams["ice_1"][10, 2] = np.nan
    assert judged(episode, streams=streams).outcome == "INCONCLUSIVE"
    assert judged(episode, contacts=episode.contacts[:-1]).outcome == "INCONCLUSIVE"
    del streams["ice_1"]
    assert judged(episode, streams=streams).outcome == "INCONCLUSIVE"
