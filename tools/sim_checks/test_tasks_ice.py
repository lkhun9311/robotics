# SPDX-License-Identifier: Apache-2.0
"""The ice task: three layouts pass, every negative control fails its check, and the judge catches altered records."""
import copy

import numpy as np
import pytest

from tasks import ice, ice_judge


@pytest.fixture(scope="module")
def episode():
    return ice.run(ice.SEEDS[0])[1]


def judged(episode, *, streams=None, contacts=None, load=None):
    return ice_judge.judge(streams or episode.stream, contacts or episode.contacts,
                           episode.load if load is None else load, ice.geometry(), episode.dt, ice.plan_seconds())


def moved(episode, name, rows, offset):
    streams = copy.deepcopy(episode.stream)
    streams[name][rows, 1:4] += offset
    return streams


def without(episode, name, first, seconds):
    """The contacts with every one that names name taken out for seconds from sample first."""
    contacts = list(episode.contacts)
    for i in range(first, first + int(round(seconds / episode.dt))):
        contacts[i] = [c for c in contacts[i] if name not in c[:2]]
    return contacts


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


def test_nothing_ties_the_ice_to_anything():
    model = ice.build()
    # Connect and weld constraints name bodies; the gripper's own joint coupling names joints.
    ties = [i for i in range(model.neq) if model.eq_type[i] in (0, 1)]
    tied = {model.body(b).name for i in ties for b in (model.eq_obj1id[i], model.eq_obj2id[i])}
    assert ties and all(name.startswith("gripper/") for name in tied), tied


def test_a_cube_that_jumps_out_of_the_glass_fails_kept(episode):
    n = len(episode.stream["ice_0"])
    v = judged(episode, streams=moved(episode, "ice_0", slice(n // 2, n // 2 + 5), [0.2, 0, 0]))
    assert v.failed == ["kept"]


def test_a_cube_that_rests_across_the_rim_fails_delivered(episode):
    # Its centre ends 10 mm below the rim, so its top stands above it.
    cube = episode.stream["ice_3"]
    lift = ice.BOARD_TOP + ice.GLASS_H - 0.010 - cube[-1, 3]
    n = int(round(2 / episode.dt))
    assert judged(episode, streams=moved(episode, "ice_3", slice(-n, None), [0, 0, lift])).failed == ["delivered"]


def test_a_glass_pushed_4_mm_fails_glass_still(episode):
    streams = copy.deepcopy(episode.stream)
    half = len(streams["glass"]) // 2
    for name in ("glass", *ice.ice_names()):
        streams[name][half:, 1] += 0.004
    assert "glass_still" in judged(episode, streams=streams).failed


@pytest.mark.parametrize("name, check", [("ice_2", "delivered"), ("glass", "glass_still")])
def test_a_body_that_still_turns_at_the_end_is_not_at_rest(episode, name, check):
    streams = copy.deepcopy(episode.stream)
    half = np.radians(3.0) / 2
    w, x, y, z = streams[name][-200, 4:8]
    # The recorded orientation turned by 3 degrees about the world's vertical axis.
    c, s = np.cos(half), np.sin(half)
    streams[name][-200, 4:8] = [c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w]
    assert judged(episode, streams=streams).failed == [check]


@pytest.mark.parametrize("rise", [0.003, 0.1])
def test_a_cube_that_flies_without_the_fingers_fails_carried(episode, rise):
    cube = episode.stream["ice_2"]
    first = int(np.argmax(cube[:, 3] > cube[0, 3] + rise))
    assert judged(episode, contacts=without(episode, "ice_2", first, 0.030)).failed == ["carried"]


def test_a_cube_held_by_one_finger_only_fails_carried(episode):
    cube = episode.stream["ice_2"]
    first = int(np.argmax(cube[:, 3] > cube[0, 3] + 0.1))
    contacts = list(episode.contacts)
    for i in range(first, first + int(round(0.030 / episode.dt))):
        contacts[i] = [c for c in contacts[i] if not any(x.startswith("gripper/left_") for x in c[:2])]
    assert judged(episode, contacts=contacts).failed == ["carried"]


def test_a_gripper_that_still_touches_a_cube_fails_let_go(episode):
    contacts = list(episode.contacts)
    at = -int(round(ice_judge.STILL_S / episode.dt)) - 1  # Exactly one second before the end.
    contacts[at] = [*contacts[at], ("gripper/left_pad1", "ice_3", np.zeros(3), np.zeros(3))]
    assert judged(episode, contacts=contacts).failed == ["let_go"]


@pytest.mark.parametrize("pair", [("gripper/left_pad1", "bin_floor"), ("gripper/left_pad1", "glass_wall3"),
                                  ("ice_2", "floor"), ("forearm", "ice_2"), ("forearm", "glass_wall3")])
def test_one_stray_contact_fails(episode, pair):
    contacts = list(episode.contacts)
    contacts[100] = [*contacts[100], (*pair, np.zeros(3), np.zeros(3))]
    assert judged(episode, contacts=contacts).failed == ["no_stray_contact"]


@pytest.mark.parametrize("column, value", [(2, 51.0), (4, 5.1), (6, 3.1)])
def test_a_load_past_the_grippers_rating_fails(episode, column, value):
    load = episode.load.copy()
    load[200, column] = -value
    assert judged(episode, load=load).failed == ["within_rating"]


@pytest.mark.parametrize("broken", [
    {"streams": None}, {"contacts": None}, {"load": None}, {"dt": None}, {"dt": True}, {"dt": 0.0},
    {"dt": float("nan")}, {"dt": "0.002"}, {"seconds": None}, {"seconds": float("inf")},
])
def test_a_malformed_input_is_inconclusive(episode, broken):
    given = {"streams": episode.stream, "contacts": episode.contacts, "load": episode.load, "geo": ice.geometry(),
             "dt": episode.dt, "seconds": ice.plan_seconds(), **broken}
    assert ice_judge.judge(**given).outcome == "INCONCLUSIVE"


@pytest.mark.parametrize("sample", [None, [("ice_0",)], [(3, "ice_0")]])
def test_a_broken_contact_sample_is_inconclusive(episode, sample):
    contacts = list(episode.contacts)
    contacts[300] = sample
    assert judged(episode, contacts=contacts).outcome == "INCONCLUSIVE"


def test_a_complex_or_missing_record_is_inconclusive(episode):
    assert judged(episode, load=episode.load + 0j).outcome == "INCONCLUSIVE"
    assert judged(episode, load=episode.load[:1]).outcome == "INCONCLUSIVE"
    assert judged(episode, streams={**episode.stream, "ice_0": episode.stream["ice_0"] + 0j}).outcome == "INCONCLUSIVE"
    assert judged(episode, streams={k: v for k, v in episode.stream.items() if k != "ice_1"}).outcome == "INCONCLUSIVE"


@pytest.mark.parametrize("how", ["cut short", "a stretch removed", "a fast clock"])
def test_a_record_that_is_not_the_whole_run_is_inconclusive(episode, how):
    n = len(episode.contacts)
    # The quiet end is repeated for a removed stretch, so the records keep their length and only their clock tells.
    keep = {"cut short": np.arange(n - 500), "a stretch removed": np.r_[0:5000, 5010:n, n - 10:n],
            "a fast clock": np.arange(n)}[how]

    def taken(a):
        out = a[keep].copy()
        out[:, 0] *= 0.9995 if how == "a fast clock" else 1.0
        return out

    v = judged(episode, streams={k: taken(a) for k, a in episode.stream.items()},
               contacts=[episode.contacts[i] for i in keep], load=taken(episode.load))
    assert v.outcome == "INCONCLUSIVE"
