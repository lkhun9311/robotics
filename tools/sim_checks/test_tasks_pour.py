# SPDX-License-Identifier: Apache-2.0
"""Pouring a drink: the judge on synthetic streams, the scene, the expert on its seeds and the negative controls."""
import ctypes
import gc
import multiprocessing
import os
import pathlib
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np
import pytest

from expected import HOME
from tasks import harness
from tasks import pour as P
from tasks import pour_judge as pj
from tasks.brew_judge import SAME

DT = 0.01
N = 1000  # 10 s
SPOT, PLACE = (0.3, 0.4), (0.55, 0.26)
GEO = pj.Geometry(P.VESSELS["pitcher"].body.hollow(), P.TUMBLER.hollow(), (*SPOT, 0.0), (*PLACE, 0.0), "floor", "floor",
                  100, 110,
                  ("ice_0", "ice_1", "ice_2"), P.ICE_HALF, 1.4)
HOLD_ROW, REST_ROW = N - 1 - round(pj.HOLD_S / DT), N - 1 - round(pj.REST_S / DT)  # The samples exactly then.
LATE, EARLY = (910, 940, 970), (810, 840, 870)  # Rows within the last second, and within the hold before it.
IDS = [f"seed{i}" for i in range(len(P.SEEDS))]


def _pose(t, pos):
    s = np.zeros((len(t), 8))
    s[:, 0], s[:, 1:4], s[:, 4] = t, pos, 1.0
    return s


def _tip(stream, rows, deg):
    a = np.radians(deg) / 2
    stream[rows, 4:8] = (np.cos(a), 0.0, np.sin(a), 0.0)


def _apart(count):
    """Small offsets, so that no two particles are in the same place."""
    return 1e-5 * np.arange(count)[:, None] * np.array([0.0, 1.0, 0.0])


def _good():
    """A run that passes: grasped at 1 s, over the glass from 3 s to 6 s, back on its spot at 7 s, let go at 7.5 s."""
    t = np.arange(N) * DT
    vessel, glass = _pose(t, (*SPOT, 0.0)), _pose(t, (*PLACE, 0.0))
    vessel[150:300, 1:4] = (0.35, 0.37, 0.10)
    vessel[300:600, 1:4] = (0.49, 0.26, 0.18)
    vessel[400:500, 3] = 0.22  # On its side it is higher, so that its lip clears the rim.
    vessel[600:700, 1:4] = (0.35, 0.37, 0.10)
    _tip(vessel, slice(400, 500), 110.0)
    ice = {f"ice_{k}": _pose(t, (*PLACE, 0.03 + 0.03 * k)) for k in range(3)}
    liquid = np.repeat(vessel[:, None, 1:4] + np.array([0, 0, 0.02]), 110, axis=1)
    liquid[420:] = (*PLACE, 0.05)
    liquid[:, 100:] = (*PLACE, 0.04)  # An earlier drink.
    liquid += _apart(110)
    contacts = [[("floor", "glass_base"), ("glass_wall3", "ice_0"), ("liquid_001", "glass_wall2")] for _ in t]
    for i in range(100, 750):
        contacts[i] += [("vessel_wall1", "gripper/left_pad1"), ("gripper/right_pad2", "vessel_wall9")]
    load = np.zeros((N, 7))
    load[:, 0] = t
    load[100:750, 1] = 2.0
    pinch = _pose(t, (0.2, 0.3, 0.05))
    pinch[100:750, 1:4] = vessel[100:750, 1:4]
    pinch[400:500, 1:4] += 0.05 * np.array([np.sin(np.radians(110.0)), 0.0, np.cos(np.radians(110.0))])
    return dict(vessel=vessel, glass=glass, ice=ice, liquid=liquid, liquid_t=t.copy(), contacts=contacts, load=load,
                pinch=pinch, arm=[[] for _ in t], glass_contacts=[[] for _ in t])


def _judge(run):
    return pj.judge(**{"geo": GEO, "dt": DT, "seconds": (N - 1) * DT, **run})


def test_a_good_run_passes():
    v = _judge(_good())
    assert v.verdict == "PASS", v
    assert v.detail["in_glass"] == v.detail["left_vessel"] == 100


def _starts_tilted(r):
    _tip(r["vessel"], slice(0, 101), 5.0)


def _carried_tilted(r):
    _tip(r["vessel"], slice(200, 250), 20.0)


def _lost_on_the_way(r):
    r["liquid"][200:, 0] = (0.35, 0.37, 0.002)


def _shift(r, rows, by):
    """Moves the vessel and the hand on it together."""
    for name in ("vessel", "pinch"):
        r[name][rows, 1:4] += by


def _tipped_beside_the_glass(r):
    # On its side the mouth is narrow from above and ends short of the opening; a full circle there would reach it.
    _shift(r, slice(400, 500), (0.032, 0.0, 0.0))


def _tips_high_above_the_glass(r):
    # A metre up, seen from above, it is over the glass all the same.
    _shift(r, slice(300, 600), (0.0, 0.0, 1.0))
    r["liquid"][300:420, :100] += (0.0, 0.0, 1.0)


def _pushed_by_nothing(r):
    # It slides 10 mm on the counter and back before the hand comes.
    r["vessel"][40:60, 1] += 0.010


def _spins_by_itself(r):
    r["vessel"][40:60, 4:8] = (np.cos(0.05), 0.0, 0.0, np.sin(0.05))


def _mouth_below_the_rim(r):
    # The middle of the mouth is above the rim and its lip is not.
    _shift(r, slice(400, 500), (0.0, 0.0, P.TUMBLER.height + 0.045 - 0.22))


def _let_slip(finger):
    def change(r):
        for i in range(300, 303):
            r["contacts"][i] = [p for p in r["contacts"][i] if not any(x.startswith(finger) for x in p)]
    return change


def _juggled(r):
    # No single lapse is longer than 20 ms, and together they are 50 ms.
    for i in range(300, 350, 10):
        r["contacts"][i] = r["contacts"][i][:3]


def _leaves_as_the_vessel_arrives(r):
    # The vessel is over the glass from the sample at 3 s, and the particle left it in the step that ends there.
    r["liquid"][300:, 0] = (0.55, 0.26, 0.05)


def _glass_spins_and_stays(r):
    a = np.radians(5.0) / 2
    r["glass"][300:, 4:8] = (np.cos(a), 0.0, 0.0, np.sin(a))


def _some_sink_into_the_floor(r):
    r["liquid"][600:, :3, 2] = P.TUMBLER.floor - 0.0005


def _three_stay_in_the_air(r):
    r["liquid"][420:, :3] = (0.55, 0.26, 0.30) + _apart(3)


def _keep_in_the_vessel(r, count):
    """Leaves the first particles just above the vessel's floor all the time, tipped with it."""
    up = np.tile([0.0, 0.0, 1.0], (N, 1))
    up[400:500] = (np.sin(np.radians(110.0)), 0.0, np.cos(np.radians(110.0)))
    r["liquid"][:, :count] = (r["vessel"][:, 1:4] + 0.005 * up)[:, None] + _apart(count)


def _some_left_behind(r):
    _keep_in_the_vessel(r, 6)


def _stream_misses(r):
    r["liquid"][420:, :6] = (0.65, 0.26, 0.005) + _apart(6)


def _three_splash_out(r):
    r["liquid"][420:, :3] = (0.65, 0.26, 0.005) + _apart(3)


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


def _glass_on_the_guard(r):
    r["glass_contacts"][450].append(("glass_wall1", "cafe_guard_l"))


def _some_fall_back_into_the_vessel(r):
    # Ninety-five reach the glass, and five go up out of the vessel over the glass and come down in it again.
    _keep_in_the_vessel(r, 5)
    r["liquid"][430:435, :5] = (0.585, 0.26, 0.155) + _apart(5)


def _six_fall_back_into_the_vessel(r):
    _keep_in_the_vessel(r, 6)
    r["liquid"][430:435, :6] = (0.585, 0.26, 0.155) + _apart(6)


def _poured_jumps_out(r):
    r["liquid"][460, 7, 2] = P.TUMBLER.height + 0.005


def _hand_turns_in_place(r):
    _tip(r["pinch"], slice(900, None), 2.0)


def _floats_beside_its_spot(r):
    # It hangs level with the counter, 50 mm beside its spot, and for 50 ms only one finger is on it.
    for name in ("vessel", "pinch"):
        r[name][230:240, 1:4] = (SPOT[0] + 0.05, SPOT[1], 0.0)
    r["liquid"][230:240, :100] = np.array([SPOT[0] + 0.05, SPOT[1], 0.02]) + _apart(100)
    for i in range(232, 237):
        r["contacts"][i] = r["contacts"][i][:3] + [("vessel_wall1", "gripper/left_pad1")]


def _falls_below_its_stand(r):
    # It is straight below its spot, and for 50 ms only one finger is on it.
    for name in ("vessel", "pinch"):
        r[name][230:240, 1:4] = (*SPOT, -0.03)
    r["liquid"][230:240, :100] = np.array([*SPOT, -0.01]) + _apart(100)
    for i in range(232, 237):
        r["contacts"][i] = r["contacts"][i][:3] + [("vessel_wall1", "gripper/left_pad1")]


def _shoved_as_the_hand_leaves(r):
    # The jump is in the step between the last sample with the hand on the vessel and the first without.
    r["vessel"][750:, 1] += 0.004


def _arm_on_glass(r):
    r["contacts"][450].append(("glass_wall1", ""))


def _wrist_on_the_counter(r):
    r["arm"][100].append(("floor", ""))


def _still_held(r):
    r["contacts"][-1].append(("gripper/right_pad1", "vessel_wall1"))


def _held_as_the_hold_starts(r):
    # Another part of the hand on another part of the vessel, named the other way round.
    r["contacts"][HOLD_ROW].append(("gripper/base_geom3", "vessel_base"))


def _still_held_at(r, row):
    r["contacts"][row].append(("gripper/base_geom3", "vessel_base"))


def _turned_until(r, row):
    _turn_about(2, row, r["ice"]["ice_1"])


def _turn_about(axis, row, stream):
    """Turns stream about axis from 7 s, when the vessel is back, up to and including row.

    The 1.9 degrees are over what a body at rest may turn and under what the glass may turn in all.
    """
    a = np.radians(1.9) / 2
    stream[700:row + 1, 4:8] = (np.cos(a), *(np.sin(a) * np.eye(3)[axis]))


def _yaws(name):
    def change(r):
        _turn_about(2, REST_ROW, r["ice"][name] if name in r["ice"] else r[name])
    change.__name__ = f"{name}_turns_in_the_last_second"
    return change


def _ice_slides_at_the_end(r):
    r["ice"]["ice_1"][:REST_ROW + 1, 1] += 0.002


def _swings(name, axis, size, rows):
    """Moves a body by size to one side and then to the other, from a middle at which the interval starts."""
    def change(r):
        stream = r["ice"][name] if name in r["ice"] else r[name]
        stream[rows[0]:rows[1], 1 + axis] += size
        stream[rows[1]:rows[2], 1 + axis] -= size
    change.__name__ = f"{name}_swings_from_side_to_side"
    return change


def _twists(name, deg, rows):
    """Turns a body by deg about the vertical one way and then the other."""
    def change(r):
        stream = r["ice"][name] if name in r["ice"] else r[name]
        for first, last, a in ((rows[0], rows[1], np.radians(deg) / 2), (rows[1], rows[2], -np.radians(deg) / 2)):
            stream[first:last, 4:8] = (np.cos(a), 0.0, 0.0, np.sin(a))
    change.__name__ = f"{name}_twists_both_ways"
    return change


def _corner_above_the_rim(r):
    # The middle is 10 mm below the rim and the upper face 6 mm above it.
    r["ice"]["ice_2"][450:460, 3] = P.TUMBLER.height - 0.010


def _hand_too_near(r):
    r["pinch"][750:, 1:4] = (SPOT[0] - 0.05, SPOT[1], 0.05)


def _hand_still_moving(r):
    r["pinch"][900:, 3] += 0.01


def _pushes_too_hard(r):
    r["load"][450, 2] = 51.0


def _twists_too_hard(r):
    r["load"][450, 6] = 3.1


def test_a_clock_that_runs_slightly_fast_is_inconclusive():
    r = _good()
    for s in (r["vessel"], r["glass"], r["load"], r["pinch"], *r["ice"].values()):
        s[:, 0] *= 0.999
    r["liquid_t"] *= 0.999
    assert _judge(r).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("late", [-9e-6, 9e-6])
@pytest.mark.parametrize("which", ["last", "boundary"])
@pytest.mark.parametrize("row, change, check", [(HOLD_ROW, _still_held_at, "let_go"),
                                                (REST_ROW, _turned_until, "at_rest")], ids=["hold", "rest"])
def test_an_interval_starts_on_its_sample_however_the_times_jitter(row, change, check, which, late):
    for last, failed in ((row - 1, []), (row, [check])):
        r = _good()
        for s in (r["vessel"], r["glass"], r["load"], r["pinch"], *r["ice"].values()):
            s[-1 if which == "last" else row, 0] += late  # Within the clock's tolerance.
        r["liquid_t"][-1 if which == "last" else row] += late
        change(r, last)
        v = _judge(r)
        assert v.verdict != "INCONCLUSIVE" and v.failed == failed, v


def test_a_miss_under_the_raised_side_of_a_tilted_rim_is_a_spill():
    """The glass leans by 1.9 degrees, and three particles are for one sample beside it, 0.5 mm above its level rim."""
    def spilled(x):
        r = _good()
        _tip(r["glass"], slice(None), -1.9)
        r["liquid"][400, :3] = (x, PLACE[1], 0.1465) + _apart(3)
        return _judge(r).detail["spilled"]

    raised, lowered = PLACE[0] + 0.040, PLACE[0] - 0.050
    assert (spilled(raised), spilled(lowered)) == (3, 0)


@pytest.mark.parametrize("change, failed", [
    (_starts_tilted, {"started"}), (_carried_tilted, {"carried"}), (_lost_on_the_way, {"carried"}),
    (_tips_high_above_the_glass, {"carried"}), (_pushed_by_nothing, {"held"}), (_spins_by_itself, {"held"}),
    (_tipped_beside_the_glass, {"carried"}), (_mouth_below_the_rim, {"carried"}), (_let_slip("gripper/left"), {"held"}),
    (_let_slip("gripper/right"), {"held"}), (_juggled, {"held"}), (_leaves_as_the_vessel_arrives, {"carried"}),
    (_glass_spins_and_stays, {"glass_still"}), (_some_sink_into_the_floor, {"spill_within_limit", "contents_stayed"}),
    (_three_stay_in_the_air, {"spill_within_limit"}),
    (_some_left_behind, {"poured"}), (_stream_misses, {"poured", "aimed", "spill_within_limit"}),
    (_three_splash_out, {"spill_within_limit"}), (_glass_slides, {"glass_still"}), (_glass_tips, {"glass_still"}),
    (_ice_leaves, {"contents_stayed"}), (_earlier_drink_leaves, {"contents_stayed"}),
    (_put_down_elsewhere, {"returned"}), (_still_rocking, {"returned", "at_rest"}),
    (_gripper_on("glass_wall1"), {"only_the_vessel"}), (_gripper_on("ice_0"), {"only_the_vessel"}),
    (_gripper_on("liquid_001"), {"only_the_vessel"}), (_vessel_on_glass, {"only_the_vessel"}),
    (_glass_on_the_guard, {"only_the_vessel"}), (_six_fall_back_into_the_vessel, {"poured", "aimed"}),
    (_poured_jumps_out, {"contents_stayed"}), (_hand_turns_in_place, {"clear"}), (_floats_beside_its_spot, {"held"}),
    (_falls_below_its_stand, {"held"}), (_shoved_as_the_hand_leaves, {"held"}),
    (_arm_on_glass, {"only_the_vessel"}), (_wrist_on_the_counter, {"arm_free"}),
    (_still_held, {"let_go"}), (_held_as_the_hold_starts, {"let_go"}), (_yaws("vessel"), {"returned", "at_rest"}),
    (_yaws("glass"), {"at_rest"}), (_yaws("ice_0"), {"at_rest"}), (_ice_slides_at_the_end, {"at_rest"}),
    (_swings("vessel", 1, 0.0009, LATE), {"returned", "at_rest"}), (_swings("glass", 1, 0.0009, LATE), {"at_rest"}),
    (_swings("ice_1", 1, 0.0009, LATE), {"at_rest"}), (_twists("vessel", 0.8, LATE), {"returned", "at_rest"}),
    (_twists("glass", 0.8, LATE), {"at_rest"}), (_twists("ice_1", 0.8, LATE), {"at_rest"}),
    (_swings("vessel", 1, 0.0009, EARLY), {"returned"}), (_swings("pinch", 2, 0.0015, EARLY), {"clear"}),
    (_swings("glass", 1, 0.0020, (200, 500, 700)), {"glass_still"}), (_twists("glass", 1.5, (200, 500, 700)),
                                                                     {"glass_still"}),
    (_corner_above_the_rim, {"contents_stayed"}), (_hand_too_near, {"clear"}),
    (_hand_still_moving, {"clear"}), (_pushes_too_hard, {"within_rating"}), (_twists_too_hard, {"within_rating"}),
], ids=lambda x: x.__name__.strip("_") if callable(x) else "")
def test_each_fault_fails_its_own_check(change, failed):
    run = _good()
    change(run)
    v = _judge(run)
    assert v.verdict == "FAIL" and set(v.failed) == failed, v


def test_liquid_that_falls_back_into_the_vessel_has_left_it():
    run = _good()
    _some_fall_back_into_the_vessel(run)
    v = _judge(run)
    assert v.detail["left_vessel"] == 100 and v.detail["in_glass"] == 95 and v.verdict == "PASS", v


def test_a_vessel_that_was_never_moved_fails():
    run = _good()
    run["vessel"] = _pose(run["vessel"][:, 0], (*SPOT, 0.0))
    run["liquid"][:, :100] = (*SPOT, 0.02) + _apart(100)
    run["pinch"][100:750, 1:4] = (*SPOT, 0.0)
    assert {"carried", "poured", "aimed"} <= set(_judge(run).failed)


@pytest.mark.parametrize("key, value", [
    ("vessel", None), ("glass", np.zeros((N, 8))), ("ice", {}), ("liquid", np.full((N, 110, 3), np.nan)),
    ("contacts", [[("floor",)]] * N), ("load", np.zeros((N - 1, 7))), ("pinch", "text"), ("arm", None), ("ice", None),
    ("liquid", np.zeros((N, 109, 3))), ("liquid", np.zeros((N, 111, 3))),
    ("dt", None), ("dt", 0.0), ("dt", float("nan")), ("dt", "0.01"), ("dt", True), ("dt", 0.01 + 0j), ("dt", 10 ** 400),
    ("dt", 1e-320),
    ("seconds", None), ("seconds", float("inf")), ("seconds", "9.99"), ("seconds", True), ("seconds", 9.99 + 0j),
    ("seconds", 1e308), ("seconds", 1e-308)])
def test_a_malformed_stream_is_inconclusive(key, value):
    run = _good()
    run[key] = value
    assert _judge(run).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("key", ["vessel", "glass", "ice", "liquid", "liquid_t", "load", "pinch"])
@pytest.mark.parametrize("dtype", [complex, bool, str, object])
def test_a_record_of_anything_but_real_numbers_is_inconclusive(key, dtype):
    run = _good()
    if key == "ice":
        run["ice"]["ice_1"] = run["ice"]["ice_1"].astype(dtype)
    else:
        run[key] = run[key].astype(dtype)
    assert _judge(run).verdict == "INCONCLUSIVE"


def _cube_twice(r):
    r["ice"]["ice_1"] = r["ice"]["ice_0"].copy()


def _particle_twice(r):
    r["liquid"][:, 5] = r["liquid"][:, 6]


def _particle_twice_for_one_sample(r):
    # Both are in the vessel then, so nothing else looks wrong.
    r["liquid"][250, 5] = r["liquid"][250, 6]


def _no_load_for_one_sample(r):
    r["load"][450, 1:] = 0.0


def _hand_elsewhere_for_one_sample(r):
    r["pinch"][250, 1:4] = (0.2, 0.3, 0.05)


def _hand_beside_the_vessel_on_the_counter(r):
    # Both fingers have closed on the vessel, which still stands on the counter.
    r["pinch"][125, 1] += 0.100


def _hand_far_along_the_axis(r):
    r["pinch"][250, 3] += 1.0


def _hand_just_above_the_rim(r):
    r["pinch"][250, 3] = r["vessel"][250, 3] + GEO.vessel.rim + 0.012


def _finger_touches_from_afar(r):
    r["contacts"][50].append(("gripper/left_pad1", "vessel_wall1"))
    r["pinch"][50, 1:4] = (-0.2, 0.3, 0.05)


def _load_without_a_contact(r):
    r["load"][850, 3] = 20.0


def _load_in_the_first_sample(r):
    r["load"][0, 1] = 20.0


def _cube_twice_for_one_sample(r):
    r["ice"]["ice_1"][250] = r["ice"]["ice_0"][250]


def _hand_recorded_elsewhere(r):
    r["pinch"][:, 1:4] = (0.2, 0.3, 0.05)


def _no_load(r):
    r["load"][:, 1:] = 0.0


def _load_in_the_wrong_unit(r):
    r["load"][:, 1:] *= 1e-3


@pytest.mark.parametrize("change", [_cube_twice, _particle_twice, _hand_recorded_elsewhere, _no_load,
                                    _particle_twice_for_one_sample, _no_load_for_one_sample,
                                    _hand_elsewhere_for_one_sample, _cube_twice_for_one_sample,
                                    _hand_beside_the_vessel_on_the_counter, _hand_far_along_the_axis,
                                    _hand_just_above_the_rim, _finger_touches_from_afar, _load_without_a_contact,
                                    _load_in_the_first_sample, _load_in_the_wrong_unit],
                         ids=lambda x: x.__name__.strip("_"))
def test_records_that_contradict_each_other_are_inconclusive(change):
    run = _good()
    change(run)
    assert _judge(run).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("body", [P.TUMBLER, *(v.body for v in P.VESSELS.values())], ids=["glass", *P.VESSELS])
@pytest.mark.parametrize("liquid", P.VESSELS)
def test_no_particle_falls_through_a_floor(body, liquid):
    # Forty particles fall into the empty container from 25 mm above its rim, as high as the stream starts.
    # None may sink its middle into the floor at any step, nor be outside the walls at the end.
    import mujoco

    v = P.VESSELS[liquid]
    spec = P._settle_scene()
    P._add_container(spec.worldbody.add_body(name="container"), body, "glass_", P.STEEL)
    hollow, r = body.hollow(), P.particle_radius(v)
    count = 40
    P._add_liquid(spec.worldbody, "liquid_", v, P._stack((0, 0), body.height + 0.025, 0.015, r, count))
    model = spec.compile()
    data = mujoco.MjData(model)
    lowest = np.inf
    for _ in range(1000):
        mujoco.mj_step(model, data)
        lowest = min(lowest, P._points(model, data.qpos, "liquid_", count)[:, 2].min())
    points = P._points(model, data.qpos, "liquid_", count)
    assert lowest > hollow.floor, lowest
    assert np.hypot(points[:, 0], points[:, 1]).max() < max(hollow.r_floor, hollow.r_rim)


def _discs(tilt, toward, at):
    """The arguments of _overlap for the pitcher's mouth tipped by tilt toward an angle, at (x, y) from the glass."""
    mats = np.array([P._tilt(toward, tilt)])
    return (np.array([[*at, 0.0]]), mats, GEO.vessel.r_rim, np.zeros((1, 3)), np.eye(3)[None], GEO.glass.r_rim)


@pytest.mark.parametrize("toward", np.radians([0.0, 0.25, 30.25, 89.9]))
def test_openings_a_hair_apart_do_not_overlap(toward):
    # On its side the mouth is a line across its tilt, here 0.05 mm outside the glass's opening.
    away = GEO.glass.r_rim + 0.00005
    assert not pj._overlap(*_discs(np.pi / 2, toward, away * P._unit(toward)[:2]))[0]
    assert pj._overlap(*_discs(np.pi / 2, toward, (away - 0.001) * P._unit(toward)[:2]))[0]


def test_the_overlap_is_only_ever_wrong_on_the_strict_side():
    rng = np.random.default_rng(0)
    a = np.linspace(0.0, np.pi, 20000)
    ways = np.stack([np.cos(a), np.sin(a)])
    seen = set()
    for _ in range(400):
        args = _discs(rng.uniform(0, np.pi), rng.uniform(0, 2 * np.pi), rng.uniform(-0.05, 0.05, 2))
        reach = args[2] * np.hypot(args[1][0, :2, 0] @ ways, args[1][0, :2, 1] @ ways) + args[5]
        apart = (np.abs(args[0][0, :2] @ ways) - reach).max()
        found = bool(pj._overlap(*args)[0])
        assert not (found and apart >= 0.0) and (found or apart > -0.0012), apart
        seen.add(found)
    assert seen == {True, False}


def test_no_two_poses_are_farther_apart_than_the_spread():
    rng = np.random.default_rng(1)
    for size in (0.01, 0.5, 2.0):
        stream = np.array([[0.0, *rng.normal(size=3), *P.el.quat_of(P._rotvec(size * rng.normal(size=3)))]
                           for _ in range(40)])
        moved, turned = pj._moved(stream)
        mats = pj._mats(stream[:, 4:8])
        for i in range(40):
            trace = np.einsum("jk,njk->n", mats[i], mats)
            assert np.arccos(np.clip((trace - 1) / 2, -1, 1)).max() <= turned + 1e-6
            assert np.linalg.norm(stream[:, 1:4] - stream[i, 1:4], axis=1).max() <= moved + 3 * SAME


@pytest.mark.parametrize("share, failed", [(0.99, []), (1.01, ["clear", "at_rest"])])
def test_a_circle_is_as_wide_as_its_diameter(share, failed):
    """Through the hold the hand and the glass go round in circles that are share of what they may move and turn.

    The box around such a circle has a diagonal 1.41 times as long, which is over every limit in both cases.
    """
    r = _good()
    rows = slice(HOLD_ROW, None)
    a = np.linspace(0.0, 2 * np.pi, N - HOLD_ROW)
    around = np.stack([np.cos(a), np.sin(a), 0 * a], 1)
    for stream, move, turn in ((r["pinch"], pj.PINCH_DRIFT, pj.PINCH_TURN), (r["glass"], pj.REST_MOVE, pj.REST_TURN)):
        stream[rows, 1:4] += share * move / 2 * around
        stream[rows, 4:8] = [P.el.quat_of(P._rotvec(share * turn / 2 * v)) for v in around]
    v = _judge(r)
    assert v.failed == failed, v


def test_a_mouth_below_the_high_side_of_a_tilted_glass_is_not_over_it():
    run = _good()
    _tip(run["glass"], slice(None), 1.9)
    # The lip is 0.6 mm above the middle of the rim, whose high side is 1.2 mm above it.
    lip = 0.09 * np.cos(np.radians(110.0)) - GEO.vessel.r_rim * np.sin(np.radians(110.0))
    height = P.TUMBLER.height * np.cos(np.radians(1.9)) + 0.0006 - lip
    _shift(run, slice(400, 500), (0.0, 0.0, height - 0.22))
    assert "carried" in _judge(run).failed


def test_a_cube_under_another_name_is_inconclusive():
    run = _good()
    run["ice"]["cube_1"] = run["ice"].pop("ice_1")
    assert _judge(run).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("end", [N - 1, N - 100])
def test_every_record_cut_before_the_planned_end_is_inconclusive(end):
    run = {k: {n: s[:end] for n, s in v.items()} if k == "ice" else v[:end] for k, v in _good().items()}
    assert _judge(run).verdict == "INCONCLUSIVE"


def test_a_tipped_mouth_still_reaches_as_far_across_its_tilt():
    # Tipped about y the mouth keeps its full width along y, so 60 mm off that way the openings still overlap.
    run = _good()
    _shift(run, slice(400, 500), (PLACE[0] - 0.49 - 0.09 * np.sin(np.radians(110.0)), 0.060, 0.0))
    assert _judge(run).verdict == "PASS"


def _on_a_board():
    """The good run with everything 16 mm higher, the vessel on a grate and the glass on a board."""
    run = _good()
    for stream in (run["vessel"], run["glass"], run["pinch"], *run["ice"].values()):
        stream[:, 3] += 0.016
    run["liquid"][..., 2] += 0.016
    run["contacts"] = [[("cafe_board" if a == "floor" else a, b) for a, b in pairs] + [("vessel_base", "cafe_grate")]
                       for pairs in run["contacts"]]
    return run, replace(GEO, spot=(*SPOT, 0.016), place=(*PLACE, 0.016), spot_on="cafe_grate", glass_on="cafe_board")


def test_the_vessel_and_the_glass_may_stand_on_something():
    run, geo = _on_a_board()
    v = _judge({**run, "geo": geo})
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("change, failed", [
    (dict(spot=(*SPOT, 0.0)), {"started", "returned"}), (dict(place=(*PLACE, 0.0)), {"started", "glass_still"}),
    (dict(spot_on="floor"), {"only_the_vessel"}), (dict(glass_on="floor"), {"only_the_vessel"})], ids=str)
def test_they_may_stand_on_nothing_else_and_at_no_other_height(change, failed):
    run, geo = _on_a_board()
    v = _judge({**run, "geo": replace(geo, **change)})
    assert v.verdict == "FAIL" and failed <= set(v.failed), v


def _with(samples, value):
    return samples[:500] + [value] + samples[501:]


@pytest.mark.parametrize("key", ["contacts", "glass_contacts", "arm"])
@pytest.mark.parametrize("sample", [None, 3, "floor", {"floor": "glass_base"}, [None], [("floor",)], ["ab"], [(1, 2)]],
                         ids=str)
def test_a_broken_contact_sample_is_inconclusive(key, sample):
    run = _good()
    run[key] = _with(run[key], sample)
    assert _judge(run).verdict == "INCONCLUSIVE"


STREAMS = ("vessel", "glass", "ice", "liquid", "liquid_t", "contacts", "glass_contacts", "load", "pinch", "arm")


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
def test_the_four_cubes_settle_below_the_rim(seed, with_water):
    ice, _ = P.settled_glass(seed.ice, with_water)
    assert len(ice) == P.ICE_COUNT == 4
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


def test_the_cups_drink_poured_earlier_is_part_of_the_record():
    assert P.geometry("cup").particles == P.geometry("cup").planned + P.VESSELS["pitcher"].particles
    assert P.geometry("pitcher").particles == P.geometry("pitcher").planned


def test_the_first_sample_sees_the_arm_where_it_starts(monkeypatch):
    # The upper arm leans forward and down into the counter.
    monkeypatch.setattr(P, "start_q", lambda vessel, seed: np.array([0.0, 0.5, 0.0, 0.0, 0.0, 0.0]))
    monkeypatch.setattr(P, "Expert", lambda *_: _Nothing())
    _, result = P.run("pitcher", seconds=0.01)
    assert len(result.arm) == 1 and any("floor" in pair for pair in result.arm[0])


def test_the_judge_sees_the_arm_touch_the_guard(monkeypatch):
    # The arm lies level across the counter and into the guard, which is higher than the shoulder.
    monkeypatch.setattr(P, "start_q", lambda vessel, seed: np.array([np.radians(90.0), 0.0, 0.0, 0.0, 0.0, 0.0]))
    monkeypatch.setattr(P, "Expert", lambda *_: _Nothing())
    _, result = P.run("pitcher", P.CAFE["pitcher"], seconds=0.01)
    assert ("forearm_link", "cafe_guard_l") in result.arm[0], result.arm


def test_the_judge_sees_the_glass_touch_the_bin(monkeypatch):
    # The glass stands on the counter with its side in the ice bin.
    monkeypatch.setattr(P, "start_q", lambda vessel, seed: np.array([0.0, -1.5, 0.0, 0.0, 0.0, 0.0]))
    monkeypatch.setattr(P, "Expert", lambda *_: _Nothing())
    at = np.array(P.BIN_AT) * (1 - (P.BIN_HALF[1] + 0.030) / np.linalg.norm(P.BIN_AT))
    seed = replace(P.CAFE["pitcher"], glass=tuple(at), glass_z=0.0, glass_on="floor")
    _, result = P.run("pitcher", seed, seconds=0.01)
    names = {name for pair in result.glass_contacts[0] for name in pair}
    assert "cafe_bin" in names and all(name == "cafe_bin" or name.startswith("glass_") for name in names), names
    run = _good()
    run["glass_contacts"][0] = result.glass_contacts[0]
    assert _judge(run).failed == ["only_the_vessel"]


def test_the_judge_sees_the_arm_touch_itself(monkeypatch):
    # The elbow is folded so far that the wrist is in the upper arm, which is not its neighbour.
    monkeypatch.setattr(P, "start_q", lambda vessel, seed: np.array([np.pi / 2, -1.57, 2.8, 0.0, 0.0, 0.0]))
    monkeypatch.setattr(P, "Expert", lambda *_: _Nothing())
    _, result = P.run("pitcher", seconds=0.01)
    assert ("upper_arm_link", "wrist_2_link") in result.arm[0], result.arm
    run = _good()
    run["arm"][100] = result.arm[0]
    assert _judge(run).failed == ["arm_free"]


@pytest.mark.parametrize("q", [HOME, [0.0, -1.5, 0.0, 0.0, 0.0, 0.0]], ids=["home", "upright"])
def test_an_arm_that_touches_nothing_has_no_contacts(monkeypatch, q):
    monkeypatch.setattr(P, "start_q", lambda vessel, seed: np.array(q))
    monkeypatch.setattr(P, "Expert", lambda *_: _Nothing())
    _, result = P.run("pitcher", seconds=0.01)
    assert result.arm == [[]] and result.glass_contacts == [[]]


@pytest.mark.parametrize("vessel", P.VESSELS)
def test_the_renderer_gets_every_pose_from_the_start_on(monkeypatch, vessel):
    monkeypatch.setattr(P, "start_q", lambda vessel, seed: np.array([0.0, -1.5, 0.0, 0.0, 0.0, 0.0]))
    monkeypatch.setattr(P, "Expert", lambda *_: _Nothing())
    seen, seed = [], P.CAFE[vessel]
    model, result = P.run(vessel, seed, seconds=0.01, observe=lambda t, qpos, ctrl: seen.append((t, qpos, ctrl)))
    assert seen[0][0] == 0.0 and seen[0][2][1] == -1.5
    bodies, liquids = P.frame(model, vessel, seen[0][1])
    assert bodies["vessel"][:3] == pytest.approx(P.spot_of(seed))
    assert bodies["glass"][:3] == pytest.approx(P.place_of(seed))
    assert set(bodies) == {"vessel", "glass", *P.ice_names()}
    assert np.concatenate(list(liquids.values())) == pytest.approx(result.liquid[0], abs=1e-6)
    for name in bodies:
        assert bodies[name][:3] == pytest.approx(model.body(name).pos), name


class _Nothing:
    """A controller that ends the run at once."""

    def reset(self, snap):
        pass

    def act(self, snap):
        return None


# -- whole episodes, run side by side in worker processes, because each takes about a minute on one core
EXPERT = [(vessel, seed, P.Variant()) for vessel in P.VESSELS for seed in (*P.SEEDS, P.CAFE[vessel])]
CONTROLS = [(P.CONTROL_VESSEL.get(name, "pitcher"), P.SEEDS[0], variant) for name, (variant, _) in P.CONTROLS.items()]
EPISODE_BYTES = 1.3e9  # What one worker takes at most, measured.


def _workers(cores, meminfo=pathlib.Path("/proc/meminfo"), cgroup=pathlib.Path("/sys/fs/cgroup")):
    """As many as the cores and the free memory of the machine and of the container allow, at least one."""
    meminfo = dict(line.split(":") for line in meminfo.read_text().splitlines())
    free = 1024 * int(meminfo["MemAvailable"].split()[0])
    limit, used = cgroup / "memory.max", cgroup / "memory.current"
    if limit.exists() and limit.read_text().strip() != "max":
        free = min(free, int(limit.read_text()) - int(used.read_text()))
    return max(1, min(4, cores, int(free / EPISODE_BYTES)))


@pytest.mark.parametrize("limit, used, workers", [
    ("max", 9e9, 4), (8e9, 0.0, 4), (3.2e9, 0.5e9, 2), (3.2e9, 1.0e9, 1), (3.2e9, 3.1e9, 1), (3.2e9, 3.3e9, 1)])
def test_the_workers_fit_in_the_memory_that_is_left(tmp_path, limit, used, workers):
    (tmp_path / "meminfo").write_text("MemTotal: 64000000 kB\nMemAvailable: 32000000 kB\n")
    (tmp_path / "memory.max").write_text(f"{limit if limit == 'max' else int(limit)}\n")
    (tmp_path / "memory.current").write_text(f"{int(used)}\n")
    assert _workers(8, tmp_path / "meminfo", tmp_path) == workers


def test_the_workers_fit_in_the_machine_without_a_container(tmp_path):
    (tmp_path / "meminfo").write_text("MemAvailable: 3000000 kB\n")
    assert _workers(8, tmp_path / "meminfo", tmp_path) == 2 and _workers(1, tmp_path / "meminfo", tmp_path) == 1


def _give_memory_back():
    """Returns what the tests before the episodes used to the system, which would else be missing for the workers."""
    P.settled_glass.cache_clear()
    gc.collect()
    trim = getattr(ctypes.CDLL(None), "malloc_trim", None)
    if trim is not None:
        trim(0)


@pytest.fixture(scope="module")
def episodes(request):
    """Starts every episode the selected tests ask for; episodes(job) waits for its outcome."""
    jobs = [i.callspec.params["job"] for i in request.session.items
            if i.module is request.module and "job" in getattr(getattr(i, "callspec", None), "params", {})]
    spawn = multiprocessing.get_context("spawn")
    _give_memory_back()
    with ProcessPoolExecutor(_workers(len(os.sched_getaffinity(0))), mp_context=spawn, max_tasks_per_child=1) as pool:
        futures = {job: pool.submit(P.outcome, *job) for job in jobs}
        yield lambda job: futures[job].result()
        pool.shutdown(cancel_futures=True)


@pytest.mark.parametrize("job", EXPERT, ids=[f"{v}-{i}" for v in P.VESSELS for i in (*IDS, "cafe")])
def test_the_expert_pours_the_drink(episodes, job):
    error, clean, v = episodes(job)
    assert error is None and clean
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name, job", zip(P.CONTROLS, CONTROLS), ids=P.CONTROLS)
def test_the_judge_rejects_each_negative_control(episodes, name, job):
    error, clean, v = episodes(job)
    assert error is None and clean
    assert v.verdict == "FAIL" and P.CONTROLS[name][1] <= set(v.failed), v


@pytest.mark.parametrize("error, audit", [("controller raised", harness.Audit()),
                                          (None, harness.Audit(state_writes=1))], ids=["error", "tampered"])
def test_a_run_with_an_error_or_a_dirty_audit_never_passes(monkeypatch, error, audit):
    monkeypatch.setattr(pj, "judge", lambda *_: pj.Verdict("PASS"))
    episode = harness.Episode({P.VESSEL: None}, None, [], audit, error, 0.002)
    v = P.verdict("pitcher", P.SEEDS[0], P.Run(episode, None, {}, None, None, [], []))
    assert v.verdict == "FAIL" and v.failed == ["integrity"], v
