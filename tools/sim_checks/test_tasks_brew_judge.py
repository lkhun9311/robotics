# SPDX-License-Identifier: Apache-2.0
"""The press-brew judge on synthetic recordings, without a simulation."""
import dataclasses

import numpy as np
import pytest

from tasks import brew_judge as bj

DT = 0.01
GEO = bj.Geometry(cup=(0.0, 0.6, 0.145), cup_floor=0.006, cup_rim=0.058, cup_r_floor=0.020, cup_r_rim=0.028,
                  cup_prefix="cup_", tray_geom="drip_tray", shot_prefix="shot_", store_z=0.31,
                  spout_z=0.235, button_geom="button_cap", switch_at=0.0012, valve_open=0.0165,
                  valve_closed=0.0025, dose_s=4.0, shots=20, shot_r=0.002, spout=(0.0, 0.6), bore=0.007,
                  button=(0.13, 0.65, 0.40), button_axis=(0.0, 1.0, 0.0), button_travel=0.0018, valve_travel=0.019)
N = 1000  # 10 s
TIP, WRIST = "gripper/left_pad1", "wrist_3_link"
STANDS = ("drip_tray", "cup_base", None, None)  # The cup on the tray.


_T = np.arange(N) * DT


def _about_x(deg):
    a = np.radians(deg) / 2
    return np.cos(a), np.sin(a), 0.0, 0.0


def _fall(t, start, top, bottom):
    """The height of a sphere let go at start."""
    return np.maximum(top - 4.905 * np.clip(t - start, 0.0, None) ** 2, bottom)


def _good():
    """A run that passes: touched at 1.90 s, past the switch at 2.00 s, let go at 2.50 s, the valve open 2.04-6.04 s.

    The spheres leave the store together at 4.00 s.
    """
    t = np.arange(N) * DT
    pose = np.zeros((N, 8))
    pose[:, 0], pose[:, 4] = t, 1.0
    cup, pinch = pose.copy(), pose.copy()
    cup[:, 1:4] = GEO.cup
    pinch[:, 1:4] = (0.13, 0.45, 0.4)
    pinch[150:280, 2] = 0.633
    pinch[:, 4:8] = _about_x(-90.0)  # Its z axis points along the button's.
    button = np.stack([t, np.interp(t, [1.895, 2.0, 2.5, 2.52], [0.0, 0.0013, 0.0014, 0.0])], 1)
    valve = np.stack([t, np.interp(t, [2.0, 2.04, 6.04, 6.08], [0.0, 0.019, 0.019, 0.0])], 1)
    load = np.zeros((N, 7))
    load[:, 0] = t
    load[191:252, 3] = 4.7  # Each row is the load of the step that ends there.
    shots = np.zeros((N, 20, 3))
    for k in range(20):
        shots[:, k, 0], shots[:, k, 1] = 0.0045 * (k % 3 - 1), 0.6 + 0.0045 * (k // 3 % 3 - 1)
        shots[:, k, 2] = _fall(t, 4.0, 0.31, 0.155) + 0.0045 * (k // 9)
    contacts, touches = [[STANDS] for _ in range(N)], [[] for _ in range(N)]
    run = dict(cup=cup, shots=shots, button=button, valve=valve, pinch=pinch, load=load, contacts=contacts,
               touches=touches, clearance=0.12)
    _touch(range(190, 251), "button_cap")(run)
    return run


def _touch(rows, *geoms):
    """Both contact records show the gripper on exactly these geoms."""
    def change(run):
        for i in rows:
            run["contacts"][i] = [STANDS, *((TIP, g, None, None) for g in geoms)]
            run["touches"][i] = [("gripper/left_pad", g) for g in geoms]
    return change


def _judge(run, geo=GEO, dt=DT, seconds=(N - 1) * DT):
    run = dict(run)
    if "joints" not in run:
        run["joints"] = {bj.BUTTON_JOINT: run.pop("button"), bj.VALVE_JOINT: run.pop("valve")}
    return bj.judge(**run, geo=geo, dt=dt, seconds=seconds)


def test_a_good_run_passes():
    v = _judge(_good())
    assert v.verdict == "PASS", v


def _turned(deg):
    a = np.radians(deg) / 2
    return np.cos(a), 0.0, 0.0, np.sin(a)


def _at(rows, column):
    return (*rows, column) if isinstance(rows, tuple) else (rows, column)


def _shift(key, rows, column, by):
    def change(run):
        run[key][_at(rows, column)] += by
    return change


def _put(key, rows, column, value):
    def change(run):
        run[key][_at(rows, column)] = value
    return change


def _each(key, rows, value):
    def change(run):
        for i in rows:
            run[key][i] = value
    return change


def _both(*changes):
    def change(run):
        for c in changes:
            c(run)
    return change


def _no_tray(run):
    """The record of the gripper's contacts stays, and the cup stands on nothing."""
    run["contacts"] = [[c for c in pairs if c is not STANDS] for pairs in run["contacts"]]


def _in_turn(run):
    """Two spheres take turns outside the cup through the hold, slowly enough to be no jump, so one is always out."""
    swing = 0.05 * np.clip(3 * np.sin(np.arange(N - 760) * DT * 2.6), -1.0, 1.0)
    run["shots"][760:, 0, 1] -= np.clip(swing, 0.0, None)
    run["shots"][760:, 1, 1] -= np.clip(-swing, 0.0, None)


def _out_and_back(run):
    """Two spheres leave the cup and come back before the hold."""
    run["shots"][500:700, 0:2, 1] -= 0.05 * np.sin(np.pi * np.arange(200) / 200)[:, None]


def _pour_to(bottom):
    """Two spheres come to lie with their centres at the height bottom."""
    def change(run):
        run["shots"][:, 0:2, 2] = _fall(np.arange(N) * DT, 4.0, 0.31, bottom)[:, None]
    return change


def _through_the_wall(run):
    """Two spheres fall past the cup once they are out of the spout, and slide in through its wall."""
    for k in (18, 19):
        # Over the rim to 60 mm beside the cup, down there, and back in at the floor, each slower than a fall.
        i, z = np.arange(N), run["shots"][:, k, 2].copy()
        run["shots"][:, k, 1] -= np.interp(i, [0, 414, 420, 440, 455], [0.0, 0.0, 0.06, 0.06, 0.0])
        run["shots"][:, k, 2] = np.where(i <= 413, z, np.interp(i, [413, 420, 435], [z[413], 0.219, 0.164]))


def _pour_at(start, k):
    """One sphere falls at another time than the rest, which alone is within what may spill."""
    def change(run):
        run["shots"][:, k, 2] = _fall(np.arange(N) * DT, start, 0.31, 0.155) + 0.0045 * (k // 9)
    return change


# name: (the change to a good run, exactly the stages that must fail)
BROKEN = {
    "cup_starts_out_of_place": (_shift("cup", slice(None), 1, 0.012), {"started"}),
    "cup_starts_above_the_tray": (_put("cup", 0, 3, 0.1475), {"started", "cup_still"}),
    "espresso_starts_in_the_cup": (_shift("shots", (slice(None), 0), 2, -0.15), {"started", "filled"}),
    "button_starts_pressed": (_put("button", 0, 1, 0.0005), {"started", "pressed"}),
    "button_starts_pressed_and_goes_on_past_the_switch": (_put("button", slice(0, 200), 1, 0.0005),
                                                          {"started", "pressed"}),
    "valve_starts_open": (_put("valve", 0, 1, 0.005), {"started", "opened"}),
    "robot_starts_on_the_button": (_touch([0], "button_cap"), {"started", "pressed", "returned"}),
    "button_goes_in_alone": (_both(_touch(range(190, 200)), _put("load", slice(191, 201), 3, 0.0)), {"pressed"}),
    "button_passes_the_switch_untouched": (_both(_touch([200]), _put("load", 201, 3, 0.0)),
                                           {"pressed", "returned"}),
    "button_moved_alone_before_the_press": (_put("button", slice(100, 110), 1, 0.001), {"pressed"}),
    "button_stirs_before_any_touch": (_put("button", 100, 1, 0.0001), {"pressed"}),
    "button_jumps_out_past_its_stop_as_it_is_touched": (_put("button", 191, 1, -0.0003), {"pressed"}),
    "two_presses": (_put("button", slice(220, 225), 1, 0.0), {"pressed"}),
    "no_push_until_past_the_switch": (_put("load", slice(191, 202), 3, 2.9), {"pressed"}),
    "pressed_askew": (_put("pinch", slice(150, 280), slice(4, 8), _about_x(-86.0)), {"pressed"}),
    "gripper_recorded_elsewhere": (_shift("pinch", slice(150, 280), 1, 0.03), {"pressed"}),
    "button_never_reaches_the_switch": (lambda run: run["button"].__setitem__((slice(None), 1),
                                                                            0.5 * run["button"][:, 1]),
                                        {"pressed", "force", "returned", "opened"}),
    "push_too_weak": (_put("load", slice(191, 252), 3, 2.9), {"pressed", "force"}),
    "push_too_strong": (_put("load", 210, 3, 10.1), {"force"}),
    "push_too_strong_sideways": (_put("load", 210, 1, -9.0), {"force"}),
    "hand_holds_the_button_in_without_a_push": (_put("load", slice(215, 252), 3, 0.0), {"force"}),
    "twist_over_the_rating": (_put("load", 210, 6, 3.1), {"force"}),
    "button_sticks": (_put("button", slice(250, 320), 1, 0.0005), {"returned"}),
    "button_moves_again_at_the_end": (_put("button", -1, 1, 0.0005), {"returned"}),
    "button_moves_in_again_before_the_deadline": (_put("button", slice(260, 270), 1, 0.0005), {"returned"}),
    "button_turns_back_on_its_way_out": (_put("button", slice(250, 254), 1, [0.0014, 0.0005, 0.0006, 0.0]),
                                         {"returned"}),
    "button_goes_out_and_in_again_while_touched": (_both(_put("button", slice(225, 240), 1, 0.0004),
                                                         _put("button", slice(240, 251), 1, 0.0010)), {"returned"}),
    "button_stays_in_alone": (_both(_touch(range(210, 240)), _put("load", slice(211, 241), 3, 0.0)), {"returned"}),
    "gripper_lets_go_after_the_button_is_back": (_both(_touch(range(251, 270), "button_cap"),
                                                       _put("load", slice(252, 271), 3, 1.0)), {"returned"}),
    "gripper_still_pushes_as_the_button_rests": (_both(_touch(range(251, 262), "button_cap"),
                                                       _put("load", slice(252, 263), 3, 1.0),
                                                       _put("button", 262, 1, -0.00003)), {"returned"}),
    "button_stirs_soon_after_it_rests": (_put("button", 260, 1, -0.00003), {"returned"}),
    "gripper_brushes_the_button_before_the_press": (_touch([170], "button_cap"), {"returned"}),
    "gripper_brushes_the_button_after_the_press": (_touch([275], "button_cap"), {"returned"}),
    "button_jumps_out_past_its_stop_after_settling": (_put("button", 260, 1, -0.0003), {"returned"}),
    "button_overshoots_its_stop": (_put("button", 253, 1, -0.00006), {"returned"}),
    "button_stirs_after_settling": (_put("button", 270, 1, -0.00003), {"returned"}),
    "button_stirs_at_the_end": (_put("button", -1, 1, 0.00003), {"returned"}),
    "button_hangs_a_little_short_of_its_stop": (_put("button", slice(252, None), 1, 0.0001), {"returned"}),
    "valve_moves_before_the_switch": (_put("valve", 198, 1, 0.004), {"opened"}),
    "valve_opens_late": (_both(_put("valve", slice(200, 240), 1, 0.0), _put("valve", slice(600, 630), 1, 0.019)),
                         {"opened"}),
    "valve_turns_back_as_it_opens": (_put("valve", slice(200, 208), 1, [0, 0.01, 0.005, *[0.019] * 5]), {"opened"}),
    "valve_shuts_during_the_dose": (_put("valve", 400, 1, 0.0), {"opened"}),
    "valve_shuts_early": (_put("valve", slice(560, None), 1, 0.0), {"opened"}),
    "valve_turns_back_as_it_shuts": (_put("valve", slice(605, 608), 1, [0.005, 0.01, 0.005]), {"opened"}),
    "valve_opens_a_little_again_before_the_deadline": (_put("valve", slice(615, 620), 1, 0.01), {"opened"}),
    "valve_shuts_slowly": (_put("valve", slice(605, 640), 1, 0.01), {"opened"}),
    "valve_creeps_at_the_end": (_put("valve", slice(-50, None), 1, 0.001), {"opened"}),
    "valve_leaks_at_the_end": (_put("valve", -1, 1, 0.004), {"opened"}),
    "two_of_twenty_spill": (_put("shots", (slice(450, None), slice(0, 2)), 0, [0.05, 0.06]), {"filled"}),
    "two_of_twenty_hop_out_once": (_put("shots", (-5, slice(0, 2)), 0, [0.05, 0.06]), {"filled"}),
    "two_of_twenty_leave_the_cup_before_the_hold": (_out_and_back, {"filled"}),
    "two_of_twenty_are_out_in_turn": (_in_turn, {"filled"}),
    "two_of_twenty_appear_in_the_cup": (lambda run: run["shots"].__setitem__(
        (slice(400, None), slice(18, 20), 2), np.where(np.arange(N - 400) < 60, 0.319, 0.164)[:, None]), {"filled"}),
    "two_of_twenty_fall_beside_the_bore": (_shift("shots", (slice(None), [0, 2]), 0, [-0.005, 0.005]), {"filled"}),
    "two_of_twenty_stand_out_of_the_cup": (_pour_to(0.202), {"filled"}),
    "two_of_twenty_pass_the_spout_outside_the_bore": (_shift("shots", (slice(0, 413), [0, 2]), 0, [-0.010, 0.010]),
                                                      {"filled"}),
    "two_of_twenty_leave_the_bore_as_they_pass_the_spout": (_shift("shots", (slice(413, None), [0, 2]), 0,
                                                                   [-0.004, 0.004]), {"filled"}),
    "two_of_twenty_go_in_through_the_wall": (_through_the_wall, {"filled"}),
    "two_of_twenty_still_move_at_the_end": (_shift("shots", (slice(900, None), slice(0, 2)), 1, -0.0015), {"filled"}),
    "espresso_falls_before_the_valve_opens": (_pour_at(1.5, 0), {"filled"}),
    "espresso_falls_through_the_shut_valve": (_pour_at(6.3, 18), {"filled"}),
    "cup_slides_and_comes_back": (_shift("cup", 400, 1, 0.0012), {"cup_still"}),
    "cup_tips_and_comes_back": (_put("cup", 400, slice(4, 8), _about_x(1.2)), {"cup_still"}),
    "cup_slides_to_both_sides": (_both(_shift("cup", 300, 1, 0.0006), _shift("cup", 400, 1, -0.0006)), {"cup_still"}),
    "cup_turns_to_both_sides": (_both(_put("cup", 300, slice(4, 8), _turned(0.6)),
                                      _put("cup", 400, slice(4, 8), _turned(-0.6))), {"cup_still"}),
    "cup_rises_off_the_tray": (_both(_shift("cup", slice(None), 3, 0.0015), _shift("cup", 300, 3, 0.0008)),
                               {"cup_still"}),
    "cup_floats_off_the_tray_once": (_each("contacts", [300], []), {"cup_still"}),
    "cup_hovers_at_the_start": (_each("contacts", range(3), []), {"cup_still"}),
    "cup_never_touches_the_tray": (_both(_shift("cup", slice(None), 3, 0.0015), _no_tray), {"cup_still"}),
    "cup_touches_the_machine": (_each("contacts", [300], [STANDS, ("machine_body", "cup_wall3", None, None)]),
                                {"cup_still"}),
    "cup_spins_upright": (_put("cup", slice(400, None), slice(4, 8), _turned(1.2)), {"cup_still"}),
    "gripper_touches_the_panel": (_touch([220], "button_cap", "machine_body"), {"only_button"}),
    "arm_touches_the_machine": (_each("touches", [300], [("forearm_link", "machine_housing")]), {"only_button"}),
    "arm_touches_the_button": (lambda run: run["touches"][220].append((WRIST, "button_cap")), {"only_button"}),
    "gripper_touches_the_cup": (_touch([300], "cup_wall3"), {"only_button"}),
    "gripper_on_the_cup_in_one_record_only": (_each("contacts", [300], [STANDS, ("cup_wall3", TIP, None, None)]),
                                              {"only_button"}),
    "one_record_lacks_the_touches": (_each("touches", range(N), []), {"only_button"}),
    "gripper_carries_load_with_no_touch": (_put("load", 400, 2, 1.0), {"only_button"}),
    "gripper_carries_a_moment_with_no_touch": (_put("load", slice(252, None), 5, 1.0), {"only_button"}),
    "gripper_carries_a_moment_just_after_the_touch": (_put("load", 252, 4, 0.1), {"only_button"}),
    "gripper_carries_load_at_the_start": (_put("load", 0, 3, 0.1), {"only_button"}),
    "arm_moves_at_the_end": (_shift("pinch", -1, 1, 0.0015), {"ended"}),
    "arm_moves_to_both_sides_at_the_end": (_both(_shift("pinch", 900, 1, 0.0007), _shift("pinch", 950, 1, -0.0007)),
                                           {"ended"}),
    "gripper_turns_to_both_sides_at_the_end": (_both(_put("pinch", 900, slice(4, 8), _about_x(-89.6)),
                                                     _put("pinch", 950, slice(4, 8), _about_x(-90.4))), {"ended"}),
    "gripper_ends_at_the_cup": (_put("pinch", slice(700, None), slice(1, 4), (0.0, 0.6, 0.19)), {"ended"}),
    "gripper_turns_at_the_end": (_put("pinch", -1, slice(4, 8), _about_x(-89.3)), {"ended"}),
    "robot_ends_near_the_machine": (lambda run: run.__setitem__("clearance", 0.049), {"ended"}),
    "gripper_ends_at_the_button": (_put("pinch", slice(700, None), 2, 0.633), {"ended"}),
    "robot_touches_at_the_end": (_both(_touch([N - 1], "button_cap"), _put("pinch", N - 1, 2, 0.45)),
                                 {"pressed", "returned", "ended"}),
}


@pytest.mark.parametrize("name", BROKEN)
def test_each_condition_fails_on_its_own(name):
    change, stages = BROKEN[name]
    run = _good()
    change(run)
    v = _judge(run)
    assert v.verdict == "FAIL" and set(v.failed) == stages, v


def test_every_stage_has_a_run_that_fails_it():
    assert set().union(*(stages for _, stages in BROKEN.values())) == set(bj.STAGES)


def test_one_of_twenty_may_spill():
    run = _good()
    run["shots"][450:, 0, 0] = 0.05
    assert _judge(run).verdict == "PASS"


def test_a_dose_of_another_length_is_not_the_shot():
    v = _judge(_good(), geo=dataclasses.replace(GEO, dose_s=5.0))
    assert v.failed == ["opened"], v


def _nan(key):
    def change(run):
        run[key][(5,) + (0,) * (run[key].ndim - 1)] = np.nan
    return change


def _none(key):
    return lambda run: run.__setitem__(key, None)


UNREADABLE = {
    **{f"nan_in_{k}": _nan(k) for k in ("cup", "shots", "button", "valve", "pinch", "load")},
    "no_clearance": lambda run: run.__setitem__("clearance", float("nan")),
    "another_clock": _shift("valve", slice(None), 0, DT),
    "uneven": _shift("cup", 5, 0, 0.003),
    "no_rotation": _put("cup", 5, slice(4, 8), 0.0),
    "a_contact_without_names": _each("contacts", [5], [(1, 2)]),
    "missing_touches": lambda run: run["touches"].pop(),
    "text": lambda run: run.__setitem__("button", run["button"].astype(str)),
    "another_clock_by_a_hair": _shift("load", slice(None), 0, 1e-6),
    "flags": lambda run: run.__setitem__("valve", run["valve"] > 0),
    "complex": lambda run: run.__setitem__("pinch", run["pinch"] + 0j),
    **{f"{k}_is_none": _none(k) for k in ("cup", "shots", "button", "valve", "pinch", "load", "contacts", "touches",
                                          "clearance")},
    "a_contact_sample_is_none": _each("contacts", [5], None),
    "ragged": lambda run: run.__setitem__("cup", [[0.0, 1.0], [0.01]]),
    "a_sphere_left_out": lambda run: run.__setitem__("shots", run["shots"][:, :-1]),
    "a_sphere_recorded_twice": lambda run: run["shots"].__setitem__((slice(None), 1), run["shots"][:, 0]),
    "two_spheres_in_one_place_once": lambda run: run["shots"].__setitem__((300, 1), run["shots"][300, 0]),
    "a_list_with_a_flag": lambda run: run.__setitem__("load", [[t, 0.0, 0.0, 0.0, 0.0, 0.0, False] for t in _T]),
    "contacts_that_are_no_list": lambda run: run.__setitem__("contacts", {k: [] for k in range(N)}),
    "touches_that_are_no_list": lambda run: run.__setitem__("touches", iter(run["touches"])),
    "button_in_millimetres": _put("button", slice(200, 250), 1, 1.3),
    "button_beyond_its_stop": _put("button", 220, 1, 0.0024),
    "button_far_out": _put("button", 300, 1, -0.0006),
    "valve_beyond_its_stop": _put("valve", 300, 1, 0.0196),
    "no_spheres": lambda run: run.__setitem__("shots", run["shots"][:, :0]),
}


@pytest.mark.parametrize("name", UNREADABLE)
def test_a_recording_that_cannot_be_read_is_inconclusive(name):
    run = _good()
    UNREADABLE[name](run)
    assert _judge(run).verdict == "INCONCLUSIVE"


def test_a_recording_shorter_than_the_hold_is_inconclusive():
    v = _judge(_rows(_good(), range(150)), seconds=1.49)
    assert v.verdict == "INCONCLUSIVE" and "hold" in v.detail["reason"], v


def _rows(run, keep):
    """The run with only the samples in keep."""
    out = {k: v if k == "clearance" else [v[i] for i in keep] for k, v in run.items()}
    return {k: np.array(v) if isinstance(run[k], np.ndarray) else v for k, v in out.items()}


def test_a_record_without_its_end_its_start_or_a_stretch_is_inconclusive():
    for keep in (range(950), range(50, N), [*range(700), *range(750, N)]):
        run = _rows(_good(), keep)
        assert _judge(run).verdict == "INCONCLUSIVE", keep
        # A length that agrees with the number of samples left does not help a record with its start or middle gone.
        if len(keep) != keep[-1] + 1:
            assert _judge(run, seconds=(len(keep) - 1) * DT).verdict == "INCONCLUSIVE", keep


@pytest.mark.parametrize("bad", [None, 0.0, -DT, float("nan"), float("inf"), True, DT + 0j, str(DT), [DT]], ids=str)
def test_an_interval_or_a_length_that_is_not_one_real_number_is_inconclusive(bad):
    assert _judge(_good(), dt=bad).verdict == "INCONCLUSIVE"
    assert _judge(_good(), seconds=bad).verdict == "INCONCLUSIVE"


def test_the_wrong_joints_are_inconclusive():
    good = _good()
    button, valve = good.pop("button"), good.pop("valve")
    for joints in ({"button": button, bj.VALVE_JOINT: valve}, {bj.BUTTON_JOINT: button},
                   {bj.BUTTON_JOINT: button, bj.VALVE_JOINT: valve, "pump": valve}, {}, None, 3):
        assert _judge(dict(good, joints=joints)).verdict == "INCONCLUSIVE", joints
    swapped = _judge(dict(good, joints={bj.BUTTON_JOINT: valve, bj.VALVE_JOINT: button}))
    assert swapped.verdict == "INCONCLUSIVE", swapped


def test_the_hold_includes_the_sample_exactly_its_length_before_the_end():
    first = N - 1 - int(round(bj.HOLD_S / DT))
    for i, fails in ((first - 1, False), (first, True)):
        run = _good()
        run["touches"][i] = [(WRIST, "button_cap")]
        assert ("ended" in _judge(run).failed) == fails, i


def test_the_sample_exactly_at_the_end_of_an_interval_counts():
    t = _good()["cup"][:, 0]
    # Each deadline is met exactly, and missed by one sample, where the clock's rounding makes the interval look longer.
    def late(seconds, rows):
        return next(i for i in rows if t[i + int(round(seconds / DT))] - t[i] > seconds)

    wait = int(round(bj.RETURN_S / DT))
    last = late(bj.RETURN_S, range(251, 700))
    for extra, failed in ((0, []), (1, ["returned"])):
        run = _good()
        _touch(range(251, last + 1), "button_cap")(run)
        run["pinch"][280:last + 1, 2] = 0.633
        run["button"][250:last + wait + extra, 1] = 0.0005
        run["load"][191:last + 2, 3] = 4.7
        assert _judge(run).failed == failed
    # The settling: the button reaches its stop, and lies a little past it until the deadline.
    wait, stop = int(round(bj.SETTLE_S / DT)), late(bj.SETTLE_S, range(252, 500))
    for extra, failed in ((0, []), (1, ["returned"])):
        run = _good()
        _touch(range(251, stop), "button_cap")(run)
        run["pinch"][280:stop, 2] = 0.633
        run["load"][191:stop + 1, 3] = 4.7
        run["button"][250:stop, 1] = 0.0014
        run["button"][stop:stop + wait + extra, 1] = -0.00002
        assert _judge(run).failed == failed
    wait = int(round(bj.OPEN_S / DT))
    last = late(bj.OPEN_S, range(500, 700))
    for extra, failed in ((0, []), (1, ["opened"])):
        run = _good()
        run["valve"][:, 1] = np.where((t >= 2.035) & (np.arange(N) <= last), 0.019, 0.0)
        run["valve"][last + 1:last + wait + extra, 1] = 0.01
        geo = dataclasses.replace(GEO, dose_s=float(t[last]) - 2.04)
        assert _judge(run, geo=geo).failed == failed
    # The opening: the whole press moves so that the switch makes where the rounding shows.
    at = late(bj.OPEN_S, range(201, 300))
    for extra, failed in ((0, []), (1, ["opened"])):
        run = _good()
        for key in ("button", "load", "pinch"):
            run[key][:, 1:] = np.roll(run[key][:, 1:], at - 200, axis=0)
        for key in ("contacts", "touches"):
            run[key] = run[key][200 - at:] + run[key][:200 - at]
        first = at + wait + extra
        run["valve"][:, 1] = np.where((np.arange(N) >= first) & (np.arange(N) <= 604), 0.019, 0.0)
        geo = dataclasses.replace(GEO, dose_s=float(t[604] - t[first]))
        assert _judge(run, geo=geo).failed == failed
    # The dose, which may be off by DOSE_TOL.
    for end, failed in ((604, []), (605, ["opened"])):
        run = _good()
        run["valve"][:, 1] = np.where((np.arange(N) >= 204) & (np.arange(N) <= end), 0.019, 0.0)
        geo = dataclasses.replace(GEO, dose_s=float(np.nextafter(t[604] - t[204] - bj.DOSE_TOL, 0.0)))
        assert _judge(run, geo=geo).failed == failed
    # The drain: one sphere passes the spout exactly DRAIN_S after the valve has closed.
    for extra, failed in ((0, []), (1, ["filled"])):
        run = _good()
        shut = late(bj.DRAIN_S, range(605, 700))
        run["valve"][:, 1] = np.where((t >= 2.035) & (np.arange(N) < shut), 0.019, 0.0)
        passes = shut + int(round(bj.DRAIN_S / DT)) + extra
        run["shots"][:, 0, 2] = np.where(np.arange(N) < passes, 0.24, 0.23)
        geo = dataclasses.replace(GEO, dose_s=float(t[shut - 1]) - 2.04)
        v = _judge(run, geo=geo)
        assert v.failed == failed and v.detail["in_cup"] == 19, v


def test_a_record_exactly_as_long_as_the_hold_is_judged():
    run = _rows(_good(), range(int(round(bj.HOLD_S / DT)) + 1))
    for key in ("cup", "button", "valve", "pinch", "load"):
        run[key][1:, 0] = np.nextafter(run[key][1:, 0], 0.0)
    assert run["cup"][-1, 0] < bj.HOLD_S
    assert _judge(run, seconds=bj.HOLD_S).verdict == "FAIL"


def test_a_record_too_coarse_to_see_a_touch_end_is_inconclusive():
    v = _judge(_rows(_good(), range(0, N, 2)), dt=2 * DT, seconds=9.98)
    assert v.verdict == "INCONCLUSIVE" and "coarse" in v.detail["reason"], v


def test_a_clock_that_ends_off_the_planned_end_is_inconclusive():
    run = _good()
    for key in ("cup", "button", "valve", "pinch", "load"):
        run[key][:, 0] *= 1.0009  # Every interval is within its tolerance, and the end is 9 ms late.
    v = _judge(run)
    assert v.verdict == "INCONCLUSIVE" and "whole run" in v.detail["reason"], v


def test_a_clock_that_runs_slightly_fast_is_inconclusive():
    run = _good()
    for key in ("cup", "button", "valve", "pinch", "load"):
        run[key][:, 0] *= 0.9996  # The end is 4 ms early, less than half a step.
    assert _judge(run).verdict == "INCONCLUSIVE"


@pytest.mark.parametrize("late", [-9e-6, 9e-6])
@pytest.mark.parametrize("which", ["last", "boundary"])
def test_the_hold_starts_on_its_sample_however_the_times_jitter(late, which):
    first = N - 1 - round(bj.HOLD_S / DT)
    for i, fails in ((first - 1, False), (first, True)):
        run = _good()
        for key in ("cup", "button", "valve", "pinch", "load"):
            run[key][-1 if which == "last" else first, 0] += late  # Within the clock's tolerance.
        run["touches"][i] = [(WRIST, "button_cap")]
        v = _judge(run)
        assert v.verdict == "FAIL" and ("ended" in v.failed) == fails, v


@pytest.mark.parametrize("more, failed", [(0.0, []), (1e-8, ["cup_still"])])
def test_a_move_or_a_turn_of_exactly_the_limit_is_within_it(more, failed):
    for start in (0.0, 0.3, 0.1):
        run = _good()
        run["cup"][300:, 1] = start + bj.CUP_MOVE + more
        run["cup"][:300, 1] = start
        run["shots"][:, :, 0] += run["cup"][:, None, 1]
        geo = dataclasses.replace(GEO, cup=(start, 0.6, 0.145), spout=(start + 0.0005, 0.6))
        assert _judge(run, geo=geo).failed == failed
    run = _good()
    run["cup"][300:, 4:8] = _turned(np.degrees(bj.CUP_TURN + more))
    assert _judge(run).failed == failed


def test_a_clock_that_starts_late_is_inconclusive():
    run = _good()
    for key in ("cup", "button", "valve", "pinch", "load"):
        run[key][:, 0] += 0.3 * DT
    assert _judge(run).verdict == "INCONCLUSIVE"


def test_a_cup_and_a_hand_that_move_a_little_along_both_axes_are_still():
    # 0.4 mm to each side along x and then along y: no two samples are more than 0.8 mm apart, the box's corners are.
    run = _good()
    for i, axis, by in ((300, 1, 0.0004), (320, 1, -0.0004), (340, 2, 0.0004), (360, 2, -0.0004)):
        run["cup"][i, axis] += by
        run["pinch"][i + 550, axis] += by
    assert _judge(run).verdict == "PASS"


def test_spheres_that_move_a_little_along_both_axes_are_still():
    run = _good()
    for i, axis, by in ((850, 0, 0.0004), (870, 0, -0.0004), (890, 1, 0.0004), (910, 1, -0.0004)):
        run["shots"][i, :, axis] += by
    assert _judge(run).verdict == "PASS"


def test_the_spread_is_the_largest_distance_between_two_points():
    rng = np.random.default_rng(0)
    clouds = [rng.normal(size=(300, 3)) * 1e-3, rng.normal(size=(300, 3)) * [1e-3, 1e-6, 0.0], np.ones((50, 3)),
              np.eye(3)[rng.integers(0, 3, 300)] * 1e-3]
    a = np.linspace(0.0, 2 * np.pi, 301)
    clouds.append(1e-3 * np.stack([np.cos(a), np.sin(a), 0 * a], 1))
    for cloud in clouds:
        true = np.linalg.norm(cloud[:, None] - cloud[None], axis=2).max()
        assert true - 3 * bj.SAME <= bj._spread(cloud) <= true


def test_the_fastest_fall_follows_the_height_of_the_store():
    # One step of 19.7 mm, 1.97 m/s: a fall from 0.31 m to the cup's floor ends at 1.77 m/s, one from 0.40 m at 2.21.
    run = _good()
    run["shots"][:417, 18:, 2] += 0.0035
    assert _judge(run).failed == ["filled"]
    assert _judge(run, geo=dataclasses.replace(GEO, store_z=0.40)).verdict == "PASS"


def test_a_cup_may_settle_onto_the_tray_at_the_start():
    run = _good()
    for i in range(2):  # Up to LAND_S, the sample exactly then included.
        run["contacts"][i] = []
    assert _judge(run).verdict == "PASS"


@pytest.mark.parametrize("yaw_deg", [0.0, 40.0])
def test_the_bore_is_square_and_turned_with_the_machine(yaw_deg):
    a = np.radians(yaw_deg)
    into, aside = np.array([-np.sin(a), np.cos(a)]), np.array([-np.cos(a), -np.sin(a)])
    geo = dataclasses.replace(GEO, button_axis=(*into, 0.0))

    def filled(offset):
        # The two top spheres pass the spout at offset, one to each side, and go to their places once in the cup.
        run = _good()
        gone = np.clip((np.arange(N) - 430) / 20, 0.0, 1.0)[:, None]
        for k, side in ((18, 1.0), (19, -1.0)):
            path, home = np.array(GEO.spout) + side * offset, run["shots"][0, k, :2].copy()
            run["shots"][:, k, :2] = path + (home - path) * gone
        v = _judge(run, geo=geo)
        assert v.verdict != "INCONCLUSIVE", v
        return "filled" not in v.failed

    # In the corner a sphere is beyond a circle of the bore's half width and fits; beyond a side it does not.
    assert np.hypot(0.0055, 0.0055) > GEO.bore
    assert filled(0.0055 * into + 0.0055 * aside)
    assert not filled(0.0075 * into)
    assert not filled(0.0075 * aside)
