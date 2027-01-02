# SPDX-License-Identifier: Apache-2.0
"""The press-brew judge on synthetic recordings, without a simulation."""
import dataclasses

import numpy as np
import pytest

from tasks import brew_judge as bj

DT = 0.01
GEO = bj.Geometry(cup=(0.0, 0.6, 0.145), cup_floor=0.006, cup_rim=0.058, cup_r_floor=0.020, cup_r_rim=0.028,
                  cup_prefix="cup_", spout_z=0.235, button_geom="button_cap", switch_at=0.0012, valve_open=0.0165,
                  valve_closed=0.0025, dose_s=4.0, shots=20)
N = 1000  # 10 s
TIP, WRIST = "gripper/left_pad1", "wrist_3_link"
PAD = (TIP, "button_cap", None, None)


def _good():
    """A run that passes: touched at 1.90 s, past the switch at 2.00 s, let go at 2.50 s, the valve open 2.04-6.04 s."""
    t = np.arange(N) * DT
    pose = np.zeros((N, 8))
    pose[:, 0], pose[:, 4] = t, 1.0
    cup, pinch = pose.copy(), pose.copy()
    cup[:, 1:4] = GEO.cup
    pinch[:, 1:4] = (0.1, 0.5, 0.4)
    pinch[:300, 2] = 0.6
    button = np.stack([t, np.interp(t, [1.895, 2.0, 2.5, 2.52], [0.0, 0.0013, 0.0014, 0.0])], 1)
    valve = np.stack([t, np.interp(t, [2.0, 2.04, 6.04, 6.08], [0.0, 0.019, 0.019, 0.0])], 1)
    load = np.zeros((N, 7))
    load[:, 0] = t
    load[190:251, 3] = 4.7
    shots = np.zeros((N, 20, 3))
    shots[:] = (0.0, 0.6, 0.31)
    shots[500:] = (0.0, 0.6, 0.16)
    contacts = [[PAD] if 190 <= i <= 250 else [] for i in range(N)]
    touches = [[("gripper/left_pad", "button_cap")] if 190 <= i <= 250 else [] for i in range(N)]
    return dict(cup=cup, shots=shots, button=button, valve=valve, pinch=pinch, load=load, contacts=contacts,
                touches=touches, clearance=0.12)


def _judge(run, geo=GEO, dt=DT, seconds=(N - 1) * DT):
    run = dict(run)
    if "joints" not in run:
        run["joints"] = {bj.BUTTON_JOINT: run.pop("button"), bj.VALVE_JOINT: run.pop("valve")}
    return bj.judge(**run, geo=geo, dt=dt, seconds=seconds)


def test_a_good_run_passes():
    v = _judge(_good())
    assert v.verdict == "PASS", v


def _tilted(deg):
    a = np.radians(deg) / 2
    return np.cos(a), np.sin(a), 0.0, 0.0


def _turned(deg):
    a = np.radians(deg) / 2
    return np.cos(a), 0.0, 0.0, np.sin(a)


def _shift(key, rows, column, by):
    def change(run):
        run[key][rows, column] += by
    return change


def _put(key, rows, column, value):
    def change(run):
        run[key][(*rows, column) if isinstance(rows, tuple) else (rows, column)] = value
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


# name: (the change to a good run, exactly the stages that must fail)
BROKEN = {
    "cup_starts_out_of_place": (_shift("cup", slice(None), 1, 0.012), {"started", "cup_still"}),
    "cup_starts_above_the_tray": (_put("cup", 0, 3, 0.1475), {"started", "cup_still"}),
    "espresso_starts_in_the_cup": (_put("shots", (slice(None), 0), 2, 0.16), {"started", "filled"}),
    "button_starts_pressed": (_put("button", 0, 1, 0.0005), {"started"}),
    "button_starts_pressed_and_goes_on_past_the_switch": (_put("button", slice(0, 200), 1, 0.0005),
                                                          {"started", "pressed"}),
    "valve_starts_open": (_put("valve", 0, 1, 0.005), {"started", "opened"}),
    "robot_starts_on_the_button": (_each("touches", [0], [(WRIST, "button_cap")]), {"started"}),
    "button_goes_in_alone": (_each("contacts", range(190, 200), []), {"pressed"}),
    "button_passes_the_switch_untouched": (_each("contacts", [200], []), {"pressed"}),
    "two_presses": (_put("button", slice(220, 225), 1, 0.0), {"pressed"}),
    "button_never_reaches_the_switch": (lambda run: run["button"].__setitem__((slice(None), 1),
                                                                            0.5 * run["button"][:, 1]),
                                        {"pressed", "returned", "opened"}),
    "push_too_weak": (_put("load", slice(None), 3, 2.9), {"force"}),
    "push_too_strong": (_put("load", 210, 3, 10.1), {"force"}),
    "side_load_over_the_rating": (_put("load", 210, 1, -50.1), {"force"}),
    "twist_over_the_rating": (_put("load", 210, 6, 3.1), {"force"}),
    "button_sticks": (_put("button", slice(250, 320), 1, 0.0005), {"returned"}),
    "button_moves_again_at_the_end": (_put("button", -1, 1, 0.0005), {"returned"}),
    "valve_moves_before_the_switch": (_put("valve", 198, 1, 0.004), {"opened"}),
    "valve_opens_late": (_both(_put("valve", slice(200, 240), 1, 0.0), _put("valve", slice(600, 630), 1, 0.019)),
                         {"opened"}),
    "valve_shuts_during_the_dose": (_put("valve", 400, 1, 0.0), {"opened"}),
    "valve_shuts_early": (_put("valve", slice(560, None), 1, 0.0), {"opened"}),
    "valve_stays_open": (_put("valve", slice(600, None), 1, 0.019), {"opened"}),
    "valve_leaks_at_the_end": (_put("valve", -1, 1, 0.004), {"opened"}),
    "two_of_twenty_spill": (_put("shots", (slice(500, None), slice(0, 2)), 2, 0.003), {"filled"}),
    "two_of_twenty_hop_out_once": (_put("shots", (-5, slice(0, 2)), 0, 0.05), {"filled"}),
    "espresso_falls_before_the_valve_opens": (_put("shots", (slice(150, None), 0), 2, 0.16), {"filled"}),
    "cup_slides_and_comes_back": (_shift("cup", 400, 1, 0.0012), {"cup_still"}),
    "cup_tips_and_comes_back": (_put("cup", 400, slice(4, 8), _tilted(1.2)), {"cup_still"}),
    "cup_spins_upright": (_put("cup", slice(400, None), slice(4, 8), _turned(1.2)), {"cup_still"}),
    "gripper_touches_the_panel": (_each("touches", [220], [("gripper/left_pad", "button_cap"),
                                                            ("gripper/left_pad", "machine_body")]), {"only_button"}),
    "arm_touches_the_machine": (_each("touches", [220], [("forearm_link", "machine_housing")]), {"only_button"}),
    "gripper_touches_the_cup": (_each("contacts", [300], [("cup_wall3", TIP, None, None)]), {"only_button"}),
    "arm_moves_at_the_end": (_shift("pinch", -1, 1, 0.0015), {"ended"}),
    "gripper_turns_at_the_end": (_put("pinch", -1, slice(4, 8), _tilted(0.7)), {"ended"}),
    "robot_ends_near_the_machine": (lambda run: run.__setitem__("clearance", 0.049), {"ended"}),
    "robot_touches_at_the_end": (_each("touches", [N - 1], [(WRIST, "button_cap")]), {"ended"}),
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
    run["shots"][500:, 0, 2] = 0.003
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
    assert swapped.verdict == "FAIL", swapped


def test_the_hold_includes_the_sample_exactly_its_length_before_the_end():
    first = N - 1 - int(round(bj.HOLD_S / DT))
    for i, verdict in ((first - 1, "PASS"), (first, "FAIL")):
        run = _good()
        run["touches"][i] = [(WRIST, "button_cap")]
        assert _judge(run).verdict == verdict, i


def _good_on_a_summed_clock():
    """A good run whose clock adds up its steps, as the simulation's does, with the rounding that brings."""
    run = _good()
    for key in ("cup", "button", "valve", "pinch", "load"):
        run[key][:, 0] = np.cumsum([0.0] + [DT] * (N - 1))
    return run


def test_the_sample_exactly_at_the_end_of_an_interval_counts():
    t = _good_on_a_summed_clock()["cup"][:, 0]
    # Where rounding puts the sum just above the sample that ends the interval.
    wait = int(round(bj.RETURN_S / DT))
    last = next(i for i in range(251, 740) if t[i] + bj.RETURN_S > t[i + wait])
    run = _good_on_a_summed_clock()
    run["contacts"][last] = [PAD]
    assert _judge(run).verdict == "PASS"
    run["button"][last + wait, 1] = 0.0005
    assert _judge(run).failed == ["returned"]
    wait = int(round(bj.OPEN_S / DT))
    last = next(i for i in range(590, 630) if t[i] + bj.OPEN_S > t[i + wait])
    run = _good_on_a_summed_clock()
    run["valve"][:, 1] = np.where((t >= 2.035) & (np.arange(N) <= last), 0.019, 0.0)
    assert _judge(run).verdict == "PASS"
    run["valve"][last + wait, 1] = 0.004
    assert _judge(run).failed == ["opened"]
