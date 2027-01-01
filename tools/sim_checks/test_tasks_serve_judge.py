# SPDX-License-Identifier: Apache-2.0
"""The brew and serve judge (#126) on synthetic streams, without a simulation."""
import numpy as np
import pytest

from tasks import serve_judge as sj

DT = 0.01
GEO = sj.Geometry(spout=(0.0, 0.6), board=(0.4, 0.3), plat_z=0.17, board_top=0.182, cup_inner_r=0.029,
                  cup_floor=0.01, cup_rim=0.09, cup_prefix="cup_", start=(-0.3, 0.4), open_travel=0.0175,
                  close_travel=0.0035)
N = 1000  # 10 s
UP = (1.0, 0.0, 0.0, 0.0)


def _good():
    """A run that passes: on the stand, under the spout from 2 s, pressed 4-5 s, on the board from 7 s."""
    t = np.arange(N) * DT
    cup = np.zeros((N, 8))
    cup[:, 0] = t
    cup[:, 4:8] = UP
    cup[:, 1:4] = (-0.3, 0.4, 0.17)
    cup[200:600, 1:4] = (0.0, 0.6, 0.17)
    cup[600:700, 1:4] = (0.2, 0.45, 0.2)
    cup[700:, 1:4] = (0.4, 0.3, 0.182)
    button = np.stack([t, np.where((t >= 4) & (t < 5), 0.02, 0.0)], 1)
    shots = {}
    for k in range(10):
        s = np.zeros((N, 8))
        s[:, 0] = t
        s[:, 4:8] = UP
        s[:, 1:4] = (0.0, 0.6, 0.3)  # in the tube
        s[450:, 1:4] = cup[450:, 1:4] + (0.002 * k - 0.01, 0.0, 0.015)  # in the cup
        shots[f"shot_{k:02d}"] = s
    contacts = [[] for _ in range(N)]
    for i in list(range(150, 200)) + list(range(560, 700)):
        contacts[i] = [("gripper/left_pad", "cup_wall0", None, None)]
    return cup, shots, button, contacts


def test_a_good_run_passes():
    v = sj.judge(*_good(), GEO, DT)
    assert v.verdict == "PASS", v


def test_no_press_fails_pressed_and_brewed():
    cup, shots, button, contacts = _good()
    button[:, 1] = 0.01  # pushed, but not far enough to open the gate
    for s in shots.values():
        s[:, 1:4] = (0.0, 0.6, 0.3)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert {"pressed", "brewed"} <= set(v.failed), v


def test_a_cup_held_under_the_spout_is_not_placed():
    cup, shots, button, contacts = _good()
    for i in range(390, 510):
        contacts[i] = [("cup_wall3", "gripper/right_pad", None, None)]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "placed" in v.failed, v


def test_a_spill_fails_carried():
    cup, shots, button, contacts = _good()
    for k, s in enumerate(shots.values()):
        if k < 3:
            s[650:, 1:4] = (0.2, 0.45, 0.0)  # on the floor
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["carried"], v


def test_a_cup_still_held_on_the_board_is_not_served():
    cup, shots, button, contacts = _good()
    contacts[-1] = [("gripper/left_pad", "cup_wall0", None, None)]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_a_tilted_cup_is_not_served():
    cup, shots, button, contacts = _good()
    a = np.radians(12.0)
    cup[700:, 4:8] = (np.cos(a / 2), np.sin(a / 2), 0.0, 0.0)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "served" in v.failed, v


def test_a_cup_spawned_full_under_the_spout_fails_started():
    cup, shots, button, contacts = _good()
    cup[:200, 1:4] = (0.0, 0.6, 0.17)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "started" in v.failed, v


def test_uneven_or_short_streams_are_inconclusive():
    cup, shots, button, contacts = _good()
    assert sj.judge(cup[:100], shots, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"
    bad = cup.copy()
    bad[5, 0] += 0.003
    assert sj.judge(bad, shots, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"
    nan = cup.copy()
    nan[9, 2] = np.nan
    assert sj.judge(nan, shots, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"


def test_a_cup_hanging_over_its_stand_fails_started():
    cup, shots, button, contacts = _good()
    cup[:200, 3] = 0.2
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "started" in v.failed, v


def test_a_stream_on_another_clock_is_inconclusive():
    cup, shots, button, contacts = _good()
    shifted = button.copy()
    shifted[:, 0] += DT
    assert sj.judge(cup, shots, shifted, contacts, GEO, DT).verdict == "INCONCLUSIVE"
    late = {k: v.copy() for k, v in shots.items()}
    late["shot_03"][:, 0] += DT
    assert sj.judge(cup, late, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"


def test_a_cup_taken_while_the_plate_is_still_closing_is_not_placed():
    cup, shots, button, contacts = _good()
    t = button[:, 0]
    # The plate closes slowly from 5 s to 5.4 s, partly open, and the cup is taken away at 5.2 s.
    closing = (t >= 5) & (t < 5.4)
    button[closing, 1] = 0.01
    cup[520:600, 1:4] = (0.1, 0.55, 0.2)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "placed" in v.failed, v


def test_a_cup_spinning_on_the_board_is_not_served():
    cup, shots, button, contacts = _good()
    t = cup[:, 0]
    a = 0.5 * (t[700:] - t[700])  # 0.5 rad/s about the vertical
    cup[700:, 4:8] = np.stack([np.cos(a / 2), 0 * a, 0 * a, np.sin(a / 2)], 1)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_a_quaternion_that_is_not_a_rotation_is_inconclusive():
    cup, shots, button, contacts = _good()
    zero = cup.copy()
    zero[300, 4:8] = 0.0
    assert sj.judge(zero, shots, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"
    bad = {k: v.copy() for k, v in shots.items()}
    bad["shot_05"][40, 4:8] = (2.0, 0.0, 0.0, 0.0)
    assert sj.judge(cup, bad, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"


def test_touching_the_empty_stand_is_not_touching_the_cup():
    from tasks import espresso_serve as es

    model = es.build()
    cup_geoms = [model.geom(g).name for g in range(model.ngeom) if model.geom(g).name.startswith(es.CUP_PREFIX)]
    assert cup_geoms and all(model.body(model.geom_bodyid[model.geom(n).id]).name == es.CUP for n in cup_geoms)


def test_a_cup_never_taken_from_the_tray_is_not_brewed_or_carried():
    cup, shots, button, contacts = _good()
    for i in range(560, 700):
        contacts[i] = []
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert {"brewed", "carried"} <= set(v.failed), v


def test_a_cup_that_turns_early_in_the_hold_is_not_served():
    cup, shots, button, contacts = _good()
    t = cup[:, 0]
    a = np.clip(0.2 * (t - t[-200]), 0.0, 0.2)  # turns 0.2 rad in the first second of the hold, then stops
    cup[-200:, 4:8] = np.stack([np.cos(a[-200:] / 2), 0 * a[-200:], 0 * a[-200:], np.sin(a[-200:] / 2)], 1)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_inputs_that_are_not_streams_are_inconclusive():
    cup, shots, button, contacts = _good()
    assert sj.judge(3.0, shots, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"
    assert sj.judge(cup, shots, object(), contacts, GEO, DT).verdict == "INCONCLUSIVE"
    assert sj.judge(cup, shots, button, None, GEO, DT).verdict == "INCONCLUSIVE"


def test_a_cup_that_rocks_within_a_degree_then_stops_is_not_served():
    cup, shots, button, contacts = _good()
    t = cup[-200:, 0] - cup[-200, 0]
    a = np.where(t < 1.5, np.radians(0.9) * np.sin(0.2 / np.radians(0.9) * t), 0.0)
    cup[-200:, 4:8] = np.stack([np.cos(a / 2), 0 * a, 0 * a, np.sin(a / 2)], 1)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_a_still_cup_with_a_slightly_short_quaternion_is_served():
    cup, shots, button, contacts = _good()
    cup[:, 4:8] = (0.9999, 0.0, 0.0, 0.0)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.verdict == "PASS", v


def test_a_malformed_contact_sample_is_inconclusive():
    cup, shots, button, contacts = _good()
    broken = list(contacts)
    broken[10] = None
    assert sj.judge(cup, shots, button, broken, GEO, DT).verdict == "INCONCLUSIVE"
    broken[10] = [(3, "cup_wall0", None, None)]
    assert sj.judge(cup, shots, button, broken, GEO, DT).verdict == "INCONCLUSIVE"


def test_streams_too_coarse_to_see_the_settling_are_inconclusive():
    cup, shots, button, contacts = _good()
    dt = 0.5
    k = slice(None, None, 50)
    coarse = {n: s[k].copy() for n, s in shots.items()}
    c, b = cup[k].copy(), button[k].copy()
    for arr in [c, b, *coarse.values()]:
        arr[:, 0] = np.arange(len(arr)) * dt
    assert sj.judge(c, coarse, b, contacts[k], GEO, dt).verdict == "INCONCLUSIVE"


def test_a_touch_exactly_at_the_start_of_the_hold_is_not_served():
    cup, shots, button, contacts = _good()
    contacts[N - 1 - int(round(sj.HOLD_S / DT))] = [("gripper/left_pad", "cup_wall0", None, None)]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_a_cup_that_slides_early_in_the_hold_then_stops_is_not_served():
    cup, shots, button, contacts = _good()
    t = cup[-200:, 0] - cup[-200, 0]
    dx = np.where(t < 1.5, 0.001 * np.sin(20.0 * t), 0.0)  # 1 mm at 0.02 m/s
    cup[-200:, 1] += dx
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_a_sampling_interval_that_is_not_positive_is_inconclusive():
    cup, shots, button, contacts = _good()
    for dt in (0.0, -0.01, float("nan"), float("inf"), None):
        assert sj.judge(cup, shots, button, contacts, GEO, dt).verdict == "INCONCLUSIVE", dt


def test_the_hold_is_never_shorter_than_its_time_at_an_odd_interval():
    # At 0.22 s, rounding 2 / 0.22 = 9.09 down would span 9 intervals, 1.98 s; the hold must reach back to the sample
    # at or just before 2 s, 10 intervals back.
    dt = 0.22
    k = slice(None, None, 22)
    cup, shots, button, contacts = _good()
    c, b = cup[k].copy(), button[k].copy()
    sh = {n: s[k].copy() for n, s in shots.items()}
    con = contacts[k]
    for arr in [c, b, *sh.values()]:
        arr[:, 0] = np.arange(len(arr)) * dt
    assert sj.judge(c, sh, b, con, GEO, dt).verdict == "PASS"
    con = list(con)
    con[len(c) - 1 - 10] = [("gripper/left_pad", "cup_wall0", None, None)]
    assert "served" in sj.judge(c, sh, b, con, GEO, dt).failed


def test_a_plate_that_opens_before_the_cup_was_seen_under_it_is_not_placed():
    cup, shots, button, contacts = _good()
    cup[:, 1:4] = np.where(np.arange(N)[:, None] < 700, (0.0, 0.6, 0.17), cup[:, 1:4])
    button[:, 1] = 0.0
    button[5:100, 1] = 0.02  # open from the sixth sample, before 0.2 s of history
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "placed" in v.failed, v


def test_a_value_too_large_for_a_float_is_inconclusive():
    cup, shots, button, contacts = _good()
    big = cup.tolist()
    big[3][1] = 10 ** 400
    assert sj.judge(big, shots, button, contacts, GEO, DT).verdict == "INCONCLUSIVE"
    assert sj.judge(cup, shots, button, contacts, GEO, 10 ** 400).verdict == "INCONCLUSIVE"


def test_a_touch_as_the_plate_closes_is_not_placed():
    cup, shots, button, contacts = _good()
    closed = int(np.flatnonzero(button[:, 1] > GEO.close_travel)[-1]) + 1
    contacts[closed] = [("gripper/left_pad", "cup_wall0", None, None)]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.verdict == "FAIL" and "placed" in v.failed, v


def test_shots_in_the_cup_before_the_press_are_not_brewed():
    cup, shots, button, contacts = _good()
    for s in shots.values():
        s[200:450, 1:4] = s[450, 1:4]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.verdict == "FAIL" and "brewed" in v.failed, v


def test_an_interval_so_small_the_hold_overflows_is_inconclusive():
    cup, shots, button, contacts = _good()
    assert sj.judge(cup, shots, button, contacts, GEO, 1e-310).verdict == "INCONCLUSIVE"


def test_a_clock_slightly_fast_does_not_shorten_the_hold():
    cup, shots, button, contacts = _good()
    for s in (cup, button, *shots.values()):
        s[:, 0] *= 0.9995
    # 200 intervals now span 1.999 s, so the hold must reach one sample further back.
    contacts[N - 1 - 201] = [("gripper/left_pad", "cup_wall0", None, None)]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["served"], v


def test_a_stream_exactly_as_long_as_the_hold_is_judged():
    cup, shots, button, contacts = _good()
    k = slice(0, int(round(sj.HOLD_S / DT)) + 1)  # two seconds with the cup still on its stand
    v = sj.judge(cup[k], {n: s[k] for n, s in shots.items()}, button[k], contacts[k], GEO, DT)
    assert v.verdict == "FAIL" and "served" in v.failed, v


def test_speeds_use_the_measured_interval():
    # Steps just over the limits at the measured interval, just under them at the nominal one.
    for column, limit in (("slide", sj.SETTLE_SPEED), ("turn", sj.SETTLE_TURN)):
        cup, shots, button, contacts = _good()
        for s in (cup, button, *shots.values()):
            s[:, 0] *= 0.9992
        step = limit * DT * 0.9996
        if column == "slide":
            cup[-100:, 1] += step
        else:
            cup[-100:, 4:8] = (np.cos(step / 2), 0.0, 0.0, np.sin(step / 2))
        v = sj.judge(cup, shots, button, contacts, GEO, DT)
        assert v.failed == ["served"], (column, v)


def test_the_clock_and_not_the_nominal_interval_decides_whether_the_hold_fits():
    # 2000 samples at a nominal 0.001 s look one interval short, but the clock spans just over two seconds.
    cup, shots, button, _ = _good()
    n, dt = 2000, 0.001
    still = {name: np.repeat(a[:1], n, axis=0) for name, a in {"cup": cup, "button": button, **shots}.items()}
    for a in still.values():
        a[:, 0] = np.arange(n) * 0.0010006
    c, b = still.pop("cup"), still.pop("button")
    v = sj.judge(c, still, b, [[] for _ in range(n)], GEO, dt)
    assert v.verdict == "FAIL" and "served" in v.failed, v


def test_a_cup_on_its_side_under_the_spout_is_not_placed_without_a_press():
    cup, shots, button, contacts = _good()
    button[:, 1] = 0.0
    a = np.pi / 2
    cup[200:600, 4:8] = (np.cos(a / 2), np.sin(a / 2), 0.0, 0.0)
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert {"placed", "pressed"} <= set(v.failed), v


def test_an_empty_stream_is_inconclusive():
    cup, shots, button, _ = _good()
    empty = {n: s[:0] for n, s in shots.items()}
    assert sj.judge(cup[:0], empty, button[:0], [], GEO, DT).verdict == "INCONCLUSIVE"


def test_shots_in_the_cup_as_the_plate_opens_are_not_brewed():
    cup, shots, button, contacts = _good()
    first = int(np.flatnonzero(button[:, 1] > GEO.close_travel)[0])
    for s in shots.values():
        s[first:450, 1:4] = s[450, 1:4]
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert "brewed" in v.failed, v


@pytest.mark.parametrize("dtype", [complex, str, object, bool])
def test_streams_that_are_not_real_numbers_are_inconclusive(dtype):
    cup, shots, button, contacts = _good()
    other = {n: s.copy() for n, s in shots.items()}
    other["shot_02"] = other["shot_02"].astype(dtype)
    for c, s, b in ((cup.astype(dtype), shots, button), (cup, other, button), (cup, shots, button.astype(dtype))):
        assert sj.judge(c, s, b, contacts, GEO, DT).verdict == "INCONCLUSIVE"


def test_an_interval_that_is_not_a_real_number_is_inconclusive():
    cup, shots, button, contacts = _good()
    for dt in (np.complex128(DT + 1j), str(DT), np.array([DT])):
        assert sj.judge(cup, shots, button, contacts, GEO, dt).verdict == "INCONCLUSIVE", dt
    assert sj.judge(cup, shots, button, contacts, GEO, np.float32(DT)).verdict == "PASS"


def test_shots_that_leave_the_cup_and_come_back_are_spilled():
    cup, shots, button, contacts = _good()
    for s in shots.values():
        s[620, 1:4] = (0.0, 0.0, 0.0)  # out of the cup for one sample on the way to the board
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.failed == ["carried"] and v.detail["kept"] == 0, v


def test_shots_that_fall_while_one_push_opens_the_plate_are_brewed():
    cup, shots, button, contacts = _good()
    button[400:460, 1] = 0.004  # partly open when the shots arrive at 450, fully open from 460
    assert button[460, 1] >= GEO.open_travel
    v = sj.judge(cup, shots, button, contacts, GEO, DT)
    assert v.verdict == "PASS", v
