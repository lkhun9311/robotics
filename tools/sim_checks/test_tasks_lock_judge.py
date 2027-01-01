# SPDX-License-Identifier: Apache-2.0
"""The portafilter lock judge on hand-made streams, so each condition is seen to fail on its own."""
import numpy as np
import pytest

from tasks import lock_judge

DT = 0.002
HEAD = lock_judge.Head(centre=(0.0, 0.5, 0.3), insert=0.0, lock=np.pi / 4, prefix="head_", pf_prefix="pf_",
                       gasket_k=2.5e6)
GRIPPED = [("gripper/left_pad1", "pf_handle", np.zeros(3), np.zeros(3))]
SEATED = [("head_gasket", "pf_rim0", np.zeros(3), np.zeros(3)), ("pf_lug0", "head_ledge0_3", np.zeros(3), np.zeros(3))]


def _quat(yaw):
    return [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]


def _lock():
    """A clean lock: at rest below the head, pushed up at the insert angle, turned, let go and held 2.5 s."""
    rows, contacts = [], []
    c = np.array(HEAD.centre)
    t = 0.0

    def add(depth, yaw, touching):
        nonlocal t
        rows.append((t, c[0], c[1], c[2] + depth, *_quat(yaw)))
        contacts.append(touching)
        t += DT

    for _ in range(250):
        add(-0.1, HEAD.insert, [])
    for s in np.linspace(0.0, 1.0, 500):
        add(-0.1 * (1 - s), HEAD.insert, GRIPPED)
    for s in np.linspace(0.0, 1.0, 500):
        add(0.0008 * s, HEAD.insert + (HEAD.lock - HEAD.insert) * s, GRIPPED)
    for _ in range(1250):
        add(0.0008, HEAD.lock, SEATED)
    return np.array(rows), contacts


def _forces(s):
    """A gasket squeezed to 2000 N from the lock on, and a gripper load of 20 N and 2 N m until the release."""
    gasket = np.column_stack([s[:, 0], np.where(np.arange(len(s)) >= len(s) - 1250, 0.0008, 0.0)])
    load = np.zeros((len(s), 7))
    load[:, 0] = s[:, 0]
    load[250:1250, 3], load[250:1250, 5] = 20.0, 2.0
    return gasket, load


def _judge(s, c, dt, gasket=None, load=None):
    g, f = _forces(s)
    return lock_judge.judge(s, c, g if gasket is None else gasket, f if load is None else load, HEAD, dt)


def _turned_off_lock(s, c):
    s[-600:, 4:8] = _quat(HEAD.lock + np.radians(12.0))


def _touched_at_the_end(s, c):
    c[-1] = c[-1] + GRIPPED


def _creeping(s, c):
    s[-1000:, 1] += np.linspace(0.0, 0.002, 1000)


def _dropped_out(s, c):
    # It falls 1 cm after the insert and is caught again; the final state alone would still pass.
    s[900:1000, 3] -= 0.01


def _tips_when_let_go(s, c):
    # It tips by 0.7 degrees in the first 0.1 s after the release and stays there, as a loose lock does.
    a = np.radians(0.7) * np.minimum(1.0, np.arange(1250) / 50)
    tip = np.stack([np.cos(a / 2), 0 * a, np.sin(a / 2), 0 * a], 1)
    y = _quat(HEAD.lock)
    s[-1250:, 4:8] = np.stack([y[0] * tip[:, 0], -y[3] * tip[:, 2], y[0] * tip[:, 2], y[3] * tip[:, 0]], 1)


def _rests_loose(s, c):
    # At the lock angle and at rest, but hanging on the ledges below the gasket.
    s[1000:, 3] = HEAD.centre[2] - 0.0013


def _tips_while_turning(s, c):
    # 1.5 degrees about the handle's side axis for a moment in the turn, level again at the end.
    a = np.radians(1.5) / 2
    for i in range(1000, 1050):
        w, z = s[i, 4], s[i, 7]
        s[i, 4:8] = (w * np.cos(a), -z * np.sin(a), w * np.sin(a), z * np.cos(a))


MUTATIONS = {
    "tips_while_turning": (_tips_while_turning, {"kept_in"}),
    "tips_when_let_go": (_tips_when_let_go, {"tight"}),
    "rests_loose": (_rests_loose, {"locked"}),
    "turned_off_lock": (_turned_off_lock, {"locked", "settled", "tight"}),
    "touched_at_the_end": (_touched_at_the_end, {"released"}),
    "creeping": (_creeping, {"locked", "settled", "tight"}),
    "dropped_out_after_insert": (_dropped_out, {"kept_in"}),
}


def test_a_clean_lock_passes():
    s, c = _lock()
    v = _judge(s, c, DT)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name", MUTATIONS)
def test_each_condition_fails_on_its_own(name):
    s, c = _lock()
    mutate, expected = MUTATIONS[name]
    mutate(s, c)
    v = _judge(s, c, DT)
    assert v.verdict == "FAIL" and set(v.failed) == expected, v


def test_a_stream_that_cannot_be_judged_is_inconclusive():
    s, c = _lock()
    assert _judge(s[-500:], c[-500:], DT).failed == ("too_short",)
    uneven = s.copy()
    uneven[100:, 0] += DT / 2
    assert _judge(uneven, c, DT).failed == ("uneven_samples",)
    assert _judge(s, c[:-1], DT).failed == ("malformed",)
    broken = s.copy()
    broken[5, 3] = np.nan
    assert _judge(broken, c, DT).failed == ("not_finite",)


def test_a_portafilter_hanging_in_midair_is_not_locked():
    s, c = _lock()
    s[-1250:, 3] = HEAD.centre[2] - 0.0005
    c[-1250:] = [[] for _ in range(1250)]
    v = _judge(s, c, DT)
    assert v.verdict == "FAIL" and "supported" in v.failed, v


def test_a_wide_excursion_through_the_hold_is_drift_even_if_it_ends_where_it_started():
    s, c = _lock()
    s[-1001:, 2] += 0.0009 * np.sin(np.linspace(0, 2 * np.pi, 1001))
    v = _judge(s, c, DT)
    assert v.verdict == "FAIL" and "settled" in v.failed, v


def test_an_invalid_sampling_interval_is_inconclusive():
    s, c = _lock()
    for bad in (float("inf"), float("nan"), 0.0, -DT, "x", None):
        v = _judge(s, c, bad)
        assert v.verdict == "INCONCLUSIVE" and v.failed == ("bad_interval",), (bad, v)


def test_malformed_contact_records_are_inconclusive():
    s, c = _lock()
    for bad in (None, [("head_gasket",)], [(1, "pf_rim0")], [("pf_rim0", None, 0, 0)], 5):
        broken = list(c)
        broken[-1] = bad
        v = _judge(s, broken, DT)
        assert v.verdict == "INCONCLUSIVE" and v.failed == ("malformed_contacts",), (bad, v)


def test_a_clamp_that_slackens_is_not_clamped():
    s, c = _lock()
    gasket, _ = _forces(s)
    gasket[-300:-290, 1] = 0.0005  # 1250 N for a moment in the hold
    v = _judge(s, c, DT, gasket=gasket)
    assert v.verdict == "FAIL" and v.failed == ("clamped",), v


@pytest.mark.parametrize("column, value", [(2, -50.5), (6, 5.1)], ids=["force", "moment"])
def test_one_sample_over_the_grippers_rating_fails(column, value):
    s, c = _lock()
    _, load = _forces(s)
    load[600, column] = value
    v = _judge(s, c, DT, load=load)
    assert v.verdict == "FAIL" and v.failed == ("within_rating",), v


@pytest.mark.parametrize("clamped", [True, False])
def test_a_jump_as_the_jaws_let_go_is_not_tight(clamped):
    s, c = _lock()
    s[1250:, 1] += 0.0004
    gasket, _ = _forces(s)
    gasket[:, 1] *= clamped
    v = _judge(s, c, DT, gasket=gasket)
    assert v.verdict == "FAIL" and "tight" in v.failed, v


def test_a_late_touch_does_not_restart_the_tightness_check():
    s, c = _lock()
    s[1300:1310, 1] += 0.0004  # an excursion after the release, then a brief touch before the hold
    c[1350] = c[1350] + GRIPPED
    s2 = np.vstack([s, s[-1:].repeat(200, axis=0)])
    s2[:, 0] = np.arange(len(s2)) * DT
    c2 = c + [SEATED] * 200
    gasket, load = _forces(s2)
    gasket[1250:, 1] = 0.0008
    v = _judge(s2, c2, DT, gasket=gasket, load=load)
    assert v.verdict == "FAIL" and v.failed == ("tight",), v


def test_forces_that_cannot_be_read_are_inconclusive():
    s, c = _lock()
    gasket, load = _forces(s)
    nan = load.copy()
    nan[3, 2] = np.nan
    for g, f in ((gasket[:-1], load), (gasket, load[:, :6]), (gasket, nan), ("x", load)):
        assert _judge(s, c, DT, gasket=g, load=f).failed == ("malformed_forces",)
    huge = gasket.astype(object)
    huge[0, 1] = 10 ** 400
    assert _judge(s, c, DT, gasket=huge).failed == ("malformed_forces",)
    late = gasket.copy()
    late[:, 0] += DT
    assert _judge(s, c, DT, gasket=late).failed == ("different_clocks",)


def test_two_small_moves_in_opposite_directions_add_up():
    s, c = _lock()
    s[1250:1400, 1] += 0.0002
    s[1400:, 1] -= 0.0002
    v = _judge(s, c, DT)
    assert v.verdict == "FAIL" and "tight" in v.failed, v


def test_a_squeezed_gasket_that_does_not_touch_the_portafilter_clamps_nothing():
    s, c = _lock()
    c[1250:] = [[SEATED[1]]] * 1250
    v = _judge(s, c, DT)
    assert v.verdict == "FAIL" and v.failed == ("clamped",), v


def test_a_brush_of_the_gasket_before_the_lock_does_not_start_the_tightness_check():
    s, c = _lock()
    gasket, _ = _forces(s)
    gasket[700, 1] = 0.0008
    v = _judge(s, c, DT, gasket=gasket)
    assert v.verdict == "PASS", v
    # Nor does a gasket that stays squeezed from there on but does not touch the portafilter until the lock.
    gasket[700:, 1] = 0.0008
    v = _judge(s, c, DT, gasket=gasket)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("axis", [0, 1, 2], ids=["roll", "pitch", "yaw"])
def test_rocking_both_ways_about_any_axis_is_not_tight(axis):
    # 0.4 degrees one way and then the other: never half a degree from level or from the start.
    import mujoco

    s, c = _lock()
    for rows, deg in ((slice(1250, 1400), -0.4), (slice(1400, None), 0.4)):
        q, tip, out = np.array(_quat(HEAD.lock)), np.zeros(4), np.zeros(4)
        mujoco.mju_axisAngle2Quat(tip, np.eye(3)[axis], np.radians(deg))
        mujoco.mju_mulQuat(out, tip, q)
        s[rows, 4:8] = out
    v = _judge(s, c, DT)
    assert v.verdict == "FAIL" and "tight" in v.failed, v
    assert v.metrics["free_turn_rad"] == pytest.approx(np.radians(0.8), rel=0.01)


def test_slipping_and_clamping_again_does_not_hide_a_move():
    s, c = _lock()
    gasket, _ = _forces(s)
    s[1300:, 1] += 0.0004
    gasket[1450, 1] = 0.0
    c[1450] = GRIPPED
    v = _judge(s, c, DT, gasket=gasket)
    assert v.verdict == "FAIL" and v.failed == ("tight",), v


def test_the_excursion_is_the_largest_distance_between_two_samples():
    # Three corners 0.28 mm apart, under the 0.3 mm limit, though the box around them has a 0.35 mm diagonal.
    s, c = _lock()
    for k in range(3):
        s[1300 + 50 * k:1350 + 50 * k, 1 + k] += 0.0002
    v = _judge(s, c, DT)
    assert v.verdict == "PASS", v
    assert v.metrics["free_shift_m"] == pytest.approx(0.0002 * np.sqrt(2), abs=3e-6)


def test_the_excursion_in_turn_does_not_depend_on_the_axes():
    import mujoco

    spans = []
    for spin in (0.0, 45.0):
        s, c = _lock()
        for k in range(2):
            a = np.radians(spin) + k * np.pi / 2
            tip, out = np.zeros(4), np.zeros(4)
            mujoco.mju_axisAngle2Quat(tip, np.array([np.cos(a), np.sin(a), 0.0]), np.radians(0.32))
            mujoco.mju_mulQuat(out, np.array(_quat(HEAD.lock)), tip)
            s[1300 + 100 * k:1400 + 100 * k, 4:8] = out
        v = _judge(s, c, DT)
        assert v.verdict == "PASS", (spin, v)
        spans.append(v.metrics["free_turn_rad"])
    assert spans[0] == pytest.approx(spans[1], abs=3e-6)
