# SPDX-License-Identifier: Apache-2.0
"""The portafilter lock judge on hand-made streams, so each condition is seen to fail on its own."""
import numpy as np
import pytest

from tasks import lock_judge

DT = 0.002
HEAD = lock_judge.Head(centre=(0.0, 0.5, 0.3), insert=0.0, lock=np.pi / 4, prefix="head_", pf_prefix="pf_")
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
        add(0.0012 * s, HEAD.insert + (HEAD.lock - HEAD.insert) * s, GRIPPED)
    for _ in range(1250):
        add(0.0012, HEAD.lock, SEATED)
    return np.array(rows), contacts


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
    v = lock_judge.judge(s, c, HEAD, DT)
    assert v.verdict == "PASS", v


@pytest.mark.parametrize("name", MUTATIONS)
def test_each_condition_fails_on_its_own(name):
    s, c = _lock()
    mutate, expected = MUTATIONS[name]
    mutate(s, c)
    v = lock_judge.judge(s, c, HEAD, DT)
    assert v.verdict == "FAIL" and set(v.failed) == expected, v


def test_a_stream_that_cannot_be_judged_is_inconclusive():
    s, c = _lock()
    assert lock_judge.judge(s[-500:], c[-500:], HEAD, DT).failed == ("too_short",)
    uneven = s.copy()
    uneven[100:, 0] += DT / 2
    assert lock_judge.judge(uneven, c, HEAD, DT).failed == ("uneven_samples",)
    assert lock_judge.judge(s, c[:-1], HEAD, DT).failed == ("malformed",)
    broken = s.copy()
    broken[5, 3] = np.nan
    assert lock_judge.judge(broken, c, HEAD, DT).failed == ("not_finite",)


def test_a_portafilter_hanging_in_midair_is_not_locked():
    s, c = _lock()
    s[-1250:, 3] = HEAD.centre[2] - 0.0005
    c[-1250:] = [[] for _ in range(1250)]
    v = lock_judge.judge(s, c, HEAD, DT)
    assert v.verdict == "FAIL" and "supported" in v.failed, v


def test_a_wide_excursion_through_the_hold_is_drift_even_if_it_ends_where_it_started():
    s, c = _lock()
    s[-1001:, 2] += 0.0009 * np.sin(np.linspace(0, 2 * np.pi, 1001))
    v = lock_judge.judge(s, c, HEAD, DT)
    assert v.verdict == "FAIL" and "settled" in v.failed, v


def test_an_invalid_sampling_interval_is_inconclusive():
    s, c = _lock()
    for bad in (float("inf"), float("nan"), 0.0, -DT, "x", None):
        v = lock_judge.judge(s, c, HEAD, bad)
        assert v.verdict == "INCONCLUSIVE" and v.failed == ("bad_interval",), (bad, v)


def test_malformed_contact_records_are_inconclusive():
    s, c = _lock()
    for bad in (None, [("head_gasket",)], [(1, "pf_rim0")], [("pf_rim0", None, 0, 0)], 5):
        broken = list(c)
        broken[-1] = bad
        v = lock_judge.judge(s, broken, HEAD, DT)
        assert v.verdict == "INCONCLUSIVE" and v.failed == ("malformed_contacts",), (bad, v)
