# SPDX-License-Identifier: Apache-2.0
"""The block task (#71): the nominal script, the negative controls, the judge on made-up streams and the README table."""
import pathlib

import numpy as np
import pytest

import block_judge
import block_task
from block_judge import Zone, judge

README = pathlib.Path(__file__).resolve().parents[2] / "README.md"


def test_the_jaw_axis_is_the_one_the_starts_are_measured_from():
    import mujoco

    model = block_task.build()
    data = mujoco.MjData(model)
    for joint, value in zip(block_task.JOINTS, block_task.PICK):
        data.qpos[model.joint(joint).qposadr[0]] = value
    mujoco.mj_kinematics(model, data)
    axis = data.xmat[model.body("jaw").id].reshape(3, 3)[:, 0]
    assert np.allclose(axis[:2], block_task.JAW_AXIS, atol=1e-3) and abs(axis[2]) < 1e-3
    assert abs(np.degrees(np.arctan2(axis[1], axis[0])) - block_task.JAW_YAW_DEG) < 0.1


def test_the_nominal_start_passes_without_a_pose_write():
    v = block_task.attempt()
    assert v.verdict == "PASS", (v.failed, v.metrics)
    assert v.metrics["pose_writes"] == 0
    assert v.metrics["max_lift_m"] > block_judge.LIFT_M


@pytest.mark.parametrize("name", sorted(block_task.CONTROLS))
def test_each_negative_control_fails_on_its_condition(name):
    v = block_task.control(name)
    expected = block_task.CONTROLS[name][1]
    assert v.verdict == "FAIL" and expected <= set(v.failed), (v.verdict, v.failed, v.metrics)


def test_the_slow_pose_write_is_caught_by_the_write_count_not_the_jump_bound():
    v = block_task.control("slow_pose_write")
    # Without the write count the run would PASS: the creep keeps the block in the jaw and it lands in the zone.
    assert v.failed == ("no_pose_write",), (v.failed, v.metrics)
    assert v.metrics["pose_writes"] > 0
    assert v.metrics["max_speed_mps"] < block_judge.MAX_SPEED


def test_readme_block_table_is_what_the_sweep_gives_now():
    text = README.read_text(encoding="utf-8")
    assert block_task.readme_block(text) == block_task.table(block_task.sweep()), (
        "README.md's block task table differs: python3 tools/evidence/block_sweep.py --write-readme")


# Made-up streams for the judge, at 500 Hz.
DT = 0.002
ZONE = Zone(0.5, 0.0, 0.06)
REST_Z = 0.025


def stream(path):
    """Samples (t, x, y, z, 1, 0, 0, 0) along a list of (seconds, x, y, z) legs, starting at rest at the origin."""
    rows, pos, t = [], np.array([0.0, 0.0, REST_Z]), 0.0
    rows.append((t, *pos, 1.0, 0.0, 0.0, 0.0))
    for seconds, *end in path:
        start, n = pos.copy(), int(round(seconds / DT))
        for i in range(1, n + 1):
            t += DT
            pos = start + (np.array(end) - start) * i / n
            rows.append((t, *pos, 1.0, 0.0, 0.0, 0.0))
    return np.array(rows)


GOOD = [(0.4, 0, 0, REST_Z), (0.5, 0, 0, 0.2), (1.0, 0, 0, 0.2), (1.0, 0.5, 0, 0.2), (0.5, 0.5, 0, REST_Z),
        (1.0, 0.5, 0, REST_Z)]


def test_judge_passes_a_clean_stream_and_a_quaternion_sign_flip():
    assert judge(stream(GOOD), ZONE, 0).verdict == "PASS"
    s = stream(GOOD)
    s[len(s) // 2:, 4:8] *= -1  # q and -q are the same orientation.
    assert judge(s, ZONE, 0).verdict == "PASS"


def test_judge_fails_a_hold_interrupted_just_before_half_a_second():
    # Two lifts of about 0.44 s each, apart by a low carry below the lift height: 0.88 s lifted, never 0.5 s at once.
    low = REST_Z + 0.01
    path = [(0.4, 0, 0, REST_Z), (0.1, 0, 0, 0.2), (0.3, 0, 0, 0.2), (0.1, 0, 0, low), (1.0, 0.5, 0, low),
            (0.1, 0.5, 0, 0.2), (0.3, 0.5, 0, 0.2), (0.1, 0.5, 0, REST_Z), (1.0, 0.5, 0, REST_Z)]
    v = judge(stream(path), ZONE, 0)
    assert v.verdict == "FAIL" and v.failed == ("held",), v.failed


def test_judge_counts_a_hold_from_the_first_to_the_last_lifted_sample():
    hold = int(round(block_judge.HOLD_S / DT))
    for samples, held in ((hold, False), (hold + 1, True)):
        s = stream(GOOD)
        s[:, 3] = REST_Z
        s[400:400 + samples, 3] = REST_Z + 0.1
        assert ("held" not in judge(s, ZONE, 0).failed) is held, samples


def test_judge_fails_a_block_spinning_in_place_at_the_end():
    s = stream(GOOD)
    tail = int(round(block_judge.SETTLE_S / DT))
    angle = np.linspace(0.0, 1.0, tail)  # 2 rad/s about z.
    s[-tail:, 4], s[-tail:, 7] = np.cos(angle / 2), np.sin(angle / 2)
    v = judge(s, ZONE, 0)
    assert v.verdict == "FAIL" and v.failed == ("settled",), v.failed


def test_judge_accepts_a_fast_physical_impact_but_not_a_jump():
    s = stream(GOOD)
    k = len(s) // 2
    s[k:, 3] -= 3.0 * DT  # One 3 m/s step, as a dropped block can make.
    assert "no_pose_write" not in judge(s, ZONE, 0).failed
    s = stream(GOOD)
    s[k:, 1] += 0.05  # 25 m/s in one sample.
    assert "no_pose_write" in judge(s, ZONE, 0).failed


def test_judge_fails_any_logged_write():
    v = judge(stream(GOOD), ZONE, 1)
    assert v.verdict == "FAIL" and v.failed == ("no_pose_write",)


@pytest.mark.parametrize("case", ["uneven", "duplicate_time", "nan", "short", "coarse", "moving_at_start",
                                  "moved_at_the_end_of_the_lead_in", "turning_at_start", "not_unit_quaternion",
                                  "malformed"])
def test_judge_is_inconclusive_when_the_stream_cannot_be_judged(case):
    s = stream(GOOD)
    if case == "uneven":
        s = np.delete(s, len(s) // 3, axis=0)
    elif case == "nan":
        s[10, 2] = np.nan
    elif case == "short":
        s = s[:100]
    elif case == "moving_at_start":
        s = stream([(0.4, 0.01, 0, REST_Z)] + GOOD[1:])
    elif case == "duplicate_time":
        s = np.insert(s, len(s) // 3, s[len(s) // 3], axis=0)
    elif case == "coarse":
        s = s[::250]
    elif case == "moved_at_the_end_of_the_lead_in":
        s[int(round(block_judge.PRE_S / DT)), 1] += 0.002
    elif case == "turning_at_start":
        angle = np.linspace(0.0, 0.1, int(round(block_judge.PRE_S / DT)) + 1)
        s[:len(angle), 4], s[:len(angle), 7] = np.cos(angle / 2), np.sin(angle / 2)
    elif case == "not_unit_quaternion":
        s[:, 4:8] *= 0.5
    elif case == "malformed":
        s = s[:, :7]
    assert judge(s, ZONE, 0).verdict == "INCONCLUSIVE"
