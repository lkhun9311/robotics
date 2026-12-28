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


WRIST_GRASP = """
import mujoco
import block_task
model = block_task.build()
grasp = {}
real_step = mujoco.mj_step
def step(m, d):
    real_step(m, d)
    if "qpos" not in grasp and d.time >= block_task.GRASP_VIEW_S:
        grasp["qpos"] = d.qpos.copy()
mujoco.mj_step = step
block_task.run(model)
mujoco.mj_step = real_step
data = mujoco.MjData(model)
data.qpos[:] = grasp["qpos"]
mujoco.mj_forward(model, data)
geom = model.body_geomadr[model.body("block").id]
def cube_pixels():
    with mujoco.Renderer(model, 480, 640) as r:
        r.enable_segmentation_rendering()
        r.update_scene(data, camera="wrist")
        seg = r.render()
    return int(((seg[..., 0] == geom) & (seg[..., 1] == mujoco.mjtObj.mjOBJ_GEOM)).sum())
seen = cube_pixels()
model.vis.map.znear = 0.001 / model.stat.extent  # A 1 mm near plane cuts nothing at this range.
print(seen, cube_pixels())
"""


def test_the_wrist_camera_sees_the_whole_cube_at_the_grasp():
    import egl

    seen, whole = map(int, egl.run(WRIST_GRASP).split())
    assert whole > 5000, whole
    assert seen >= 0.99 * whole, (seen, whole)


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


def test_the_observer_cannot_change_the_run():
    def meddle(t, qpos, ctrl):
        qpos[:] = 0.0
        ctrl[:] = 0.0

    plain = block_task.run(block_task.build())
    meddled = block_task.run(block_task.build(), observe=meddle)
    assert np.array_equal(plain.stream, meddled.stream) and meddled.pose_writes == 0


def test_each_phase_label_names_its_script_row():
    assert len(block_task.PHASES) == len(block_task.SCRIPT)
    starts = np.cumsum([0.0] + [seconds for _, _, seconds in block_task.SCRIPT])
    for i, (label, (target, grip, _)) in enumerate(zip(block_task.PHASES, block_task.SCRIPT)):
        assert block_task.phase_at(starts[i]) == label
        assert block_task.phase_at(starts[i + 1] - 1e-6) == label
        previous = block_task.SCRIPT[i - 1][1] if i else block_task.OPEN
        if label == "close the jaw":
            assert (target, previous, grip) == (None, block_task.OPEN, block_task.CLOSED)
        if label == "open the jaw":
            assert (target, previous, grip) == (None, block_task.CLOSED, block_task.OPEN)
    assert block_task.phase_at(starts[-1] + 1.0) == block_task.PHASES[-1]


def test_the_block_rises_under_lift_and_falls_under_lower():
    run = block_task.run(block_task.build())
    t, z = run.stream[:, 0], run.stream[:, 3]
    phases = np.array([block_task.phase_at(x - run.dt / 2) for x in t[1:]])
    rise = np.diff(z)
    assert rise[phases == "lift"].sum() > 0.1
    assert rise[phases == "lower"].sum() < -0.1


def test_the_observer_sees_every_physics_step_of_the_judged_run():
    model = block_task.build()
    adr = model.joint("block").qposadr[0]
    seen = []
    run = block_task.run(model, observe=lambda t, qpos, ctrl: seen.append((t, *qpos[adr:adr + 7])))
    # The stream's first row is the pose before the first step.
    assert np.array_equal(np.array(seen), run.stream[1:])


def test_no_prop_of_the_work_cell_meets_the_arm_the_jaw_or_the_block():
    # The props have contact turned off, so the physics would not notice the arm or the block passing through one.
    # The nominal run is simulated as it is, and every 10th step is checked again with contact on for every geom.
    # It is turned on in the spec, because the compiler leaves geoms without contact out of the world's collision tree.
    import mujoco

    states = []
    block_task.run(block_task.build(), observe=lambda t, qpos, ctrl: states.append(qpos))
    spec = block_task.build_spec()
    for geom in spec.geoms:
        geom.contype, geom.conaffinity = 1, 1
    model = spec.compile()
    root = model.body("wrist_3_link").rootid[0]
    moving = {g for g in range(model.ngeom) if model.body_rootid[model.geom_bodyid[g]] in (root, model.body("block").id)}
    props = {g for g in range(model.ngeom) if model.geom_bodyid[g] == 0} - {model.geom("floor").id, model.geom("zone").id}
    assert len(props) > 100 and model.geom("block").id in moving
    # The drawn table top is flush with the contact floor, so the block's soft contact with that floor shows here too.
    # That pair is left out only while the top's upper face is exactly at the floor's height.
    top = model.geom("studio_table_top").id
    assert model.geom_type[top] == mujoco.mjtGeom.mjGEOM_BOX and not model.geom_quat[top][1:].any()
    assert abs(model.geom_pos[top][2] + model.geom_size[top][2] - model.geom_pos[model.geom("floor").id][2]) < 1e-9
    resting = {model.geom("block").id, top}
    data = mujoco.MjData(model)
    hits = {}
    for qpos in states[::10]:
        data.qpos[:] = qpos
        mujoco.mj_forward(model, data)
        for c in data.contact[:data.ncon]:
            pair = {c.geom1, c.geom2}
            if pair == resting:
                continue
            if c.dist < -DEPTH and pair & moving and pair & props:
                key = tuple(sorted(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or str(g) for g in pair))
                hits[key] = min(hits.get(key, 0.0), c.dist)
    assert not hits, sorted(hits.items())


# Deeper than this counts as passing through a prop.
DEPTH = 1e-4


def test_judge_passes_a_clean_stream_and_a_quaternion_sign_flip():
    assert judge(stream(GOOD), ZONE, 0, DT).verdict == "PASS"
    s = stream(GOOD)
    s[len(s) // 2:, 4:8] *= -1  # q and -q are the same orientation.
    assert judge(s, ZONE, 0, DT).verdict == "PASS"


def test_judge_fails_a_hold_interrupted_just_before_half_a_second():
    # Two lifts of about 0.44 s each, apart by a low carry below the lift height: 0.88 s lifted, never 0.5 s at once.
    low = REST_Z + 0.01
    path = [(0.4, 0, 0, REST_Z), (0.1, 0, 0, 0.2), (0.3, 0, 0, 0.2), (0.1, 0, 0, low), (1.0, 0.5, 0, low),
            (0.1, 0.5, 0, 0.2), (0.3, 0.5, 0, 0.2), (0.1, 0.5, 0, REST_Z), (1.0, 0.5, 0, REST_Z)]
    v = judge(stream(path), ZONE, 0, DT)
    assert v.verdict == "FAIL" and v.failed == ("held",), v.failed


def test_judge_counts_a_hold_from_the_first_to_the_last_lifted_sample():
    hold = int(round(block_judge.HOLD_S / DT))
    for samples, held in ((hold, False), (hold + 1, True)):
        s = stream(GOOD)
        s[:, 3] = REST_Z
        s[400:400 + samples, 3] = REST_Z + 0.1
        assert ("held" not in judge(s, ZONE, 0, DT).failed) is held, samples


def test_judge_counts_a_lift_of_exactly_the_threshold():
    s = stream(GOOD)
    s[:, 3] = np.minimum(s[:, 3], 0.075)  # Written as a literal: 0.025 + 0.05 rounds just above it.
    v = judge(s, ZONE, 0, DT)
    assert "lifted" not in v.failed and "held" not in v.failed, v.failed


def test_judge_settle_window_spans_the_whole_half_second_at_any_spacing():
    dt = 0.007  # round(0.5 / 0.007) would give 71 intervals, 0.497s.
    t = np.arange(0.0, 6.0, dt)
    s = np.zeros((len(t), 8))
    s[:, 0], s[:, 4] = t, 1.0
    s[:, 3] = REST_Z
    lift = (t > 1.0) & (t < 3.0)
    s[lift, 3] = REST_Z + 0.1  # A jump, so no_pose_write fails too; only "settled" is asserted.
    s[t >= 3.0, 1] = ZONE.x
    last = len(t) - 1
    k = last - int(np.ceil(0.5 / dt))  # The interval that ends 0.497s before the last sample.
    s[:k + 1, 1] = np.where(t[:k + 1] >= 3.0, ZONE.x - 0.001, s[:k + 1, 1])
    assert "settled" in judge(s, ZONE, 0, dt).failed


def test_judge_does_not_read_rotation_into_a_constant_near_unit_quaternion():
    s = stream(GOOD)
    s[:, 4:8] = (1.0 - 5e-7, 0.0, 0.0, 0.0)
    assert judge(s, ZONE, 0, DT).verdict == "PASS"


def test_judge_fails_a_block_spinning_in_place_at_the_end():
    s = stream(GOOD)
    tail = int(round(block_judge.SETTLE_S / DT))
    angle = np.linspace(0.0, 1.0, tail)  # 2 rad/s about z.
    s[-tail:, 4], s[-tail:, 7] = np.cos(angle / 2), np.sin(angle / 2)
    v = judge(s, ZONE, 0, DT)
    assert v.verdict == "FAIL" and v.failed == ("settled",), v.failed


def test_judge_accepts_a_fast_physical_impact_but_not_a_jump():
    s = stream(GOOD)
    k = len(s) // 2
    s[k:, 3] -= 3.0 * DT  # One 3 m/s step, as a dropped block can make.
    assert "no_pose_write" not in judge(s, ZONE, 0, DT).failed
    s = stream(GOOD)
    s[k:, 1] += 0.05  # 25 m/s in one sample.
    assert "no_pose_write" in judge(s, ZONE, 0, DT).failed


def test_judge_fails_any_logged_write():
    v = judge(stream(GOOD), ZONE, 1, DT)
    assert v.verdict == "FAIL" and v.failed == ("no_pose_write",)


@pytest.mark.parametrize("case", ["uneven", "duplicate_time", "nan", "short", "coarse", "moving_at_start",
                                  "moved_at_the_end_of_the_lead_in", "turning_at_start", "not_unit_quaternion",
                                  "malformed", "ragged", "every_other_sample", "masked"])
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
    elif case == "ragged":
        s = s.tolist()
        s[50] = s[50][:7]
    elif case == "malformed":
        s = s[:, :7]
    elif case == "every_other_sample":
        # Evenly spaced at 4 ms, but every other 2 ms physics step is missing.
        s = s[::2]
    elif case == "masked":
        s = np.ma.masked_array(s)
        s[10, 2] = np.ma.masked
    assert judge(s, ZONE, 0, DT).verdict == "INCONCLUSIVE"


def test_hold_time_is_measured_from_the_lifted_samples_timestamps():
    s = stream([(2.0, 0, 0, REST_Z)])
    s[1:, 0] -= 1e-9  # The first interval is 1 ns short; every later interval is exact.
    s[400:651, 3] = REST_Z + block_judge.LIFT_M  # 250 intervals: exactly HOLD_S by the timestamps.
    v = judge(s, ZONE, 0, DT)
    assert v.verdict != "INCONCLUSIVE", v.failed
    assert "held" not in v.failed, v.metrics


def test_speed_is_measured_over_each_interval_not_the_first():
    s = stream(GOOD)
    s[1:, 0] += 1e-9  # A 1 ns longer first interval must not slow every later step.
    s[900:, 2] += block_judge.MAX_SPEED * DT + 1e-9  # One step just faster than MAX_SPEED.
    v = judge(s, ZONE, 0, DT)
    assert "no_pose_write" in v.failed, v.metrics
