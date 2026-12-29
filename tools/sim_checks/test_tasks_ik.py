# SPDX-License-Identifier: Apache-2.0
"""The 2F-85 on the arm and the pinch-site IK (Stage 0 of the manipulation suite)."""
import numpy as np
import pytest

from cameras import studio_spec
from expected import HOME, JOINTS
from tasks import gripper, ik


@pytest.fixture(scope="module")
def model():
    spec = studio_spec()
    gripper.attach(spec)
    return spec.compile()


def _pinch(model, q):
    import mujoco

    data = mujoco.MjData(model)
    for joint, value in zip(JOINTS, q):
        data.qpos[model.joint(joint).qposadr[0]] = value
    mujoco.mj_kinematics(model, data)
    site = model.site(gripper.PINCH_SITE).id
    return data.site_xpos[site].copy(), data.site_xmat[site].reshape(3, 3).copy()


def test_attached_gripper_compiles_with_its_options(model):
    import mujoco

    assert model.actuator(gripper.ACTUATOR).ctrlrange.tolist() == [gripper.OPEN, gripper.CLOSED]
    assert model.site(gripper.PINCH_SITE).id >= 0
    assert model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC and model.opt.impratio == 10.0


@pytest.mark.parametrize("x", (-0.4, 0.0, 0.4))
@pytest.mark.parametrize("y", (0.3, 0.45, 0.6))
def test_ik_reaches_table_points_top_down(model, x, y):
    target, mat = np.array([x, y, 0.05]), ik.top_down(0.0)
    q = ik.solve(model, target, mat, HOME)
    pos, got = _pinch(model, q)
    assert np.linalg.norm(pos - target) < 1e-4
    assert np.linalg.norm(ik._rotation_error(got, mat)) < 1e-3
    for joint, value in zip(JOINTS, q):
        lo, hi = model.joint(joint).range
        assert lo <= value <= hi


def test_unreachable_target_raises(model):
    with pytest.raises(ik.Unreachable) as caught:
        ik.solve(model, np.array([1.5, 0.0, 0.05]), ik.top_down(0.0), HOME)
    assert caught.value.residual > 0.5


def test_the_last_update_is_checked_before_giving_up(model):
    import mujoco

    data = mujoco.MjData(model)
    adrs = [model.jnt_qposadr[model.joint(j).id] for j in JOINTS]
    data.qpos[adrs] = HOME
    mujoco.mj_kinematics(model, data)
    site = model.site(gripper.PINCH_SITE).id
    pos, mat = data.site_xpos[site].copy(), data.site_xmat[site].reshape(3, 3).copy()
    start = np.array(HOME, dtype=float)
    start[0] += 0.001
    q = ik.solve(model, pos, mat, start, iters=1)
    assert np.abs(np.array(q) - np.array(HOME)).max() < 1e-3
