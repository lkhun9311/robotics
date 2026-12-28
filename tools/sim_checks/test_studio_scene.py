# SPDX-License-Identifier: Apache-2.0
"""The studio scene changes appearance only (#59).

Both installed scenes include the same ur5e.xml.
The studio adds decoration with contact turned off and hides the collision floor the baseline shows.
"""
import os
import subprocess
import sys

import numpy as np

from kinematics import MUJOCO_VERSION, scene_path

ROLLOUT_S = 2.0


def load(name):
    import mujoco

    assert mujoco.mj_versionString() == MUJOCO_VERSION
    return mujoco.MjModel.from_xml_path(str(scene_path(name)))


def rollout(model):
    import mujoco

    data = mujoco.MjData(model)
    steps = round(ROLLOUT_S / model.opt.timestep)
    history = np.empty((steps, model.nq))
    for i in range(steps):
        mujoco.mj_step(model, data)
        history[i] = data.qpos
    return history


def test_studio_has_the_baseline_dynamics():
    base, studio = load("scene_baseline.xml"), load("scene_studio.xml")
    assert (studio.nq, studio.nv, studio.nu, studio.nbody) == (base.nq, base.nv, base.nu, base.nbody)
    assert studio.opt.timestep == base.opt.timestep
    for field in ("body_mass", "body_inertia", "body_ipos", "body_iquat", "body_pos", "body_quat"):
        assert np.array_equal(getattr(studio, field), getattr(base, field)), field


def test_a_passive_rollout_is_bit_identical():
    base, studio = rollout(load("scene_baseline.xml")), rollout(load("scene_studio.xml"))
    assert base.shape[0] == round(ROLLOUT_S / 0.002)
    assert base.tobytes() == studio.tobytes()
    # The arm sags under gravity with zero control, so the comparison covers motion and not a still pose.
    assert np.abs(base[-1] - base[0]).max() > 1e-3


def test_decoration_never_collides():
    import mujoco

    base, studio = load("scene_baseline.xml"), load("scene_studio.xml")
    floor_b, floor_s = base.geom("floor"), studio.geom("floor")
    for attr in ("type", "size", "pos", "quat", "contype", "conaffinity", "friction", "solref", "solimp"):
        assert np.array_equal(getattr(floor_s, attr), getattr(floor_b, attr)), attr
    world = [g for g in range(studio.ngeom) if studio.geom_bodyid[g] == 0 and g != floor_s.id]
    assert world, "the studio adds no decoration"
    for g in world:
        name = mujoco.mj_id2name(studio, mujoco.mjtObj.mjOBJ_GEOM, g)
        assert studio.geom_contype[g] == 0 and studio.geom_conaffinity[g] == 0, name


def test_the_overview_camera_matches_the_baseline():
    base, studio = load("scene_baseline.xml"), load("scene_studio.xml")
    ib, is_ = base.camera("overview").id, studio.camera("overview").id
    for field in ("cam_mode", "cam_pos", "cam_quat", "cam_fovy", "cam_resolution", "cam_projection",
                  "cam_intrinsic", "cam_sensorsize"):
        assert np.array_equal(getattr(studio, field)[is_], getattr(base, field)[ib]), field


RENDER = """
import sys
import mujoco
import numpy as np
model = mujoco.MjModel.from_xml_path(sys.argv[1])
assert (model.vis.global_.offwidth, model.vis.global_.offheight) == (1920, 1080)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
with mujoco.Renderer(model, 1080, 1920) as r:
    r.update_scene(data, camera="overview")
    frame = r.render()
assert frame.shape == (1080, 1920, 3), frame.shape
colors = len(np.unique(frame.reshape(-1, 3), axis=0))
print("colors", colors, "std", float(frame.std()))
assert colors > 1000 and frame.std() > 10.0
"""


def test_studio_renders_a_full_hd_frame_offscreen():
    # MUJOCO_GL is read when mujoco is imported, so the render runs in its own process.
    # PyOpenGL refuses a platform that disagrees with MUJOCO_GL, so both are set.
    env = dict(os.environ, MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl")
    r = subprocess.run([sys.executable, "-c", RENDER, str(scene_path("scene_studio.xml"))],
                       env=env, capture_output=True, text=True, timeout=120)
    print(r.stdout)
    assert r.returncode == 0, r.stderr[-2000:]
