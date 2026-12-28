# SPDX-License-Identifier: Apache-2.0
"""The studio scene's named cameras (#60)."""
import os
import pathlib
import subprocess
import sys

import numpy as np

from cameras import CAMERAS, TOOL_POINT, WRIST, studio_spec
from expected import HOME, JOINTS, PICK


def posed(model, q):
    import mujoco

    data = mujoco.MjData(model)
    for joint, value in zip(JOINTS, q):
        data.qpos[model.joint(joint).qposadr[0]] = value
    mujoco.mj_kinematics(model, data)
    mujoco.mj_camlight(model, data)
    return data


def test_every_named_camera_is_in_the_model():
    import mujoco

    model = studio_spec().compile()
    names = {model.camera(i).name for i in range(model.ncam)}
    assert set(CAMERAS) <= names, set(CAMERAS) - names
    wrist = model.camera("wrist")
    assert model.cam_bodyid[wrist.id] == model.body("wrist_3_link").id
    closeup = model.camera("closeup")
    assert model.cam_mode[closeup.id] == mujoco.mjtCamLight.mjCAMLIGHT_TARGETBODY
    assert model.cam_targetbodyid[closeup.id] == model.body("wrist_3_link").id


def test_the_near_plane_and_the_shadow_range_follow_the_work_cell():
    # MuJoCo scales znear and shadowclip by the model extent.
    # A large decoration such as the backdrop would otherwise push the near plane into close views
    # and spread the shadow map over metres of empty floor.
    model = studio_spec().compile()
    near = model.stat.extent * model.vis.map.znear
    texel = model.stat.extent * model.vis.map.shadowclip / model.vis.quality.shadowsize
    assert near <= 0.010, f"near plane {near:.4f} m"
    assert texel <= 0.002, f"shadow texel {texel * 1000:.1f} mm"


ACNE = """
import mujoco
import numpy as np
from cameras import studio_spec
from expected import JOINTS, PICK
model = studio_spec().compile()
data = mujoco.MjData(model)
for joint, value in zip(JOINTS, PICK):
    data.qpos[model.joint(joint).qposadr[0]] = value
mujoco.mj_forward(model, data)
key = model.light("studio_key").id
with mujoco.Renderer(model, 1080, 1920) as r:
    r.update_scene(data, camera="hero")
    lit = r.render().astype(float)
    model.light_castshadow[key] = 0
    r.update_scene(data, camera="hero")
    flat = r.render().astype(float)
# The lower floor behind the table, where a short shadow range showed acne as a dotted pattern.
# The grain is read from the shadow term alone, lit minus unlit, so the floor tiles and the fence cancel out.
shade = (lit - flat)[250:480, 0:900]
print(float(np.abs(np.diff(shade, axis=1)).mean()), float(np.abs(lit - flat).mean()))
"""


def test_the_lower_floor_shows_no_shadow_acne_in_the_hero_view():
    import egl

    grain, shadow = map(float, egl.run(ACNE).split())
    # The work cell reads about 0.14 here; a shadow range of 5 m in its place reads about 1.4.
    assert grain < 0.5, f"mean neighbour difference {grain:.2f} in the shadow term on the lower floor"
    # Without this, a key light that casts no shadow at all would pass the grain bound.
    assert shadow > 1.0, f"the key light's shadows change the frame by only {shadow:.2f} per pixel"


def test_the_wrist_camera_rides_the_wrist():
    model = studio_spec().compile()
    cam, body = model.camera("wrist").id, model.body("wrist_3_link").id
    home, pick = posed(model, HOME), posed(model, PICK)
    assert np.linalg.norm(home.cam_xpos[cam] - pick.cam_xpos[cam]) > 0.1
    for data in (home, pick):
        offset = np.linalg.norm(data.cam_xpos[cam] - data.xpos[body])
        assert abs(offset - np.linalg.norm(WRIST["pos"])) < 1e-9


def test_the_wrist_camera_keeps_the_tool_point_in_view():
    model = studio_spec().compile()
    cam, body = model.camera("wrist").id, model.body("wrist_3_link").id
    half = np.radians(WRIST["fovy"]) / 2
    for q in (HOME, PICK):
        data = posed(model, q)
        point = data.xpos[body] + data.xmat[body].reshape(3, 3) @ np.array(TOOL_POINT)
        axis = -data.cam_xmat[cam].reshape(3, 3)[:, 2]  # A camera looks along its -z.
        ray = point - data.cam_xpos[cam]
        angle = np.arccos(np.dot(axis, ray) / np.linalg.norm(ray))
        assert angle < half / 4, np.degrees(angle)


RENDER = """
import sys
sys.path.insert(0, sys.argv[1])
import mujoco
import numpy as np
from cameras import CAMERAS, studio_spec
from expected import JOINTS, PICK
model = studio_spec().compile()
data = mujoco.MjData(model)
for joint, value in zip(JOINTS, PICK):
    data.qpos[model.joint(joint).qposadr[0]] = value
mujoco.mj_kinematics(model, data)
mujoco.mj_camlight(model, data)
with mujoco.Renderer(model, 240, 320) as r:
    for name in CAMERAS:
        r.update_scene(data, camera=name)
        frame = r.render()
        colors = len(np.unique(frame.reshape(-1, 3), axis=0))
        print(name, "colors", colors, "std", round(float(frame.std()), 1))
        assert colors > 10 and frame.std() > 10.0, name
    # hero is the free view the replay used before #60, written as a fixed camera.
    free = mujoco.MjvCamera()
    free.type = mujoco.mjtCamera.mjCAMERA_FREE
    free.lookat[:] = (-0.05, 0.22, 0.2)
    free.distance, free.azimuth, free.elevation = 1.75, -70.0, -24.0
    r.update_scene(data, camera=free)
    old = r.render().astype(float)
    r.update_scene(data, camera="hero")
    diff = float(np.abs(r.render().astype(float) - old).mean())
    print("hero against the former free view, mean abs diff", round(diff, 3))
    assert diff < 1.0, diff
"""


def test_each_named_camera_renders_a_varied_frame():
    # MUJOCO_GL is read when mujoco is imported, so the render runs in its own process.
    env = dict(os.environ, MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl")
    here = str(pathlib.Path(__file__).resolve().parent)
    r = subprocess.run([sys.executable, "-c", RENDER, here], env=env, capture_output=True, text=True, timeout=120)
    print(r.stdout)
    assert r.returncode == 0, r.stderr[-2000:]
