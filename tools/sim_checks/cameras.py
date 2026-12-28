# SPDX-License-Identifier: Apache-2.0
"""Named cameras of the studio scene (#60).

scene_studio.xml declares overview, hero, side, top and closeup.
The wrist camera is added here, because its parent wrist_3_link is defined in the pinned ur5e.xml.
"""
from kinematics import scene_path

CAMERAS = ("overview", "hero", "side", "top", "wrist", "closeup")
# Where a grasped object sits: on the tool axis (+y of wrist_3_link), 0.045 m beyond attachment_site at y=0.1.
TOOL_POINT = (0.0, 0.145, 0.0)
# Behind and above the flange, aimed at TOOL_POINT, so the object in the jaw stays in view through the carry.
WRIST = {"pos": [0.0, 0.04, 0.1], "xyaxes": [1.0, 0.0, 0.0, 0.0, 0.690, 0.724], "fovy": 75.0}


def studio_spec():
    """The studio scene as an MjSpec, with the wrist camera attached to wrist_3_link."""
    import mujoco

    spec = mujoco.MjSpec.from_file(str(scene_path("scene_studio.xml")))
    spec.body("wrist_3_link").add_camera(name="wrist", **WRIST)
    return spec
