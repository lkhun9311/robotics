# SPDX-License-Identifier: Apache-2.0
"""Named cameras of the studio scene (#60).

scene_studio.xml declares hero, side, top and closeup.
The wrist camera is added here, because its parent wrist_3_link is defined in the pinned ur5e.xml.
"""
from kinematics import scene_path

CAMERAS = ("hero", "side", "top", "wrist", "closeup")
# Behind and above the tool flange (attachment_site sits at y=0.1 in wrist_3_link), tilted 25 degrees down
# from the tool axis, so it sees the work surface ahead of the tool rather than its own shadow below it.
# The flange itself is out of frame.
WRIST = {"pos": [0.0, 0.04, 0.1], "xyaxes": [1.0, 0.0, 0.0, 0.0, 0.423, 0.906], "fovy": 75.0}


def studio_spec():
    """The studio scene as an MjSpec, with the wrist camera attached to wrist_3_link."""
    import mujoco

    spec = mujoco.MjSpec.from_file(str(scene_path("scene_studio.xml")))
    spec.body("wrist_3_link").add_camera(name="wrist", **WRIST)
    return spec
