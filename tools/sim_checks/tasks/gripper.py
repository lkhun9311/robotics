# SPDX-License-Identifier: Apache-2.0
"""The Menagerie Robotiq 2F-85 on the UR5e's attachment_site."""
import pathlib

PREFIX = "gripper/"
ACTUATOR = PREFIX + "fingers_actuator"
PINCH_SITE = PREFIX + "pinch"
OPEN = 0.0
CLOSED = 255.0


def model_path():
    """The installed 2f85.xml (share/ur5e_description/mjcf/robotiq_2f85)."""
    from ament_index_python.packages import get_package_share_directory

    return pathlib.Path(get_package_share_directory("ur5e_description")) / "mjcf" / "robotiq_2f85" / "2f85.xml"


def attach(spec):
    """Attaches the 2F-85 at attachment_site and gives the scene the gripper's own contact options.

    Attaching keeps the parent's options, so cone and impratio are set on the parent first.
    The 2F-85's pads hold objects through friction, which its authors tuned for an elliptic cone and impratio 10.
    """
    import mujoco

    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    child = mujoco.MjSpec.from_file(str(model_path()))
    spec.attach(child, prefix=PREFIX, site=spec.site("attachment_site"))


def is_gripper_geom(model, geom_id):
    """True for every geom of the gripper: pads, fingers, linkage and body."""
    body = model.geom_bodyid[geom_id]
    return model.body(body).name.startswith(PREFIX)


# On the 2F-85 base, beside the fingers, aimed at the pinch site 0.145 m along the base's z axis.
WRIST = {"pos": [0.0, -0.07, 0.04], "xyaxes": [1.0, 0.0, 0.0, 0.0, -0.8321, 0.5547], "fovy": 70.0}


def task_spec():
    """The studio scene with the 2F-85 attached, for a task to add its objects to.

    The studio's wrist camera looks past the flange at an empty tool point; with the gripper on, it is remounted on
    the gripper base so the grasped object stays in view.
    """
    from cameras import studio_spec

    spec = studio_spec()
    attach(spec)
    spec.delete(spec.camera("wrist"))
    spec.body(PREFIX + "base").add_camera(name="wrist", **WRIST)
    return spec
