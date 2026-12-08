# SPDX-License-Identifier: Apache-2.0
"""robot_bringup/config/bpath_controllers.yaml against the arm's URDF (R5-7).

The controller admits a trajectory only inside position_min/position_max; the hardware's guard
refuses outside the URDF's position command min/max.
The two must be the same bounds, joint by joint, in the controller's joint order, or one layer
refuses what the other admitted.
The URDF is expanded with xacro, so a per-joint override in the xacro is seen too.
"""
from pathlib import Path

import xacro
import xml.etree.ElementTree as ET
import yaml

CONFIG = Path(__file__).resolve().parents[3] / "src" / "robot_bringup" / "config"
YAML = CONFIG / "bpath_controllers.yaml"
XACRO = CONFIG / "arm_hw.urdf.xacro"


def _controller():
    return yaml.safe_load(YAML.read_text(encoding="utf-8"))["permit_trajectory_controller"][
        "ros__parameters"]


def _urdf_bounds(text=None):
    if text is None:
        text = xacro.process_file(str(XACRO), mappings={"plugin": "arm_hw/DirectArmHw"}).toxml()
    root = ET.fromstring(text)
    control = root.find("ros2_control")
    bounds = {}
    for joint in control.findall("joint"):
        for command in joint.findall("command_interface"):
            if command.get("name") != "position":
                continue
            params = {p.get("name"): float(p.text) for p in command.findall("param")}
            bounds[joint.get("name")] = (params["min"], params["max"])
    return [j.get("name") for j in control.findall("joint")], bounds


def _mismatches(params, joints, bounds):
    out = []
    if params["joints"] != joints:
        out.append(f"joints {params['joints']} != URDF order {joints}")
    for k, name in enumerate(params["joints"]):
        if name not in bounds:
            out.append(f"{name}: no position command interface in the URDF")
            continue
        low, high = bounds[name]
        if params["position_min"][k] != low or params["position_max"][k] != high:
            out.append(f"{name}: yaml [{params['position_min'][k]}, {params['position_max'][k]}]"
                       f" != URDF [{low}, {high}]")
    return out


def test_yaml_bounds_equal_urdf_command_limits():
    params = _controller()
    joints, bounds = _urdf_bounds()
    assert len(joints) == 6
    assert len(params["position_min"]) == len(params["position_max"]) == 6
    assert _mismatches(params, joints, bounds) == []


def test_controller_values_are_the_plan_values():
    params = _controller()
    assert params["type"] == "permit_trajectory_controller/PermitTrajectoryController"
    assert params["update_rate"] == 100
    assert params["v_max"] == 1.0 and params["a_max"] == 10.0
    assert params["continuity_tol"] == 0.001 and params["goal_tol"] == 0.01
    manager = yaml.safe_load(YAML.read_text(encoding="utf-8"))["controller_manager"]
    assert manager["ros__parameters"]["update_rate"] == 100
    # The controller manager does not clamp the command itself (pinned, not left to the default).
    assert manager["ros__parameters"]["enforce_command_limits"] is False
    # The type where loading by name looks it up, the same as the spawner's copy (#45).
    assert manager["ros__parameters"]["permit_trajectory_controller"] == {"type": params["type"]}
    # Every value the controller types as a double is written as one.
    for key in ("v_max", "a_max", "continuity_tol", "goal_tol"):
        assert type(params[key]) is float, key
    for key in ("position_min", "position_max"):
        assert all(type(v) is float for v in params[key]), key


def test_a_joint_whose_urdf_limit_differs_is_reported():
    params = _controller()
    text = xacro.process_file(str(XACRO), mappings={"plugin": "arm_hw/DirectArmHw"}).toxml()
    root = ET.fromstring(text)
    elbow = next(j for j in root.find("ros2_control").findall("joint")
                 if j.get("name") == "elbow_joint")
    for p in elbow.find("command_interface").findall("param"):
        if p.get("name") == "max":
            p.text = "3.14"
    joints, bounds = _urdf_bounds(ET.tostring(root, encoding="unicode"))
    problems = _mismatches(params, joints, bounds)
    assert len(problems) == 1 and problems[0].startswith("elbow_joint"), problems


def test_joint_order_is_checked():
    params = dict(_controller())
    order = list(params["joints"])
    order[0], order[1] = order[1], order[0]
    params["joints"] = order
    joints, bounds = _urdf_bounds()
    assert any("URDF order" in p for p in _mismatches(params, joints, bounds))
