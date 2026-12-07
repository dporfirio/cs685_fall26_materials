#!/usr/bin/env python3

"""ROS Stretch driver for the packaged large-house MuJoCo scenes."""

import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import mujoco
import robocasa
import robosuite
import stretch_mujoco
import stretch_mujoco.stretch_mujoco_simulator as simulator
import stretch_mujoco_driver.stretch_mujoco_driver as driver
from stretch_mujoco.enums.actuators import Actuators
from stretch_mujoco.mujoco_server import MujocoServer
from stretch_mujoco.mujoco_server_passive import MujocoServerPassive


PACKAGE_NAME = "cs685_fall26_materials"
HEAD_ACTUATORS = ("head_pan", "head_tilt")


def _start_head_angles(model):
    angles = {}
    for actuator in HEAD_ACTUATORS:
        argument = f"start_{actuator}"
        value = os.environ.get(f"CS685_{argument.upper()}", "model")
        if value == "model":
            continue
        lower, upper = model.joint(f"joint_{actuator}").range
        error = f"{argument} must be an angle between {lower:g} and {upper:g} radians or 'model'"
        try:
            angle = float(value)
        except ValueError:
            raise ValueError(error) from None
        if not lower <= angle <= upper:
            raise ValueError(error)
        angles[actuator] = angle
    return angles


class _InitialHeadPose:
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._startup_head_targets = _start_head_angles(self.mjmodel)
        for actuator, angle in self._startup_head_targets.items():
            self.mjdata.joint(f"joint_{actuator}").qpos[0] = angle
            self.mjdata.actuator(actuator).ctrl[0] = angle
        mujoco.mj_forward(self.mjmodel, self.mjdata)

    def push_command(self, command):
        keyframe = command.keyframe
        starting_home = (
            self._startup_head_targets
            and keyframe is not None
            and keyframe.trigger
            and keyframe.name == "home"
        )
        super().push_command(command)
        if starting_home:
            # Stretch sends home at startup. Keep the initial head targets for
            # that command so later calls to home can use the model's keyframe.
            for actuator, angle in self._startup_head_targets.items():
                self.mjdata.actuator(actuator).ctrl[0] = angle
            self._startup_head_targets.clear()


class _HeadlessServer(_InitialHeadPose, MujocoServer):
    pass


class _PassiveViewerServer(_InitialHeadPose, MujocoServerPassive):
    pass


class _LargeHouseSimulator(simulator.StretchMujocoSimulator):
    def wait_while_is_moving(self, actuator, *args, **kwargs):
        if isinstance(actuator, str):
            actuator = Actuators[actuator]
        # The ROS trajectory server checks both wheels even for arm-only goals.
        # MuJoCo's position-based wait does not support wheel velocity actuators.
        if actuator in (Actuators.left_wheel_vel, Actuators.right_wheel_vel):
            return True
        return super().wait_while_is_moving(actuator, *args, **kwargs)


def _package_directory(module) -> Path:
    return Path(module.__file__).resolve().parent


def _resolve_asset_path(path: str, scene_directory: Path) -> str:
    """Resolve assets from this installation or beside the packaged scene."""
    mappings = (
        ("robocasa/", "/third_party/robocasa/robocasa/", robocasa),
        ("robosuite/", "/third_party/robosuite/robosuite/", robosuite),
        ("stretch_mujoco/", "/stretch_mujoco/stretch_mujoco/", stretch_mujoco),
    )
    for prefix, exporter_marker, module in mappings:
        if path.startswith(prefix):
            return str(_package_directory(module) / path.removeprefix(prefix))
        if exporter_marker in path:
            return str(_package_directory(module) / path.split(exporter_marker, 1)[1])
    return str(scene_directory / path)


def _read_scene_xml(scene_path: Path) -> ET.Element:
    root = ET.parse(scene_path).getroot()
    for element in root.iter():
        for attribute in ("file", "assetdir"):
            asset_path = element.get(attribute)
            if asset_path:
                element.set(attribute, _resolve_asset_path(asset_path, scene_path.parent))

    # Expand packaged scene fragments so their asset paths are resolved too.
    # MuJoCo handles the external Stretch model include itself.
    for parent in list(root.iter()):
        for index, element in reversed(list(enumerate(parent))):
            if element.tag == "include":
                include_path = Path(element.attrib["file"])
                if include_path.parent == scene_path.parent:
                    parent[index:index + 1] = _read_scene_xml(include_path)
    return root


def _apply_start_lift(model):
    """Override the lift only when requested by the launching process."""
    fraction = os.environ.get("CS685_START_LIFT_FRACTION")
    if fraction is None:
        return
    fraction = float(fraction)
    if not math.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
        raise ValueError("start_lift_fraction must be a finite number between 0 and 1")
    lift = model.joint("joint_lift")
    lower, upper = lift.range
    position = lower + fraction * (upper - lower)
    qpos_address = int(lift.qposadr[0])
    # For a slide joint, qpos0 is also its kinematic reference. Compensate
    # the body offset so changing the initial coordinate preserves the
    # physical meaning of every lift position (including its limits).
    body_id = int(lift.bodyid[0])
    axis_in_parent = lift.axis.copy()
    mujoco.mju_rotVecQuat(axis_in_parent, lift.axis, model.body_quat[body_id])
    delta = position - model.qpos0[qpos_address]
    for axis in range(3):
        model.body_pos[body_id, axis] += axis_in_parent[axis] * delta
    model.qpos0[qpos_address] = position
    # Simulator.start() calls home(); retain the requested lift target there.
    actuator_id = int(model.actuator("lift").id)
    model.keyframe("home").ctrl[actuator_id] = position


def _load_large_house_model():
    scene = os.environ.get("CS685_HOUSE_SCENE", "large_house")
    if scene not in ("large_house", "new_large_house"):
        raise ValueError(f"Unknown house scene: {scene}")
    if scene == "large_house" and os.environ.get("CS685_LARGE_HOUSE_MINIMAL") == "true":
        scene = "large_house_minimal"
    scene_path = (
        Path(get_package_share_directory(PACKAGE_NAME))
        / "casas"
        / "large_house"
        / f"{scene}.xml"
    )
    xml = ET.tostring(_read_scene_xml(scene_path), encoding="unicode")
    model = mujoco.MjModel.from_xml_string(xml)
    base = model.body("base_link")
    joint_id = int(base.jntadr[0])
    if joint_id < 0 or model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("Expected base_link to have a free joint")
    qpos_address = int(model.jnt_qposadr[joint_id])
    start_x = float(os.environ.get("CS685_START_X", "3.04"))
    start_y = float(os.environ.get("CS685_START_Y", "-3.0"))
    start_yaw = os.environ.get("CS685_START_YAW", "model")
    if not all(math.isfinite(value) for value in (start_x, start_y)):
        raise ValueError("start_x and start_y must be finite numbers")
    model.qpos0[qpos_address : qpos_address + 2] = [start_x, start_y]
    # Preserve the large house's original +Y heading for start_yaw:=model.
    yaw = math.pi / 2 if start_yaw == "model" else float(start_yaw)
    if not math.isfinite(yaw):
        raise ValueError("start_yaw must be a finite angle in radians or 'model'")
    # Replace yaw while retaining the model's roll and pitch.
    quaternion = model.qpos0[qpos_address + 3 : qpos_address + 7]
    w, x, y, z = quaternion
    original_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    half_delta = (yaw - original_yaw) / 2
    c, s = math.cos(half_delta), math.sin(half_delta)
    quaternion[:] = [c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w]
    _apply_start_lift(model)
    _start_head_angles(model)  # Validate the launch values before starting the simulator process.
    return model, xml, {}


def main():
    driver.model_generation_wizard = lambda **_: _load_large_house_model()
    driver.StretchMujocoSimulator = _LargeHouseSimulator
    if any(
        os.environ.get(f"CS685_START_{actuator.upper()}", "model") != "model"
        for actuator in HEAD_ACTUATORS
    ):
        simulator.MujocoServer = _HeadlessServer
        simulator.MujocoServerPassive = _PassiveViewerServer
    driver.main()


if __name__ == "__main__":
    main()
