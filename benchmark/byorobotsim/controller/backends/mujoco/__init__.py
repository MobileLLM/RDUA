"""MuJoCo kinematic planning on independent, observation-populated state."""

from __future__ import annotations

from typing import Any

import numpy as np


def planning_metadata(env: Any) -> dict[str, Any]:
    """Copy static scene geometry for reference controllers without retaining env."""
    from byorobotsim.sim.engines.mujoco import MujocoEngine

    if isinstance(env.engine, MujocoEngine):
        xml = env.engine.scene_artifact.xml
    else:
        engine = MujocoEngine()
        engine.serialize_robot(env.robot)
        xml = engine.serialize_scene(env.workspace, mounts=env.mounts).xml
    initial = {}
    for entity, item in {**env.workspace.fixture_articulations, **env.workspace.task_objects}.items():
        for joint, value in item.initial_joint_positions.items():
            initial[f"workspace/object/{entity}/{joint}"] = float(value)
    reference_pose = env.robot.joint_pose_zero()
    # Imported arms may exclude zero from a joint's range (for example Panda joint 4).
    reference_positions = dict(reference_pose.positions_rad)
    for joint in env.robot.joints:
        if joint.id in reference_positions and joint.control.joint_limits_rad is not None:
            lower, upper = joint.control.joint_limits_rad
            reference_positions[joint.id] = float(np.clip(0.0, lower, upper))
    transforms = env.robot.forward_kinematics(type(reference_pose)(reference_positions))
    result = {
        "scene_xml": xml,
        "initial_joints": initial,
        "zero_link_positions": {key: list(value[0]) for key, value in transforms.items()},
        "root_link": env.robot.root_link,
        "controller_gains": {"kp": env.robot.controller.kp, "kd": env.robot.controller.kd},
        "grippers": {
            key: {"open": dict(value.open_targets), "closed": dict(value.closed_targets)}
            for key, value in env.robot.gripper_controls.items()
        },
        "gravity": list(env.runtime.config.gravity),
    }
    return result


from .planner import MujocoPlanner

__all__ = ["MujocoPlanner", "planning_metadata"]
