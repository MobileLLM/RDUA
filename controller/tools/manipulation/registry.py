"""Assemble domain tools around one lightweight client and episode artifact store."""

from copy import deepcopy
from collections import OrderedDict
import json

from manipulation_tools.client import Client, ManipulationError

from ..artifacts import ArtifactStore
from .. import python_tool
from ..geometry import measured_joints, pose
from ..grasping import predict_grasp
from ..motion import move_to
from ..perception import sam3, perceive
from ..protocol import ToolError
from ..registry import ToolRegistry
from .config import ManipulationConfig


class ManipulationTools:
    """Own an episode's service configuration, artifacts, and registered tools."""

    def __init__(self, config: ManipulationConfig, *, client=None, artifacts=None):
        self.config = deepcopy(config)
        self.client = client if client is not None else Client(
            config.server_url, connect_timeout=5, read_timeout=config.deadline_seconds + 5,
        )
        self.artifacts = artifacts if artifacts is not None else ArtifactStore()
        self.segmentation_cache = OrderedDict()
        self.registry = ToolRegistry([
            python_tool.definition(self),
            perceive.definition(self),
            *([predict_grasp.definition(self)] if config.grasp_enabled else []),
            move_to.definition(self),
        ])

    def call(self, method, **kwargs):
        if self.config.seed is not None and method in {
            "grasps", "reachable_grasps", "ik", "trajectory", "trajectory_batch", "sam3", "sam3_batch",
        }:
            kwargs.setdefault("seed", self.config.seed)
        try:
            result = getattr(self.client, method)(**kwargs)
        except ManipulationError as exc:
            raise ToolError(f"{method}: {exc.code}: {exc}; retryable={exc.retryable}") from exc
        try:
            if not isinstance(result.data, dict):
                raise ValueError("expected response object")
            json.dumps(result.data, allow_nan=False)
        except (AttributeError, TypeError, ValueError) as exc:
            raise ToolError(f"Malformed {method} response: {exc}") from exc
        return result

    def robot_request(self, obs, context):
        base_pose = obs.get("manipulation_obs", {}).get("world_from_base", self.config.world_from_base)
        return {
            "kinematics_id": self.config.kinematics_id, "gripper_id": self.config.gripper_id,
            "current_joints": measured_joints(obs, context, self.config.joint_map),
            "world_from_base": pose(base_pose), "frame_id": "world",
            "scene_id": self.config.scene_id, "session_id": self.config.session_id,
            "deadline_seconds": self.config.deadline_seconds,
        }

    def sam3(self, args, obs):
        return sam3.sam3(self, args, obs)

    def perceive(self, args, obs):
        return perceive.perceive(self, args, obs)

    def grasp(self, args):
        return predict_grasp.grasp(self, args)

    def grasp_targets(self, reference, indices=None):
        return predict_grasp.grasp_targets(self, reference, indices)

    def move_to(self, args, context):
        return move_to.move_to(self, args, context)


def create_manipulation_registry(config: ManipulationConfig, *, client=None, artifacts=None) -> ToolRegistry:
    """Build the manipulation registry; pass an ArtifactStore to seed/retrieve artifacts."""
    return ManipulationTools(config, client=client, artifacts=artifacts).registry
