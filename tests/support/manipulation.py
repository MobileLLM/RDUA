"""Contract-validating service double and robot fixtures for tool tests."""

import base64
import unittest
from collections import deque
from copy import deepcopy
from io import BytesIO
from unittest.mock import Mock

import numpy as np
from manipulation_tools.client import Client, Result
from manipulation_tools.contracts import (
    Grasps,
    Sam3BatchRequest,
    Sam3Request,
    Trajectory,
    TrajectoryBatch,
)
from PIL import Image

from controller.tools.manipulation import ManipulationConfig, ManipulationTools

IDENTITY = {"position": [0.0, 0.0, 0.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]}


def translated(*position):
    return {**IDENTITY, "position": list(position)}


def context():
    return {
        "description": "Move the cup",
        "max_steps": 20,
        "control_timestep": 0.1,
        "camera_ids": ["front"],
        "joint_ids": ["other", "arm/shoulder"],
        "actions": {
            "arm": {
                "ids": ["arm/gripper", "arm/shoulder"],
                "low": [-1.0, -1.0],
                "high": [1.0, 1.0],
                "dtype": "float32",
                "joint_target_ranges": {"arm/shoulder": [-2.0, 2.0]},
            },
            "other_robot": {
                "ids": ["other"],
                "low": [-1.0],
                "high": [1.0],
                "dtype": "float32",
                "joint_target_ranges": {"other": [-1.0, 1.0]},
            },
        },
    }


def obs(shoulder=0.0):
    return {
        "joint_position": np.array([0.5, shoulder]),
        "camera_rgb": {"front": np.full((8, 8, 3), 42, dtype=np.uint8)},
        "camera_depth": {"front": np.ones((8, 8))},
    }


def trajectory_response(targets=(0.1, 0.2), truncated=False, **overrides):
    return {
        "success": True,
        "action_chunk": [{"shoulder": value} for value in targets],
        "truncated": truncated,
        "control_frequency": 10,
        "total_steps": len(targets),
        "duration_seconds": len(targets) / 10,
        "collision_status": "clear",
        "scene_id": "scene",
        "scene_revision": "revision",
        **overrides,
    }


class ManipulationTestCase(unittest.TestCase):
    """Fresh service responses, artifacts and tool registry for each test."""

    def setUp(self):
        self.requests = []
        self.responses = {}
        self.client = Client()
        self.client.request = Mock(side_effect=self.request)
        self.config = ManipulationConfig(
            kinematics_id="robot_model",
            gripper_id="gloria_m",
            joint_map={"shoulder": "arm/shoulder"},
            world_from_base=translated(1, 2, 3),
            tool_from_grasp=translated(0, 0, 0.1),
            scene_id="scene",
            session_id="session",
            max_settle_steps=2,
            camera_calibrations={
                "front": {
                    "intrinsics": [[100, 0, 4], [0, 100, 4], [0, 0, 1]],
                    "resolution": [8, 8],
                    "world_from_camera": translated(0, 0, 2),
                    "near_m": 0.01,
                    "far_m": 10,
                }
            },
        )
        self.tools = ManipulationTools(self.config, client=self.client)

    def request(self, method, path, body=None):
        self.assertEqual(method, "POST")
        contracts = {
            "/v1/sam3": Sam3Request,
            "/v1/sam3/batch": Sam3BatchRequest,
            "/v1/grasps": Grasps,
            "/v1/trajectory": Trajectory,
            "/v1/trajectory/batch": TrajectoryBatch,
        }
        contracts[path].model_validate(body)
        self.requests.append((path, deepcopy(body)))
        response = self.responses[path].popleft()
        if isinstance(response, Exception):
            raise response
        return Result(
            f"request_{len(self.requests)}", {"test": "1"}, deepcopy(response)
        )

    def respond(self, path, *responses):
        self.responses[path] = deque(responses)

    def execution(self, name, args):
        # Retain direct coverage of internal helpers without exposing them to actors.
        if name in {"sam3", "multiview", "fuse_detections"}:
            from controller.tools.perception import multiview, perceive, sam3
            from controller.tools.registry import ToolRegistry

            definitions = {
                "sam3": sam3.definition,
                "multiview": multiview.definition,
                "fuse_detections": perceive.fuse_definition,
            }
            return ToolRegistry([definitions[name](self.tools)]).start(
                name, args, context()
            )
        return self.tools.registry.start(name, args, context())

    def sam_response(self):
        buffer = BytesIO()
        Image.fromarray(np.full((8, 8), 255, dtype=np.uint8)).save(buffer, format="PNG")
        return {
            "height": 8,
            "width": 8,
            "box_format": "xyxy_pixels",
            "mask_format": "png_base64",
            "objects": [
                {
                    "box": [0, 0, 8, 8],
                    "score": 0.9,
                    "mask": base64.b64encode(buffer.getvalue()).decode("ascii"),
                }
            ],
        }
