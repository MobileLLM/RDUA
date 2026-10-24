"""Scripted agents and observations for controller and viewer tests."""

from collections import deque

import numpy as np

from controller.tools import ToolRegistry
from controller.tools.motion.joints import add_joint_tools
from controller.vlm import VLMController


def metadata(max_steps=20):
    return {
        "description": "Move the object to its destination.",
        "max_steps": max_steps,
        "camera_ids": ["front"],
        "joint_ids": ["joint"],
        "actions": {
            "robot": {
                "ids": ["joint", "gripper"],
                "low": [-1.0, -1.0],
                "high": [1.0, 1.0],
                "dtype": "float32",
                "joint_target_ranges": {"joint": [-2.0, 2.0]},
            }
        },
    }


def observation(value=0, position=1.0):
    return {
        "camera_rgb": {"front": np.full((3, 4, 3), value, dtype=np.uint8)},
        "joint_position": [position],
    }


def plan(*names):
    return {
        "subgoals": [
            {"id": name, "detail": name, "success_criteria": f"Observe {name}"}
            for name in names
        ]
    }


def finish(reason="Observed completion"):
    return {"action": "finish", "reason": reason}


class FakePlanner:
    def __init__(self, *responses):
        self.responses = deque(responses)
        self.contexts = []

    def plan(self, context):
        self.contexts.append(context)
        response = self.responses.popleft()
        if isinstance(response, Exception):
            raise response
        return response


class FakeActor:
    def __init__(self, *responses):
        self.responses = deque(responses)
        self.contexts = []

    def decide(self, context):
        self.contexts.append(context)
        response = self.responses.popleft()
        if isinstance(response, Exception):
            raise response
        return response


def make_controller(*, observer=None, actor=None, steps=3):
    context = metadata(steps)
    registry = add_joint_tools(ToolRegistry(), context, {"gripper": -1.0})
    return VLMController(
        context,
        planner=FakePlanner(plan("move")),
        actor=actor
        or FakeActor(
            {
                "action": "tool",
                "tool": "command_joints",
                "args": {
                    "joint_deltas": {"joint": 0.1},
                    "grippers": {"gripper": 1.0},
                    "steps": 2,
                },
            },
            finish(),
        ),
        tools=registry,
        initial_logical_actions={"gripper": -1.0},
        observer=observer,
    )
