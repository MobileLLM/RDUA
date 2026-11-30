"""Deterministic backend-internal names for robot and workspace entities."""

from __future__ import annotations

from urllib.parse import quote


def _component(value: str) -> str:
    """Escape one public ID so path separators cannot change its namespace."""
    return quote(value, safe="._-")


def robot_link(link_id: str) -> str:
    return f"robot/{_component(link_id)}"


def robot_joint(joint_id: str) -> str:
    return f"robot/{_component(joint_id)}"


def robot_actuator(actuator_id: str) -> str:
    return f"robot/{_component(actuator_id)}"


def workspace_body(body_id: str) -> str:
    return f"workspace/body/{_component(body_id)}"


def workspace_articulation(articulation_id: str, item_id: str) -> str:
    return f"workspace/articulation/{_component(articulation_id)}/{_component(item_id)}"


def workspace_object(object_id: str, item_id: str = "object") -> str:
    """Return the native name for one normalized workspace object component."""
    return f"workspace/object/{_component(object_id)}/{_component(item_id)}"


def scene_camera(camera_id: str) -> str:
    """Return the native name for one public task camera ID."""
    return f"scene/camera/{_component(camera_id)}"


def workspace_light(light_id: str) -> str:
    return f"workspace/light/{_component(light_id)}"


__all__ = [
    "robot_actuator",
    "robot_joint",
    "robot_link",
    "workspace_articulation",
    "workspace_body",
    "scene_camera",
    "workspace_light",
]
