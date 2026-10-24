"""Configuration for manipulation service tool adapters."""

from dataclasses import dataclass, field

import numpy as np

from ..geometry import pose


@dataclass(frozen=True)
class ManipulationConfig:
    kinematics_id: str
    gripper_id: str
    joint_map: dict[str, str]
    world_from_base: dict
    tool_from_grasp: dict
    server_url: str = "http://127.0.0.1:8765"
    scene_id: str | None = None
    session_id: str | None = None
    camera_calibrations: dict[str, dict] = field(default_factory=dict)
    deadline_seconds: float = 120.0
    chunks: int = 16
    max_chunks: int = 32
    max_joint_angle_target_change: float = 2.0
    joint_tolerance: float = 0.01
    max_settle_steps: int = 20
    tool_position_tolerance: float | None = None
    tool_rotation_tolerance: float = 0.03
    grasp_contact_center: list[float] | None = None
    grasp_max_width: float | None = None
    grasp_collision_boxes: list[dict] | None = None
    robot_registration: dict | None = None
    grasp_enabled: bool = True
    seed: int | None = None

    def __post_init__(self):
        from manipulation_tools.contracts import GripperID
        from pydantic import TypeAdapter

        if self.seed is not None and (type(self.seed) is not int or not 0 <= self.seed <= 4294967295):
            raise ValueError("seed must be an integer between 0 and 4294967295, or None")
        if not self.kinematics_id:
            raise ValueError("Provide a registered kinematics_id")
        TypeAdapter(GripperID).validate_python(self.gripper_id)
        if type(self.grasp_enabled) is not bool:
            raise ValueError("grasp_enabled must be a boolean")
        if not self.joint_map or len(set(self.joint_map.values())) != len(self.joint_map):
            raise ValueError("joint_map must uniquely map service joint names to observation/action IDs")
        if any(not isinstance(name, str) or not name for pair in self.joint_map.items() for name in pair):
            raise ValueError("Joint names must be nonempty strings")
        if self.scene_id and not self.session_id:
            raise ValueError("scene_id requires session_id")
        for name, maximum in (("deadline_seconds", 300), ("max_joint_angle_target_change", 100),
                              ("joint_tolerance", np.inf)):
            value = getattr(self, name)
            if not np.isfinite(value) or not 0 < value <= maximum:
                raise ValueError(f"Invalid {name}")
        for name in ("chunks", "max_chunks", "max_settle_steps"):
            if type(getattr(self, name)) is not int or getattr(self, name) < 1:
                raise ValueError(f"{name} must be a positive integer")
        if self.chunks > 4096:
            raise ValueError("chunks must not exceed 4096")
        pose(self.world_from_base)
        pose(self.tool_from_grasp)
        for value in (self.tool_position_tolerance, self.tool_rotation_tolerance):
            if value is not None and (not np.isfinite(value) or value <= 0):
                raise ValueError("Tool pose tolerances must be positive finite numbers")
        if self.grasp_contact_center is not None:
            center = np.asarray(self.grasp_contact_center)
            if center.shape != (3,) or not np.isfinite(center).all():
                raise ValueError("grasp_contact_center must be a finite XYZ vector")
        if self.grasp_max_width is not None and not 0 < self.grasp_max_width < 1:
            raise ValueError("grasp_max_width must be in metres, between zero and one")
