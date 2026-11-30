"""Shared joint-module profiles used by voxel and physical robot models."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping

from .faces import FACE_NORMALS
from .types import Vec3


PHYSICS_DEFAULTS_PATH = Path(__file__).with_name("physics_defaults.json")


@dataclass(frozen=True)
class JointModuleProfile:
    """Describe one centrally managed joint size and actuator limit."""

    id: str
    size_units: Vec3
    mass_kg: float
    rated_torque_nm: float
    max_torque_nm: float
    motorized: bool = True

    def oriented_size(self, rotation_face: str) -> Vec3:
        """Orient canonical +Z-axis dimensions along a rotating output face."""
        if rotation_face not in FACE_NORMALS:
            raise ValueError(f"Unknown rotation face '{rotation_face}'")
        width_x, width_y, length = self.size_units
        axis = rotation_face[-1]
        if axis == "x":
            return length, width_y, width_x
        if axis == "y":
            return width_x, length, width_y
        return self.size_units


def _positive_number(data: Mapping[str, Any], field: str, profile_id: str) -> float:
    """Read one finite positive numeric joint-profile field."""
    value = float(data[field])
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"Joint profile '{profile_id}' {field} must be finite and positive")
    return value


def load_physics_defaults(path: str | Path = PHYSICS_DEFAULTS_PATH) -> Mapping[str, Any]:
    """Load the immutable shared physics-default document."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, Mapping):
        raise ValueError("Physics defaults must be a JSON object")
    return data


def load_joint_profiles(path: str | Path = PHYSICS_DEFAULTS_PATH) -> Mapping[str, JointModuleProfile]:
    """Load and validate every centrally declared joint-module profile."""
    defaults = load_physics_defaults(path)
    raw_profiles = defaults.get("joint_profiles")
    if not isinstance(raw_profiles, Mapping) or not raw_profiles:
        raise ValueError("Physics defaults require at least one joint profile")
    profiles: dict[str, JointModuleProfile] = {}
    for raw_id, raw_profile in raw_profiles.items():
        profile_id = str(raw_id)
        if not profile_id or not isinstance(raw_profile, Mapping):
            raise ValueError("Joint profiles require non-empty IDs and object values")
        raw_size = raw_profile.get("size_units")
        if not isinstance(raw_size, list) or len(raw_size) != 3:
            raise ValueError(f"Joint profile '{profile_id}' size_units must contain three numbers")
        size = tuple(float(value) for value in raw_size)
        if any(not math.isfinite(value) or value <= 0.0 for value in size):
            raise ValueError(f"Joint profile '{profile_id}' size_units must be finite and positive")
        motorized = raw_profile.get("motorized", True)
        if not isinstance(motorized, bool):
            raise ValueError(f"Joint profile '{profile_id}' motorized must be boolean")
        rated_torque_nm = float(raw_profile.get("rated_torque_nm", 0.0))
        max_torque_nm = float(raw_profile.get("max_torque_nm", 0.0))
        if any(not math.isfinite(value) or value < 0.0 for value in (rated_torque_nm, max_torque_nm)):
            raise ValueError(f"Joint profile '{profile_id}' torque limits must be finite and non-negative")
        if max_torque_nm < rated_torque_nm:
            raise ValueError(f"Joint profile '{profile_id}' max_torque_nm must be at least rated_torque_nm")
        if motorized and max_torque_nm <= 0.0:
            raise ValueError(f"Motorized joint profile '{profile_id}' max_torque_nm must be positive")
        profile = JointModuleProfile(
            profile_id,
            size,  # type: ignore[arg-type]
            _positive_number(raw_profile, "mass_kg", profile_id),
            rated_torque_nm,
            max_torque_nm,
            motorized,
        )
        profiles[profile_id] = profile
    return MappingProxyType(profiles)


def joint_profile(profile_id: str, path: str | Path = PHYSICS_DEFAULTS_PATH) -> JointModuleProfile:
    """Resolve one joint profile and report the available profile IDs on failure."""
    profiles = load_joint_profiles(path)
    try:
        return profiles[profile_id]
    except KeyError:
        raise ValueError(
            f"Unknown joint profile '{profile_id}'; expected one of {sorted(profiles)}"
        ) from None
