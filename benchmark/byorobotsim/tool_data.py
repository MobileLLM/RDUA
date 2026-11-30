"""Discover the bundled end-effector profiles shared by simulation engines."""

from __future__ import annotations

from pathlib import Path


TOOL_ROOT = Path(__file__).resolve().parent / "tool_profiles"
SUPPORTED_TOOL_PROFILES = ("parallel_gripper", "polish_pad", "driller")
WRIST_CAMERA_HOUSING_MASS_KG = 0.045
WRIST_CAMERA_BRACKET_MASS_KG = 0.010


def list_available_tool_profiles() -> tuple[str, ...]:
    """Return supported tool IDs with installed profile manifests."""
    return tuple(profile for profile in SUPPORTED_TOOL_PROFILES
                 if (TOOL_ROOT / profile / "manifest.json").is_file())
