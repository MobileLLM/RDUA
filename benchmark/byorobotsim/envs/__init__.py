"""Public inspection APIs for environment DSLs and available robot modules."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Literal

import yaml

from byorobotsim.embodiment_data import list_available_gripper_profiles
from byorobotsim.tool_data import (
    TOOL_ROOT, WRIST_CAMERA_BRACKET_MASS_KG, WRIST_CAMERA_HOUSING_MASS_KG, list_available_tool_profiles,
)
from byorobotsim.sim.core.joint_profiles import load_joint_profiles, load_physics_defaults


_ENVS_ROOT = Path(__file__).resolve().parent
_WORKSPACE_ROOT = _ENVS_ROOT / "workspace"


def view_dsl_schema(type: Literal["robot", "mount", "workspace_layout", "workspace_style"]) -> str:
    """Return the installed schema's complete YAML text for one public DSL type.

    Supported types are robot, mount, workspace_layout, and workspace_style.
    Unknown types raise ValueError; schemas are read directly from this package.
    """
    schemas = {
        "robot": "robot.embodiment.schema.yaml",
        "mount": "robot.mount.schema.yaml",
        "workspace_layout": "workspace.layout.schema.yaml",
        "workspace_style": "workspace.style.schema.yaml",
    }
    if not isinstance(type, str) or type not in schemas:
        raise ValueError(f"Unknown DSL type {type!r}; expected one of {', '.join(schemas)}")
    return (_ENVS_ROOT.parent / "schemas" / schemas[type]).read_text(encoding="utf-8")


def view_workspace_dsl(workspace_id: str, layout: str, style: str) -> dict[str, str]:
    """Return full authored layout and style YAML, rather than file references.

    workspace_id names a package such as workstation_desk or 02_workstation_desk.
    layout and style accept declared document IDs, filename stems, or filenames.
    The result has layout and style keys whose values are complete YAML strings.
    Asset references retain their original meaning relative to the package's
    source documents. This inspection API does not build a scene or load assets.

    Example:
        view_workspace_dsl("workstation_desk", "layout01", "style01")
    """
    for label, value in (("workspace_id", workspace_id), ("layout", layout), ("style", style)):
        if (
            not isinstance(value, str) or not value or value in {".", ".."}
            or "/" in value or "\\" in value
        ):
            raise ValueError(f"{label} must be a non-empty document identifier, not a path: {value!r}")

    package = _WORKSPACE_ROOT / workspace_id
    if not package.is_dir():
        matches = []
        for path in _WORKSPACE_ROOT.iterdir():
            prefix, separator, suffix = path.name.partition("_")
            if path.is_dir() and separator and prefix.isdigit() and suffix == workspace_id:
                matches.append(path)
        if len(matches) > 1:
            choices = ", ".join(path.name for path in sorted(matches))
            raise ValueError(f"Workspace package ID '{workspace_id}' is ambiguous: {choices}")
        if not matches:
            available = ", ".join(path.name for path in sorted(_WORKSPACE_ROOT.iterdir()) if path.is_dir())
            raise ValueError(f"Unknown workspace ID '{workspace_id}'; available packages: {available}")
        package = matches[0]

    def read_source(directory_name: str, document_id: str) -> str:
        """Resolve a unique source by declared ID, filename stem, or filename."""
        directory = package / directory_name
        matches = []
        available = []
        for path in sorted((*directory.glob("*.yaml"), *directory.glob("*.yml"))):
            text = path.read_text(encoding="utf-8")
            document = yaml.safe_load(text)
            declared_id = document.get("id") if isinstance(document, dict) else None
            available.append(str(declared_id or path.name))
            if document_id in (declared_id, path.stem, path.name):
                matches.append((path, text))
        if len(matches) > 1:
            choices = ", ".join(path.name for path, _ in matches)
            raise ValueError(f"Ambiguous {directory_name} ID '{document_id}': {choices}")
        if not matches:
            raise ValueError(
                f"Workspace '{workspace_id}' has no {directory_name} ID '{document_id}'; "
                f"available: {', '.join(available)}"
            )
        return matches[0][1]

    return {"layout": read_source("layouts", layout), "style": read_source("styles", style)}


def list_available_modules() -> dict[str, dict[str, object]]:
    """Return physical metadata for available arm, joint, and tool modules."""
    def tool_profiles() -> list[dict[str, object]]:
        """Describe bundled passive tools and their optional gripper mechanisms."""
        profiles = []
        for profile_id in list_available_tool_profiles():
            document = json.loads((TOOL_ROOT / profile_id / "manifest.json").read_text())
            joints = [joint for joint in document["joints"] if joint["type"] != "fixed"]
            opened, closed = document.get("grip", {}).get("open", {}), document.get("grip", {}).get("closed", {})
            profiles.append({
                "id": profile_id, "description": document.get("description", profile_id),
                "mechanism": "parallel" if opened else "fixed", "jaw_count": len(joints),
                "opening_range_m": sum(abs(closed[key] - value) for key, value in opened.items()),
                "mass_kg": (sum(link["mass_kg"] for link in document["links"].values())
                            + WRIST_CAMERA_HOUSING_MASS_KG + WRIST_CAMERA_BRACKET_MASS_KG
                            + document["wrist_camera"].get("mount_adapter", {}).get("mass_kg", 0.)),
                "wrist_camera": document["wrist_camera"],
                "contact": document.get("contact"),
            })
        return profiles

    defaults = load_physics_defaults()
    grid_unit_m = float(defaults["grid_unit_m"])
    joint_profiles = []
    for profile in sorted(load_joint_profiles().values(), key=lambda item: item.id):
        size_units = list(profile.size_units)
        size_m = [value * grid_unit_m for value in profile.size_units]
        if profile.motorized:
            description = (
                f"Motorized revolute joint, {size_m[0]:g} × {size_m[1]:g} × "
                f"{size_m[2]:g} m, {profile.rated_torque_nm:g} N·m rated and "
                f"{profile.max_torque_nm:g} N·m maximum torque."
            )
        else:
            description = (
                f"Passive revolute joint, {size_m[0]:g} × {size_m[1]:g} × "
                f"{size_m[2]:g} m, without an actuator."
            )
        joint_profiles.append({
            "id": profile.id,
            "description": description,
            "size_units": size_units,
            "size_m": size_m,
            "mass_kg": profile.mass_kg,
            "motorized": profile.motorized,
            "rated_torque_nm": profile.rated_torque_nm,
            "max_torque_nm": profile.max_torque_nm,
        })

    return {
        "arm": {
            "description": "Rigid arm assembled from configurable 0.1 m cubic cells.",
            "profiles": [],
            "cube_size_m": 10.0 * grid_unit_m,
        },
        "joint": {
            "description": "Revolute joint module with a selectable physical profile.",
            "profiles": joint_profiles,
        },
        "tool": {
            "description": "Terminal profile-backed end-effector module.",
            "profiles": tool_profiles(),
        },
    }


__all__ = ["view_dsl_schema", "view_workspace_dsl", "list_available_modules", "list_available_tool_profiles", "list_available_gripper_profiles"]
