"""Shared validation for prepared workspace scenes."""

from __future__ import annotations

from collections.abc import Iterable

from ...core.robot import GeometrySpec, MeshAsset
from ...core.workspace import ArticulatedAsset, Workspace
from .artifact import RobotDescriptionArtifact


_GEOMETRY_DIMENSIONS = {
    "box": 3,
    "sphere": 1,
    "cylinder": 2,
    "mesh": 0,
}


def validate_scene(
    robot_artifact: RobotDescriptionArtifact,
    workspace: Workspace,
    *,
    supported_shapes: Iterable[str],
) -> None:
    """Validate shared workspace invariants before backend translation."""
    if not isinstance(workspace, Workspace):
        raise TypeError("serialize_scene(workspace) requires a Workspace instance")

    reserved_names = (
        set(robot_artifact.joint_name_by_id)
        | set(robot_artifact.joint_name_by_id.values())
        | set(robot_artifact.link_name_by_module_id)
        | set(robot_artifact.link_name_by_module_id.values())
        | set(robot_artifact.actuator_name_by_id)
        | set(robot_artifact.actuator_name_by_id.values())
    )
    collisions = sorted(
        (set(workspace.bodies) | set(workspace.articulations) | set(workspace.all_objects))
        & reserved_names
    )
    if collisions:
        labels = ", ".join(collisions)
        raise ValueError(
            f"Workspace '{workspace.id}' entity IDs collide with reserved robot "
            f"runtime names: {labels}"
        )

    supported = frozenset(supported_shapes)
    meshes_by_name: dict[str, MeshAsset] = {}
    mesh_owner_by_name: dict[str, str] = {}

    for body_id, body in workspace.bodies.items():
        for geometry in (*body.visuals, *body.collisions):
            context = f"Workspace body '{body_id}' geometry '{geometry.id}'"
            _validate_geometry(geometry, context, supported)
            if geometry.shape == "mesh":
                raise ValueError(
                    f"{context} references mesh '{geometry.mesh}', but workspace "
                    "bodies do not declare mesh resources"
                )

    for articulation_id, articulation in workspace.articulations.items():
        if not isinstance(articulation.source, ArticulatedAsset):
            continue
        asset = articulation.source
        for mesh_name, mesh in asset.meshes.items():
            if mesh.name != mesh_name:
                raise ValueError(
                    f"Workspace articulation '{articulation_id}' mesh mapping key "
                    f"'{mesh_name}' does not match mesh name '{mesh.name}'"
                )
            previous = meshes_by_name.get(mesh_name)
            if previous is not None and previous != mesh:
                owner = mesh_owner_by_name[mesh_name]
                raise ValueError(
                    f"Workspace articulation '{articulation_id}' mesh '{mesh_name}' "
                    f"conflicts with different data from articulation '{owner}'"
                )
            meshes_by_name[mesh_name] = mesh
            mesh_owner_by_name.setdefault(mesh_name, articulation_id)

        joint_ids = {joint.id for joint in asset.joints}
        repeated_with_links = sorted(joint_ids & set(asset.links))
        if repeated_with_links:
            labels = ", ".join(repeated_with_links)
            raise ValueError(
                f"Workspace articulation '{articulation_id}' joint and link IDs "
                f"must be distinct: {labels}"
            )

        for link_id, link in asset.links.items():
            for geometry in (*link.visuals, *link.collisions):
                context = (
                    f"Workspace articulation '{articulation_id}' link '{link_id}' "
                    f"geometry '{geometry.id}'"
                )
                _validate_geometry(geometry, context, supported)
                if geometry.shape == "mesh" and geometry.mesh not in asset.meshes:
                    raise ValueError(
                        f"{context} references unknown mesh '{geometry.mesh}'"
                    )


def _validate_geometry(
    geometry: GeometrySpec,
    context: str,
    supported_shapes: frozenset[str],
) -> None:
    """Validate one geometry's shape, dimensions, and mesh reference."""
    if not geometry.id:
        raise ValueError(f"{context} has an empty geometry ID")
    if geometry.shape not in _GEOMETRY_DIMENSIONS:
        raise ValueError(f"{context} has unknown shape '{geometry.shape}'")
    if geometry.shape not in supported_shapes:
        raise ValueError(f"{context} has unsupported shape '{geometry.shape}'")

    expected_dimensions = _GEOMETRY_DIMENSIONS[geometry.shape]
    if len(geometry.size) != expected_dimensions:
        raise ValueError(
            f"{context} shape '{geometry.shape}' expects {expected_dimensions} "
            f"size values, got {len(geometry.size)}"
        )
    if any(value <= 0.0 for value in geometry.size):
        raise ValueError(f"{context} size values must be positive")
    if geometry.shape == "mesh":
        if not geometry.mesh:
            raise ValueError(f"{context} must name a mesh resource")
    elif geometry.mesh is not None:
        raise ValueError(
            f"{context} shape '{geometry.shape}' cannot name mesh '{geometry.mesh}'"
        )


__all__ = ["validate_scene"]
