"""Resolve direct workspace, reusable layout, and style documents."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from random import Random
from typing import Any, Mapping
from xml.etree import ElementTree

from .document_validation import DocumentValidationError, load_validated_document
from .spatial import IDENTITY_TRANSFORM, compose_transform, quat_mul, rotate_vec
from .types import Transform
from .workspace import Workspace, _asset_link_pose, _declared_region, _fixture_asset, _pose


@dataclass(frozen=True)
class WorkspaceSelection:
    """Record the layout and style selected for one typed workspace."""

    workspace_type: str
    layout_id: str
    style_id: str


def load_workspace(
    workspace_root: str | Path,
    workspace_type: str,
    *,
    workspace_layout: str | None = None,
    workspace_style: str | None = None,
    rng: Random | None = None,
) -> Workspace:
    """Load one workspace type with explicit or randomly selected sources."""
    workspace, _ = resolve_workspace(
        workspace_root, workspace_type, workspace_layout=workspace_layout,
        workspace_style=workspace_style, rng=rng,
    )
    return workspace


def resolve_workspace(
    workspace_root: str | Path,
    workspace_type: str,
    *,
    workspace_layout: str | None = None,
    workspace_style: str | None = None,
    rng: Random | None = None,
) -> tuple[Workspace, WorkspaceSelection]:
    """Select compatible sources for one workspace type and resolve its scene."""
    root = Path(workspace_root) / workspace_type
    if not root.is_dir():
        def is_numbered_workspace(path: Path) -> bool:
            """Identify a numeric workspace package for the requested workspace type."""
            for separator in ("_", "-"):
                prefix, found, suffix = path.name.partition(separator)
                if found and len(prefix) == 2 and prefix.isdigit() and suffix == workspace_type:
                    return True
            return False

        candidates = sorted(
            path for path in Path(workspace_root).iterdir()
            if path.is_dir() and is_numbered_workspace(path)
        )
        if len(candidates) > 1:
            raise DocumentValidationError(f"Ambiguous numbered workspace library for '{workspace_type}'")
        if candidates:
            root = candidates[0]
    layouts = _workspace_sources(
        root / "layouts", "workspace.layout.schema.yaml", workspace_type,
    )
    styles = _workspace_sources(
        root / "styles", "workspace.style.schema.yaml", workspace_type,
    )
    random = rng or Random()
    layout = _selected_source(layouts, workspace_layout, "layout", workspace_type)
    style = _selected_source(styles, workspace_style, "style", workspace_type)

    if layout is not None and style is not None:
        _require_style_supports_layout(style, layout)
    elif layout is not None:
        supported = [candidate for candidate in styles if _style_supports_layout(candidate, layout)]
        style = _random_source(supported, "style", workspace_type, layout[1]["id"], random)
    elif style is not None:
        supported = [candidate for candidate in layouts if _style_supports_layout(style, candidate)]
        layout = _random_source(supported, "layout", workspace_type, style[1]["id"], random)
    else:
        style = _random_source(styles, "style", workspace_type, None, random)
        supported = [candidate for candidate in layouts if _style_supports_layout(style, candidate)]
        layout = _random_source(supported, "layout", workspace_type, style[1]["id"], random)

    _, layout_document = layout
    style_path, style_document = style
    support_offsets = _asset_support_offsets(layout_document, style_document, style_path)
    resolved = _compose_workspace_document(workspace_type, layout_document, style_document, style_path)
    resolved = _resolve_spatial_layout(resolved, support_offsets)
    selection = WorkspaceSelection(workspace_type, layout_document["id"], style_document["id"])
    return Workspace._from_document(resolved, None), selection


def load_workspace_file(path: str | Path) -> Workspace:
    """Load one inline or layout-style workspace document from a known path."""
    workspace_path = Path(path)
    document = load_validated_document(workspace_path, schema_name="workspace.schema.yaml")
    if not isinstance(document["layout"], str):
        return Workspace._from_document(document, workspace_path)
    layout_path = _referenced_path(workspace_path, document["layout"])
    style_path = _referenced_path(workspace_path, document["style"])
    layout = load_validated_document(layout_path, schema_name="workspace.layout.schema.yaml")
    style = load_validated_document(style_path, schema_name="workspace.style.schema.yaml")
    if layout["workspace_type"] != style["workspace_type"]:
        raise ValueError(
            f"Workspace '{document['id']}' combines workspace types "
            f"'{layout['workspace_type']}' and '{style['workspace_type']}'"
        )
    support_offsets = _asset_support_offsets(layout, style, style_path)
    resolved = _compose_workspace_document(document["id"], layout, style, style_path)
    resolved = _resolve_spatial_layout(resolved, support_offsets)
    return Workspace._from_document(resolved, None)


def _referenced_path(source: Path, reference: str) -> Path:
    """Resolve one layout or style reference relative to its workspace document."""
    path = Path(reference)
    return path if path.is_absolute() else (source.parent / path).resolve()


def _workspace_sources(
    directory: Path, schema_name: str, workspace_type: str,
) -> list[tuple[Path, Mapping[str, Any]]]:
    """Load all source documents of one workspace type from a source directory."""
    if not directory.is_dir():
        raise DocumentValidationError(f"Workspace source directory does not exist: {directory}")
    sources = [
        (path, load_validated_document(path, schema_name=schema_name))
        for path in sorted((*directory.glob("*.yaml"), *directory.glob("*.yml")))
    ]
    typed = [source for source in sources if source[1]["workspace_type"] == workspace_type]
    if not typed:
        raise ValueError(f"Workspace type '{workspace_type}' has no {directory.name} sources")
    return typed


def _selected_source(
    sources: list[tuple[Path, Mapping[str, Any]]],
    source_id: str | None,
    label: str,
    workspace_type: str,
) -> tuple[Path, Mapping[str, Any]] | None:
    """Return the explicitly named source, when selection was requested."""
    if source_id is None:
        return None
    for source in sources:
        if source[1]["id"] == source_id:
            return source
    available = ", ".join(source[1]["id"] for source in sources)
    raise ValueError(
        f"Workspace type '{workspace_type}' has no {label} '{source_id}'; "
        f"available: {available}"
    )


def _random_source(
    sources: list[tuple[Path, Mapping[str, Any]]],
    label: str,
    workspace_type: str,
    support_id: str | None,
    rng: Random,
) -> tuple[Path, Mapping[str, Any]]:
    """Choose one source or explain why no compatible source exists."""
    if sources:
        return rng.choice(sources)
    support = "" if support_id is None else f" compatible with '{support_id}'"
    raise ValueError(f"Workspace type '{workspace_type}' has no {label}{support}")


def _style_supports_layout(
    style: tuple[Path, Mapping[str, Any]],
    layout: tuple[Path, Mapping[str, Any]],
) -> bool:
    """Return whether every visual key used by a layout exists in a style."""
    return _layout_style_keys(layout[1]).issubset(style[1]["styles"])


def _require_style_supports_layout(
    style: tuple[Path, Mapping[str, Any]],
    layout: tuple[Path, Mapping[str, Any]],
) -> None:
    """Reject an explicit style/layout pair with missing semantic visual keys."""
    missing = sorted(_layout_style_keys(layout[1]).difference(style[1]["styles"]))
    if missing:
        raise ValueError(
            f"Style '{style[1]['id']}' does not support layout '{layout[1]['id']}': "
            f"missing {', '.join(missing)}"
        )


def _layout_style_keys(layout: Mapping[str, Any]) -> set[str]:
    """Collect every semantic visual key required to resolve one layout."""
    raw_layout = layout["layout"]
    entities = [
        raw_layout["ground"], *raw_layout.get("floor_sections", []),
        *raw_layout.get("walls", []), *raw_layout.get("ceiling_sections", []),
        *layout.get("fixtures", []), *layout.get("persistent_object_slots", []),
    ]
    if raw_layout.get("roof") is not None:
        entities.append(raw_layout["roof"])
    return {entity["style_key"] for entity in entities}


def _compose_workspace_document(
    workspace_id: str,
    layout: Mapping[str, Any],
    style: Mapping[str, Any],
    style_path: Path,
) -> dict[str, Any]:
    """Materialize the legacy neutral workspace document from reusable sources."""
    fixtures: list[dict[str, Any]] = []
    for section in (
        *layout["layout"].get("floor_sections", []),
        *layout["layout"].get("ceiling_sections", []),
    ):
        fixture = deepcopy(section)
        style_key = fixture.pop("style_key")
        fixture["type"] = "box"
        appearance = _resolve_appearance(
            _style_properties(style, style_key), style_path,
        )
        if appearance is not None:
            fixture["appearance"] = appearance
        fixtures.append(fixture)
    for slot in layout.get("fixtures", []):
        fixture = deepcopy(slot)
        style_key = fixture.pop("style_key")
        style_properties = _style_properties(style, style_key)
        if fixture["type"] == "mesh":
            fixture.update(_asset_properties(style, style_key, style_properties, style_path))
        appearance = _resolve_appearance(style_properties, style_path)
        if appearance is not None:
            fixture["appearance"] = appearance
        fixtures.append(fixture)

    objects: list[dict[str, Any]] = []
    for slot in layout.get("persistent_object_slots", []):
        obj = deepcopy(slot)
        style_key = obj.pop("style_key")
        obj.update(_asset_properties(
            style, style_key, _style_properties(style, style_key), style_path,
        ))
        objects.append(obj)

    resolved_layout = deepcopy(layout["layout"])
    resolved_layout.pop("floor_sections", None)
    resolved_layout.pop("ceiling_sections", None)
    for entity in _layout_entities(resolved_layout):
        style_key = entity.pop("style_key")
        appearance = _resolve_appearance(_style_properties(style, style_key), style_path)
        if appearance is not None:
            entity["appearance"] = appearance

    # Determine schema version based on layout content
    schema_version = layout.get("schema_version", "1.0")
    result = {
        "schema_version": schema_version,
        "id": workspace_id,
        "layout": resolved_layout,
        "fixtures": fixtures,
        "objects": objects,
        "lighting": deepcopy(style.get("lighting", {})),
        "main_camera_id": layout.get("main_camera_id"),
        "cameras": deepcopy(layout.get("cameras", [])),
    }

    result["groups"] = deepcopy(layout.get("groups", []))
    result["regions"] = deepcopy([*layout.get("regions", []), *style.get("regions", [])])
    result["mounts"] = deepcopy([*layout.get("mounts", []), *style.get("mounts", [])])

    return result


def _resolve_spatial_layout(
    layout: Mapping[str, Any], support_offsets: Mapping[str, float] | None = None,
) -> dict[str, Any]:
    """Resolve object placement while preserving fixture poses relative to their parents."""
    resolved = deepcopy(layout)
    support_offsets = support_offsets or {}
    groups = {group["id"]: group for group in resolved.get("groups", [])}
    regions = {region["id"]: region for region in resolved.get("regions", [])}
    group_poses: dict[str, Transform] = {}

    def resolve_group(group_id: str, pending: frozenset[str] = frozenset()) -> Transform:
        """Resolve one nested group pose with cycle detection."""
        if group_id in group_poses:
            return group_poses[group_id]
        if group_id in pending:
            raise ValueError(f"Workspace layout group cycle includes '{group_id}'")
        try:
            group = groups[group_id]
        except KeyError:
            raise ValueError(f"Workspace layout references unknown group '{group_id}'") from None
        pose = _pose(group.get("pose", {"position_m": group.get("origin_m", (0, 0, 0))}))
        parent = group.get("parent")
        if parent is not None:
            pose = compose_transform(
                *resolve_group(parent, pending | {group_id}), *pose,
            )
        group_poses[group_id] = pose
        return pose

    entities: list[dict[str, Any]] = []
    raw_layout = resolved["layout"]
    entities.append(raw_layout["ground"])
    entities.extend(raw_layout.get("floor_sections", []))
    entities.extend(raw_layout.get("walls", []))
    if raw_layout.get("roof") is not None:
        entities.append(raw_layout["roof"])
    entities.extend(raw_layout.get("ceiling_sections", []))
    entities.extend(resolved.get("fixtures", []))
    entities.extend(resolved.get("objects", []))
    entities_by_id = {entity["id"]: entity for entity in entities}
    if len(entities_by_id) != len(entities):
        raise ValueError("Workspace layout, fixture, and object IDs must be globally unique")
    entity_poses: dict[str, Transform] = {}

    def resolve_entity(entity_id: str, pending: frozenset[str] = frozenset()) -> Transform:
        """Resolve one world pose through fixture parents or object placement."""
        if entity_id in entity_poses:
            return entity_poses[entity_id]
        if entity_id in pending:
            raise ValueError(f"Workspace layout placement cycle includes '{entity_id}'")
        try:
            entity = entities_by_id[entity_id]
        except KeyError:
            raise ValueError(f"Workspace layout references unknown entity '{entity_id}'") from None
        local_pose = _pose(entity.get("pose", {}))

        parent = entity.get("parent")
        if parent is not None:
            reference_id = parent["entity"]
            reference_pose = resolve_entity(reference_id, pending | {entity_id})
            if "link" in parent:
                reference = entities_by_id[reference_id]
                if "asset" not in reference:
                    raise ValueError(f"Fixture parent '{reference_id}' cannot name a link on a primitive")
                asset = _fixture_asset({**reference, "pose": {
                    "position_m": reference_pose[0], "quaternion_wxyz": reference_pose[1],
                }}, reference_id, None)
                reference_pose = _asset_link_pose(asset, parent["link"])
            pose = compose_transform(*reference_pose, *local_pose)
        elif "placement" in entity:
            placement = entity["placement"]
            region_id = placement["region"]
            try:
                region = regions[region_id]
            except KeyError:
                raise ValueError(
                    f"Workspace layout placement for '{entity_id}' references "
                    f"unknown region '{region_id}'"
                ) from None
            region = _declared_region(region)
            if region.kind != "surface":
                raise ValueError(
                    f"Workspace layout placement for '{entity_id}' requires "
                    f"a surface region, got '{region_id}'"
                )
            frame = region.frame
            reference_pose = IDENTITY_TRANSFORM
            if frame.entity_id is not None:
                reference_pose = resolve_entity(frame.entity_id, pending | {entity_id})
                if frame.link_id is not None:
                    reference = entities_by_id[frame.entity_id]
                    if "asset" not in reference:
                        raise ValueError(f"Region '{region_id}' cannot name a link on a primitive")
                    asset = _fixture_asset({**reference, "pose": {
                        "position_m": reference_pose[0], "quaternion_wxyz": reference_pose[1],
                    }}, frame.entity_id, None)
                    reference_pose = _asset_link_pose(asset, frame.link_id)
            region_pose = compose_transform(*reference_pose, *frame.local_pose)
            offset = list(placement.get("offset_m", (0.0, 0.0, 0.0)))
            uv = placement.get("position_uv_m", (0.0, 0.0))
            offset[0] += uv[0]
            offset[1] += uv[1]
            if placement.get("settle", True):
                offset[2] += support_offsets.get(entity_id, 0.0)
            pose = compose_transform(
                *region_pose, tuple(offset),
                tuple(placement.get("quaternion_wxyz", (1.0, 0.0, 0.0, 0.0))),
            )
            pose = compose_transform(*pose, *local_pose)
        else:
            group_id = entity.get("group")
            pose = (
                local_pose if group_id is None
                else compose_transform(*resolve_group(group_id), *local_pose)
            )
        if parent is None:
            entity["pose"] = {
                "position_m": list(pose[0]),
                "quaternion_wxyz": list(pose[1]),
            }
        entity.pop("placement", None)
        entity.pop("group", None)
        entity_poses[entity_id] = pose
        return pose

    for entity in entities:
        resolve_entity(entity["id"])
    resolved.pop("groups", None)
    return resolved


def _asset_support_offsets(
    layout: Mapping[str, Any], style: Mapping[str, Any], style_path: Path,
) -> Mapping[str, float]:
    """Return local +Z offsets that seat normalized assets on support faces."""
    offsets: dict[str, float] = {}
    for entity in layout.get("persistent_object_slots", ()):
        properties = _style_properties(style, entity["style_key"])
        asset = _asset_properties(style, entity["style_key"], properties, style_path)
        offsets[entity["id"]] = normalized_asset_support_offset(
            Path(asset["asset"]["path"]), float(asset.get("scale", entity.get("scale", 1.0))),
        )
    return offsets


@lru_cache(maxsize=None)
def normalized_asset_support_offset(
    asset_root: Path,
    scale: float,
    orientation: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
) -> float:
    """Return the lift that seats a rotated normalized asset on its local XY plane."""
    root = ElementTree.parse(asset_root / "model.xml").getroot()
    meshes = {
        mesh.get("name"): (
            asset_root / mesh.get("file", ""),
            tuple(float(value) for value in mesh.get("scale", "1 1 1").split()),
        )
        for mesh in root.findall("./asset/mesh")
        if mesh.get("name") is not None and mesh.get("file") is not None
    }
    geoms = [
        geom for geom in root.findall("./worldbody/body//geom")
        if geom.get("mesh") in meshes and geom.get("contype") != "0"
    ]
    if not geoms:
        geoms = [
            geom for geom in root.findall("./worldbody/body//geom")
            if geom.get("mesh") in meshes
        ]
    if not geoms:
        raise ValueError(f"Normalized asset '{asset_root}' has no mesh geometry")
    lowest = min(
        _mesh_lowest_z(meshes[geom.get("mesh", "")], geom, orientation)
        for geom in geoms
    )
    return max(0.0, -lowest * scale)


@lru_cache(maxsize=None)
def _obj_bounds(path: Path) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Read the axis-aligned bounds from the vertex records of one OBJ mesh."""
    lower = [float("inf")] * 3
    upper = [float("-inf")] * 3
    with path.open(encoding="utf-8") as source:
        for line in source:
            fields = line.split()
            if len(fields) >= 4 and fields[0] == "v":
                for index, value in enumerate(fields[1:4]):
                    coordinate = float(value)
                    lower[index] = min(lower[index], coordinate)
                    upper[index] = max(upper[index], coordinate)
    if any(value == float("inf") for value in lower):
        raise ValueError(f"Mesh '{path}' has no vertex records")
    return tuple(lower), tuple(upper)  # type: ignore[return-value]


def _mesh_lowest_z(
    mesh: tuple[Path, tuple[float, float, float]],
    geom: ElementTree.Element,
    orientation: tuple[float, float, float, float],
) -> float:
    """Return the lowest Z value of one mesh after its object-root orientation."""
    path, mesh_scale = mesh
    lower, upper = _obj_bounds(path)
    position = tuple(float(value) for value in geom.get("pos", "0 0 0").split())
    quaternion = tuple(float(value) for value in geom.get("quat", "1 0 0 0").split())
    corners = (
        (x, y, z)
        for x in (lower[0] * mesh_scale[0], upper[0] * mesh_scale[0])
        for y in (lower[1] * mesh_scale[1], upper[1] * mesh_scale[1])
        for z in (lower[2] * mesh_scale[2], upper[2] * mesh_scale[2])
    )
    return min(
        rotate_vec(
            orientation,
            tuple(position[index] + rotate_vec(quaternion, corner)[index] for index in range(3)),
        )[2]
        for corner in corners
    )


def _relative_position(
    entity: Mapping[str, Any],
    reference: Mapping[str, Any],
    placement: Mapping[str, Any],
) -> tuple[float, float, float]:
    """Calculate a RoboCasa-style side/alignment offset in reference coordinates."""
    position = [float(value) for value in placement.get("offset_m", (0.0, 0.0, 0.0))]
    side = placement.get("side")
    if side is not None:
        entity_size = _entity_size(entity)
        reference_size = _entity_size(reference)
        axis, sign = {
            "left": (0, -1.0), "right": (0, 1.0),
            "front": (1, -1.0), "back": (1, 1.0),
            "bottom": (2, -1.0), "top": (2, 1.0),
        }[side]
        position[axis] += sign * (reference_size[axis] + entity_size[axis]) * 0.5
        alignment = placement.get("alignment", "center")
        alignment_axes = {
            "left": ((0, -1.0),), "right": ((0, 1.0),),
            "front": ((1, -1.0),), "back": ((1, 1.0),),
            "bottom": ((2, -1.0),), "top": ((2, 1.0),),
            "top_front": ((2, 1.0), (1, -1.0)),
            "top_back": ((2, 1.0), (1, 1.0)),
            "bottom_front": ((2, -1.0), (1, -1.0)),
            "bottom_back": ((2, -1.0), (1, 1.0)),
            "center": (),
        }[alignment]
        for align_axis, align_sign in alignment_axes:
            if align_axis != axis:
                position[align_axis] += align_sign * (
                    reference_size[align_axis] - entity_size[align_axis]
                ) * 0.5
    return tuple(position)


def _entity_size(entity: Mapping[str, Any]) -> tuple[float, float, float]:
    """Return placement dimensions for a box or sphere entity."""
    if "size_m" in entity:
        return tuple(float(value) for value in entity["size_m"])
    if "radius_m" in entity:
        diameter = float(entity["radius_m"]) * 2.0
        return (diameter, diameter, diameter)
    raise ValueError(
        f"Relative side placement for '{entity['id']}' requires size_m or radius_m"
    )


def _layout_entities(layout: Mapping[str, Any]) -> tuple[dict[str, Any], ...]:
    """Return all finite layout entities whose appearance may be styled."""
    entities: list[dict[str, Any]] = []
    ground = layout["ground"]
    if not ground.get("infinite", False):
        entities.append(ground)
    entities.extend(layout.get("walls", []))
    roof = layout.get("roof")
    if roof is not None:
        entities.append(roof)
    return tuple(entities)


def _style_properties(style: Mapping[str, Any], style_key: str) -> Mapping[str, Any]:
    """Return the properties assigned to one semantic style key."""
    try:
        return style["styles"][style_key]
    except KeyError:
        raise ValueError(
            f"Style '{style['id']}' has no styles entry for '{style_key}'"
        ) from None


def _asset_properties(
    style: Mapping[str, Any],
    style_key: str,
    properties: Mapping[str, Any],
    source: Path,
) -> dict[str, Any]:
    """Extract one asset configuration from a semantic style entry."""
    try:
        asset = deepcopy(properties["asset"])
    except KeyError:
        raise ValueError(
            f"Style '{style['id']}' entry '{style_key}' requires an asset"
        ) from None
    asset["path"] = str(_referenced_path(source, asset["path"]))
    return {
        key: deepcopy(properties[key])
        for key in ("scale", "initial_joints_rad")
        if key in properties
    } | {"asset": asset}


def _resolve_appearance(
    properties: Mapping[str, Any], source: Path,
) -> dict[str, Any] | None:
    """Extract and normalize the primitive appearance in one style entry."""
    resolved = {
        key: deepcopy(properties[key])
        for key in ("color_rgba", "texture", "material")
        if key in properties
    }
    if not resolved:
        return None
    texture = resolved.get("texture")
    if texture is not None:
        texture["path"] = str(_referenced_path(source, texture["path"]))
    return resolved


__all__ = ["WorkspaceSelection", "load_workspace", "load_workspace_file", "resolve_workspace"]
