#!/usr/bin/env python3
"""Create portable URDF and MJCF exports for the object asset collections.

The source collections are deliberately never modified. Generated files are
written beneath ``assets/objects/normalized`` as self-contained folders with
copied meshes, MTL files, and textures. GLB-only RobotWin assets are converted
to OBJ with the project's optional ``trimesh`` dependency.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Iterable


SOURCE_NAMES = ("aigen_objs", "fixtures", "objaverse", "lightwheel", "partnet", "robotwin")
SUPPORTED_MJCF_MESH_SUFFIXES = {".obj", ".stl", ".msh"}
SUPPORTED_URDF_MESH_SUFFIXES = {".obj", ".stl", ".dae", ".ply"}
# PartNet URDFs commonly omit inertials altogether.  The values below describe
# a small, physically valid fallback link when no useful geometry is available.
DEFAULT_ARTICULATED_LINK_MASS_KG = 0.05
MINIMUM_INERTIAL_DIMENSION_M = 0.01
MINIMUM_COLLISION_HALF_EXTENT_M = 0.001
# RobotWin GLBs use a right-handed Y-up frame. A +90 degree X rotation maps
# their source up vector (+Y) to this project's canonical up vector (+Z).
ROBOTWIN_Y_UP_TO_Z_UP_QUAT = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)


@dataclass(frozen=True)
class MeshInstance:
    """Describe one mesh occurrence in an engine-neutral asset model."""

    source_file: Path
    scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    quat_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    material: str | None = None


@dataclass
class NormalizedAsset:
    """Hold the common representation used to render one rigid object."""

    asset_id: str
    source: str
    source_path: Path
    visual_meshes: list[MeshInstance] = field(default_factory=list)
    collision_meshes: list[MeshInstance] = field(default_factory=list)
    textures: dict[str, Path] = field(default_factory=dict)
    material_textures: dict[str, str] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)
    kind: str = "rigid"


@dataclass(frozen=True)
class CatalogEntry:
    """Identify one raw model and its deterministic normalized destination."""

    source: str
    raw_id: str
    object_name: str
    entry_path: Path
    entry_kind: str
    variant_name: str | None = None
    index: int = 0
    index_width: int = 2

    @property
    def catalog_id(self) -> str:
        """Return the normalized source/object/index identifier."""
        return f"{self.source}/{self.object_name}/{self.index:0{self.index_width}d}"


@dataclass
class FileLocalizer:
    """Copy meshes and their material dependencies into one normalized asset folder."""

    output_dir: Path
    mesh_cache: dict[tuple[Path, str], Path] = field(default_factory=dict)
    texture_cache: dict[Path, Path] = field(default_factory=dict)
    material_cache: dict[tuple[Path, Path], Path] = field(default_factory=dict)
    obj_texture_cache: dict[tuple[Path, Path], Path] = field(default_factory=dict)

    def localize_mesh(self, source_file: Path, role: str) -> Path:
        """Copy a mesh for one visual or collision role and return its local path."""
        source_file = source_file.resolve()
        if source_file.is_relative_to(self.output_dir):
            return source_file
        key = (source_file, role)
        if key in self.mesh_cache:
            return self.mesh_cache[key]
        destination_dir = self.output_dir / "meshes" / role
        destination_dir.mkdir(parents=True, exist_ok=True)
        destination = self._available_path(destination_dir, "mesh", source_file.name, len(self.mesh_cache))
        if source_file.suffix.lower() == ".obj":
            self._copy_obj(source_file, destination)
        else:
            shutil.copy2(source_file, destination)
        self.mesh_cache[key] = destination
        return destination

    def localize_texture(self, source_file: Path) -> Path:
        """Copy a texture once and return its local texture-folder path."""
        source_file = source_file.resolve()
        if source_file.is_relative_to(self.output_dir):
            return source_file
        if source_file in self.texture_cache:
            return self.texture_cache[source_file]
        destination_dir = self.output_dir / "textures"
        destination_dir.mkdir(parents=True, exist_ok=True)
        destination = self._available_path(destination_dir, "texture", source_file.name, len(self.texture_cache))
        shutil.copy2(source_file, destination)
        self.texture_cache[source_file] = destination
        return destination

    @staticmethod
    def _available_path(directory: Path, prefix: str, filename: str, start: int) -> Path:
        """Choose a deterministic destination path without replacing an existing file."""
        index = start
        while True:
            destination = directory / f"{prefix}_{index:04d}_{filename}"
            if not destination.exists():
                return destination
            index += 1

    def _copy_obj(self, source_file: Path, destination: Path) -> None:
        """Copy an OBJ while redirecting its MTL references to local material files."""
        lines = source_file.read_text(encoding="utf-8", errors="replace").splitlines()
        rewritten: list[str] = []
        for line in lines:
            match = re.match(r"^(\s*mtllib\s+)(.+?)\s*$", line, flags=re.IGNORECASE)
            if not match:
                rewritten.append(line)
                continue
            local_materials: list[str] = []
            for material_name in match.group(2).split():
                source_material = (source_file.parent / material_name).resolve()
                if source_material.is_file():
                    local_materials.append(relative_reference(self._localize_material(source_material, destination.parent), destination.parent))
            rewritten.append(f"{match.group(1)}{' '.join(local_materials)}" if local_materials else f"# {line}")
        destination.write_text("\n".join(rewritten) + "\n", encoding="utf-8")

    def _localize_material(self, source_file: Path, mesh_directory: Path) -> Path:
        """Copy an MTL beside its OBJ and redirect maps to sibling mesh textures."""
        key = (source_file, mesh_directory)
        if key in self.material_cache:
            return self.material_cache[key]
        destination = self._available_path(mesh_directory, "material", source_file.name, len(self.material_cache))
        self.material_cache[key] = destination
        lines = source_file.read_text(encoding="utf-8", errors="replace").splitlines()
        rewritten: list[str] = []
        for line in lines:
            match = re.match(r"^(\s*(?:map_Kd|map_d|bump|norm|disp)\s+)(.+?)\s*$", line, flags=re.IGNORECASE)
            if not match:
                rewritten.append(line)
                continue
            parts = match.group(2).split()
            if not parts:
                rewritten.append(line)
                continue
            source_texture = (source_file.parent / parts[-1]).resolve()
            if source_texture.is_file():
                parts[-1] = relative_reference(self._localize_obj_texture(source_texture, mesh_directory), destination.parent)
            rewritten.append(f"{match.group(1)}{' '.join(parts)}")
        destination.write_text("\n".join(rewritten) + "\n", encoding="utf-8")
        return destination

    def _localize_obj_texture(self, source_file: Path, mesh_directory: Path) -> Path:
        """Copy an OBJ material texture where both OBJ and MTL resolve it identically."""
        key = (source_file, mesh_directory)
        if key in self.obj_texture_cache:
            return self.obj_texture_cache[key]
        destination_dir = mesh_directory.parent / "textures"
        destination_dir.mkdir(parents=True, exist_ok=True)
        destination = self._available_path(destination_dir, "texture", source_file.name, len(self.obj_texture_cache))
        shutil.copy2(source_file, destination)
        self.obj_texture_cache[key] = destination
        return destination


def localize_rigid_asset(asset: NormalizedAsset, output_dir: Path) -> None:
    """Replace a rigid asset's raw mesh and texture paths with copied local paths."""
    localizer = FileLocalizer(output_dir)

    def localize_instances(instances: list[MeshInstance], role: str) -> list[MeshInstance]:
        """Copy each mesh instance for one role while preserving its transform."""
        return [
            MeshInstance(localizer.localize_mesh(instance.source_file, role), instance.scale, instance.pos, instance.quat_wxyz, instance.material)
            for instance in instances
        ]

    asset.visual_meshes = localize_instances(asset.visual_meshes, "visual")
    asset.collision_meshes = localize_instances(asset.collision_meshes, "collision")
    asset.textures = {name: localizer.localize_texture(path) for name, path in asset.textures.items()}


def parse_floats(value: str | None, size: int, default: tuple[float, ...]) -> tuple[float, ...]:
    """Parse a space-separated XML vector while retaining a safe default."""
    if not value:
        return default
    values = tuple(float(part) for part in value.replace(",", " ").split())
    if len(values) != size:
        raise ValueError(f"Expected {size} values, received {value!r}.")
    return values


def sanitize_name(value: str) -> str:
    """Return a deterministic identifier accepted by both XML formats."""
    cleaned = re.sub(r"[^A-Za-z0-9_]+", "_", value).strip("_")
    return cleaned or "asset"


def normalize_object_name(value: str) -> str:
    """Convert source category labels such as ``KitchenPot`` to ``kitchen_pot``."""
    without_number = re.sub(r"^\d+[_-]", "", value)
    split_camel_case = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", without_number)
    normalized = re.sub(r"[^a-z0-9]+", "_", split_camel_case.lower()).strip("_")
    return normalized or "unknown"


def metadata_category(asset_directory: Path) -> str | None:
    """Read a PartNet-style ``model_cat`` value when the source provides one."""
    metadata_path = asset_directory / "meta.json"
    if not metadata_path.is_file():
        return None
    try:
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    category = metadata.get("model_cat")
    return category if isinstance(category, str) and category else None


def object_name_for_path(objects_root: Path, source: str, entry_path: Path, entry_kind: str) -> str:
    """Derive a navigable object category from each collection's conventions."""
    source_root = objects_root / "original" / source
    asset_directory = entry_path.parent if entry_kind in {"mjcf", "urdf"} else entry_path
    relative = asset_directory.relative_to(source_root)
    if source in {"aigen_objs", "fixtures", "objaverse", "lightwheel"} and relative.parts:
        return normalize_object_name(relative.parts[0])
    category = metadata_category(asset_directory)
    if category:
        return normalize_object_name(category)
    if source == "robotwin" and relative.parts:
        return normalize_object_name(relative.parts[0])
    return "unknown"


def relative_reference(target: Path, destination_directory: Path) -> str:
    """Return a portable path from an output model to an existing asset file."""
    return Path(os.path.relpath(target, destination_directory)).as_posix()


def quaternion_multiply(
    left: tuple[float, float, float, float], right: tuple[float, float, float, float]
) -> tuple[float, float, float, float]:
    """Compose two WXYZ quaternions in the order used by MuJoCo transforms."""
    lw, lx, ly, lz = left
    rw, rx, ry, rz = right
    return (
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    )


def rpy_from_wxyz(quat: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """Convert a normalized WXYZ quaternion to URDF roll, pitch, and yaw."""
    w, x, y, z = quat
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch_term = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, pitch_term) if abs(pitch_term) >= 1.0 else math.asin(pitch_term)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (roll, pitch, yaw)


def text_vector(values: Iterable[float]) -> str:
    """Format numerical XML attributes without excessive precision noise."""
    return " ".join(f"{value:.10g}" for value in values)


def xml_bytes(root: ET.Element) -> bytes:
    """Serialize an XML element with an XML declaration and indentation."""
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def safe_source_file(asset_directory: Path, filename: str, warnings: list[str]) -> Path | None:
    """Resolve a raw relative filename, including legacy PartNet cross-links."""
    path = Path(filename)
    if path.is_absolute():
        warnings.append(f"Skipped non-portable absolute reference: {filename}")
        return None
    resolved = (asset_directory / path).resolve()
    if resolved.is_file():
        return resolved
    parts = path.parts
    if "partnet-mobility" in parts:
        source_index = parts.index("partnet-mobility")
        if source_index + 1 < len(parts):
            objects_directory = next((parent for parent in asset_directory.parents if parent.name == "objects"), None)
            if objects_directory is not None:
                fallback = objects_directory / "original" / "partnet" / parts[source_index + 1]
                fallback = fallback.joinpath(*parts[source_index + 2:])
                if fallback.is_file():
                    warnings.append(f"Resolved legacy PartNet reference: {filename}")
                    return fallback
    warnings.append(f"Missing source file: {filename}")
    return None


def mjcf_is_visual(geom: ET.Element) -> bool:
    """Classify an existing MJCF geom using its contact and display flags."""
    geom_class = geom.get("class")
    if geom_class == "visual":
        return True
    if geom_class == "collision":
        return False
    return geom.get("contype") == "0" or geom.get("conaffinity") == "0" or geom.get("group") == "1"


def extract_mjcf_asset(model_path: Path, source: str, asset_id: str, allow_empty: bool = False) -> NormalizedAsset:
    """Read a rigid MJCF source file into the common mesh representation."""
    asset = NormalizedAsset(asset_id=asset_id, source=source, source_path=model_path.parent)
    root = ET.parse(model_path).getroot()
    mesh_definitions: dict[str, tuple[Path, tuple[float, float, float], tuple[float, float, float, float]]] = {}
    texture_paths: dict[str, Path] = {}

    for mesh in root.findall("./asset/mesh"):
        source_file = safe_source_file(model_path.parent, mesh.get("file", ""), asset.warnings)
        if source_file is None:
            continue
        mesh_definitions[mesh.get("name", "")] = (
            source_file,
            parse_floats(mesh.get("scale"), 3, (1.0, 1.0, 1.0)),
            parse_floats(mesh.get("refquat"), 4, (1.0, 0.0, 0.0, 0.0)),
        )

    for texture in root.findall("./asset/texture"):
        source_file = safe_source_file(model_path.parent, texture.get("file", ""), asset.warnings)
        if source_file is not None:
            texture_paths[texture.get("name", "")] = source_file

    for material in root.findall("./asset/material"):
        texture_name = material.get("texture")
        if texture_name and texture_name in texture_paths:
            asset.material_textures[material.get("name", "")] = texture_name
    asset.textures = texture_paths

    for geom in root.findall(".//worldbody//geom[@mesh]"):
        definition = mesh_definitions.get(geom.get("mesh", ""))
        if definition is None:
            asset.warnings.append(f"Geom refers to an unavailable mesh: {geom.get('mesh')}")
            continue
        source_file, scale, refquat = definition
        geom_quat = parse_floats(geom.get("quat"), 4, (1.0, 0.0, 0.0, 0.0))
        instance = MeshInstance(
            source_file=source_file,
            scale=scale,
            pos=parse_floats(geom.get("pos"), 3, (0.0, 0.0, 0.0)),
            quat_wxyz=quaternion_multiply(geom_quat, refquat),
            material=geom.get("material"),
        )
        if mjcf_is_visual(geom):
            asset.visual_meshes.append(instance)
        else:
            asset.collision_meshes.append(instance)

    if not asset.visual_meshes and not asset.collision_meshes and not allow_empty:
        raise ValueError("The MJCF file does not contain usable mesh geoms.")
    if root.find(".//joint") is not None or root.find(".//freejoint") is not None:
        asset.warnings.append("MJCF joints are not preserved by the rigid-MJCF importer.")
    return asset


def write_unit_box_obj(destination: Path) -> None:
    """Write a unit box OBJ centered on the origin for primitive fallback meshes."""
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        "\n".join(
            (
                "v -1 -1 -1",
                "v 1 -1 -1",
                "v 1 1 -1",
                "v -1 1 -1",
                "v -1 -1 1",
                "v 1 -1 1",
                "v 1 1 1",
                "v -1 1 1",
                "f 1 4 3 2",
                "f 5 6 7 8",
                "f 1 2 6 5",
                "f 2 3 7 6",
                "f 3 4 8 7",
                "f 4 1 5 8",
                "",
            )
        ),
        encoding="utf-8",
    )


def materialize_mjcf_primitive_fallback(model_path: Path, output_dir: Path, asset: NormalizedAsset) -> None:
    """Create collision meshes when an MJCF fixture contains only box primitives."""
    if asset.visual_meshes or asset.collision_meshes:
        return
    root = ET.parse(model_path).getroot()
    primitive_index = 0
    for geom in root.findall(".//worldbody//geom"):
        if geom.get("mesh") is not None or mjcf_is_visual(geom):
            continue
        if geom.get("type", "sphere") != "box":
            continue
        size = parse_floats(geom.get("size"), 3, (0.0, 0.0, 0.0))
        if any(value <= 0.0 for value in size):
            continue
        primitive_path = output_dir / "meshes" / "collision" / f"primitive_box_{primitive_index:04d}.obj"
        write_unit_box_obj(primitive_path)
        asset.collision_meshes.append(
            MeshInstance(
                primitive_path,
                scale=size,
                pos=parse_floats(geom.get("pos"), 3, (0.0, 0.0, 0.0)),
                quat_wxyz=parse_floats(geom.get("quat"), 4, (1.0, 0.0, 0.0, 0.0)),
            )
        )
        primitive_index += 1
    if primitive_index:
        asset.warnings.append(f"Converted {primitive_index} box primitive(s) to collision meshes.")


def add_urdf_mesh(parent: ET.Element, tag: str, index: int, instance: MeshInstance, output_dir: Path, material_name: str | None = None) -> None:
    """Add one visual or collision mesh element to a generated URDF link."""
    element = ET.SubElement(parent, tag, name=f"{tag}_{index:03d}")
    rpy = rpy_from_wxyz(instance.quat_wxyz)
    ET.SubElement(element, "origin", xyz=text_vector(instance.pos), rpy=text_vector(rpy))
    geometry = ET.SubElement(element, "geometry")
    ET.SubElement(
        geometry,
        "mesh",
        filename=relative_reference(instance.source_file, output_dir),
        scale=text_vector(instance.scale),
    )
    # Add material reference for visual meshes
    if tag == "visual" and material_name is not None:
        ET.SubElement(element, "material", name=material_name)


def write_rigid_urdf(asset: NormalizedAsset, output_dir: Path, mass_kg: float) -> None:
    """Write a single-link URDF representation of a normalized rigid object."""
    root = ET.Element("robot", name=sanitize_name(asset.asset_id))

    # Add material definitions with textures at the robot level
    material_names: dict[str, str] = {}
    for index, (texture_name, texture_path) in enumerate(asset.textures.items()):
        for source_material, source_texture in asset.material_textures.items():
            if source_texture == texture_name and source_material not in material_names:
                material_name = f"material_{len(material_names):03d}"
                material_names[source_material] = material_name
                material_elem = ET.SubElement(root, "material", name=material_name)
                texture_elem = ET.SubElement(material_elem, "texture", filename=relative_reference(texture_path, output_dir))

    link = ET.SubElement(root, "link", name="object")
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", xyz="0 0 0", rpy="0 0 0")
    ET.SubElement(inertial, "mass", value=f"{mass_kg:.10g}")
    inertia = max(mass_kg * 1.0e-4, 1.0e-6)
    ET.SubElement(inertial, "inertia", ixx=f"{inertia:.10g}", ixy="0", ixz="0", iyy=f"{inertia:.10g}", iyz="0", izz=f"{inertia:.10g}")

    # Add visual meshes with material references
    for index, instance in enumerate(asset.visual_meshes):
        material_name = material_names.get(instance.material) if instance.material else None
        add_urdf_mesh(link, "visual", index, instance, output_dir, material_name)

    # Add collision meshes
    for index, instance in enumerate(asset.collision_meshes):
        add_urdf_mesh(link, "collision", index, instance, output_dir)

    (output_dir / "model.urdf").write_bytes(xml_bytes(root))


def write_rigid_mjcf(asset: NormalizedAsset, output_dir: Path, mass_kg: float, free_root: bool) -> None:
    """Write a standalone MJCF representation of a normalized rigid object."""
    root = ET.Element("mujoco", model=sanitize_name(asset.asset_id))
    ET.SubElement(root, "compiler", angle="radian")
    asset_element = ET.SubElement(root, "asset")
    mesh_names: dict[MeshInstance, str] = {}

    # Filter out unusable meshes and build mesh definitions
    usable_visual_meshes = [m for m in asset.visual_meshes if mjcf_mesh_is_usable(m)]
    usable_collision_meshes = [m for m in asset.collision_meshes if mjcf_mesh_is_usable(m)]

    # Track skipped meshes
    if len(usable_visual_meshes) < len(asset.visual_meshes):
        skipped = len(asset.visual_meshes) - len(usable_visual_meshes)
        asset.warnings.append(f"Skipped {skipped} degenerate visual mesh(es) for MJCF")
    if len(usable_collision_meshes) < len(asset.collision_meshes):
        skipped = len(asset.collision_meshes) - len(usable_collision_meshes)
        asset.warnings.append(f"Skipped {skipped} degenerate collision mesh(es) for MJCF")

    all_meshes = [*usable_visual_meshes, *usable_collision_meshes]
    for index, instance in enumerate(all_meshes):
        mesh_name = f"mesh_{index:03d}"
        mesh_names[instance] = mesh_name
        ET.SubElement(
            asset_element,
            "mesh",
            name=mesh_name,
            file=relative_reference(instance.source_file, output_dir),
            scale=text_vector(instance.scale),
        )

    material_names: dict[str, str] = {}
    for index, (texture_name, texture_path) in enumerate(asset.textures.items()):
        exported_texture = f"texture_{index:03d}"
        ET.SubElement(asset_element, "texture", name=exported_texture, type="2d", file=relative_reference(texture_path, output_dir))
        for source_material, source_texture in asset.material_textures.items():
            if source_texture == texture_name:
                exported_material = f"material_{len(material_names):03d}"
                material_names[source_material] = exported_material
                ET.SubElement(asset_element, "material", name=exported_material, texture=exported_texture)

    worldbody = ET.SubElement(root, "worldbody")
    body = ET.SubElement(worldbody, "body", name="object")
    if free_root:
        ET.SubElement(body, "freejoint", name="object_free")
    inertia = max(mass_kg * 1.0e-4, 1.0e-6)
    ET.SubElement(
        body,
        "inertial",
        pos="0 0 0",
        mass=f"{mass_kg:.10g}",
        diaginertia=f"{inertia:.10g} {inertia:.10g} {inertia:.10g}",
    )

    for instance in usable_visual_meshes:
        attributes = {
            "type": "mesh",
            "mesh": mesh_names[instance],
            "pos": text_vector(instance.pos),
            "quat": text_vector(instance.quat_wxyz),
            "contype": "0",
            "conaffinity": "0",
            "group": "1",
        }
        if instance.material in material_names:
            attributes["material"] = material_names[instance.material]
        ET.SubElement(body, "geom", **attributes)
    for instance in usable_collision_meshes:
        ET.SubElement(
            body,
            "geom",
            type="mesh",
            mesh=mesh_names[instance],
            pos=text_vector(instance.pos),
            quat=text_vector(instance.quat_wxyz),
            friction="0.95 0.3 0.1",
        )
    (output_dir / "model.xml").write_bytes(xml_bytes(root))


def mesh_instances_from_urdf(
    link: ET.Element, tag: str, asset_dir: Path, warnings: list[str], localizer: FileLocalizer
) -> list[MeshInstance]:
    """Extract visual or collision mesh instances from one URDF link."""
    instances: list[MeshInstance] = []
    for shape in link.findall(tag):
        mesh = shape.find("./geometry/mesh")
        if mesh is None:
            continue
        source_file = safe_source_file(asset_dir, mesh.get("filename", ""), warnings)
        if source_file is None:
            continue
        local_file = localizer.localize_mesh(source_file, "visual" if tag == "visual" else "collision")
        origin = shape.find("origin")
        xyz = parse_floats(origin.get("xyz") if origin is not None else None, 3, (0.0, 0.0, 0.0))
        rpy = parse_floats(origin.get("rpy") if origin is not None else None, 3, (0.0, 0.0, 0.0))
        roll, pitch, yaw = rpy
        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
        quat = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)
        instances.append(MeshInstance(local_file, parse_floats(mesh.get("scale"), 3, (1.0, 1.0, 1.0)), xyz, quat))
    return instances


def quaternion_rotate_vector(
    quaternion: tuple[float, float, float, float], vector: tuple[float, float, float]
) -> tuple[float, float, float]:
    """Rotate one vector by a normalized WXYZ quaternion."""
    w, x, y, z = quaternion
    vx, vy, vz = vector
    cross_x = y * vz - z * vy
    cross_y = z * vx - x * vz
    cross_z = x * vy - y * vx
    double_cross_x = y * cross_z - z * cross_y
    double_cross_y = z * cross_x - x * cross_z
    double_cross_z = x * cross_y - y * cross_x
    return (
        vx + 2.0 * (w * cross_x + double_cross_x),
        vy + 2.0 * (w * cross_y + double_cross_y),
        vz + 2.0 * (w * cross_z + double_cross_z),
    )


def obj_mesh_bounds(source_file: Path, scale: tuple[float, float, float]) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    """Return scaled OBJ bounds, or ``None`` when a mesh cannot be inspected."""
    if source_file.suffix.lower() != ".obj":
        return None
    lower = [math.inf, math.inf, math.inf]
    upper = [-math.inf, -math.inf, -math.inf]
    try:
        for line in source_file.read_text(encoding="utf-8", errors="replace").splitlines():
            parts = line.split()
            if len(parts) < 4 or parts[0] != "v":
                continue
            for index, value in enumerate(parts[1:4]):
                coordinate = float(value) * scale[index]
                lower[index] = min(lower[index], coordinate)
                upper[index] = max(upper[index], coordinate)
    except (OSError, ValueError):
        return None
    if any(not math.isfinite(value) for value in [*lower, *upper]):
        return None
    return (tuple(lower), tuple(upper))


@lru_cache(maxsize=None)
def obj_mesh_vertex_and_area(source_file: Path) -> tuple[int, float] | None:
    """Return OBJ vertex count and triangle area for MuJoCo mesh validation."""
    if source_file.suffix.lower() != ".obj":
        return None
    vertices: list[tuple[float, float, float]] = []
    faces: list[tuple[int, ...]] = []
    try:
        for line in source_file.read_text(encoding="utf-8", errors="replace").splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[0] == "v":
                vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
            elif len(parts) >= 4 and parts[0] == "f":
                indices = tuple(int(part.split("/", 1)[0]) for part in parts[1:])
                faces.append(indices)
    except (OSError, ValueError):
        return None
    area = 0.0
    for face in faces:
        resolved = tuple(index - 1 if index > 0 else len(vertices) + index for index in face)
        if any(index < 0 or index >= len(vertices) for index in resolved):
            return None
        first = vertices[resolved[0]]
        for index in range(1, len(resolved) - 1):
            second = vertices[resolved[index]]
            third = vertices[resolved[index + 1]]
            edge_a = tuple(second[axis] - first[axis] for axis in range(3))
            edge_b = tuple(third[axis] - first[axis] for axis in range(3))
            cross = (
                edge_a[1] * edge_b[2] - edge_a[2] * edge_b[1],
                edge_a[2] * edge_b[0] - edge_a[0] * edge_b[2],
                edge_a[0] * edge_b[1] - edge_a[1] * edge_b[0],
            )
            area += math.sqrt(sum(component * component for component in cross)) * 0.5
    return len(vertices), area


def mjcf_mesh_is_usable(instance: MeshInstance) -> bool:
    """Return whether one visual mesh has enough non-degenerate geometry for MuJoCo."""
    if instance.source_file.suffix.lower() not in SUPPORTED_MJCF_MESH_SUFFIXES:
        return False
    details = obj_mesh_vertex_and_area(instance.source_file)
    if details is None:
        return instance.source_file.suffix.lower() != ".obj"
    vertex_count, area = details
    # MuJoCo requires at least 4 vertices and a minimum surface area
    if vertex_count < 4:
        return False
    # Calculate scaled area more robustly - use product of all three scale factors
    # for volume-related checks, and the maximum pairwise product for surface area
    scale_x, scale_y, scale_z = abs(instance.scale[0]), abs(instance.scale[1]), abs(instance.scale[2])
    scaled_area = area * max(scale_x * scale_y, scale_x * scale_z, scale_y * scale_z)
    # MuJoCo's minimum volume threshold is roughly 1e-14, but surface area should
    # be at least 1e-10 m² (0.1 mm²) to avoid numerical issues
    return scaled_area > 1.0e-10


def link_mesh_bounds(instances: Iterable[MeshInstance]) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    """Return conservative link-local bounds for the inspectable mesh instances."""
    lower = [math.inf, math.inf, math.inf]
    upper = [-math.inf, -math.inf, -math.inf]
    found = False
    for instance in instances:
        bounds = obj_mesh_bounds(instance.source_file, instance.scale)
        if bounds is None:
            continue
        mesh_lower, mesh_upper = bounds
        for x in (mesh_lower[0], mesh_upper[0]):
            for y in (mesh_lower[1], mesh_upper[1]):
                for z in (mesh_lower[2], mesh_upper[2]):
                    rotated = quaternion_rotate_vector(instance.quat_wxyz, (x, y, z))
                    for index, coordinate in enumerate(rotated):
                        translated = coordinate + instance.pos[index]
                        lower[index] = min(lower[index], translated)
                        upper[index] = max(upper[index], translated)
        found = True
    return (tuple(lower), tuple(upper)) if found else None


def fallback_link_inertial(instances: Iterable[MeshInstance]) -> dict[str, str]:
    """Create a valid cuboid inertial model from link geometry or a small default."""
    bounds = link_mesh_bounds(instances)
    if bounds is None:
        center = (0.0, 0.0, 0.0)
        dimensions = (MINIMUM_INERTIAL_DIMENSION_M,) * 3
    else:
        lower, upper = bounds
        center = tuple((low + high) * 0.5 for low, high in zip(lower, upper))
        dimensions = tuple(max(high - low, MINIMUM_INERTIAL_DIMENSION_M) for low, high in zip(lower, upper))
    dx, dy, dz = dimensions
    mass = DEFAULT_ARTICULATED_LINK_MASS_KG
    inertia = (
        mass * (dy * dy + dz * dz) / 12.0,
        mass * (dx * dx + dz * dz) / 12.0,
        mass * (dx * dx + dy * dy) / 12.0,
    )
    return {"pos": text_vector(center), "mass": f"{mass:.10g}", "diaginertia": text_vector(inertia)}


def urdf_link_inertial(link: ET.Element, instances: Iterable[MeshInstance]) -> dict[str, str]:
    """Return a source inertial when valid, otherwise generate a safe fallback."""
    inertial = link.find("inertial")
    if inertial is None:
        return fallback_link_inertial(instances)
    mass = inertial.find("mass")
    tensor = inertial.find("inertia")
    if mass is None or tensor is None:
        return fallback_link_inertial(instances)
    try:
        mass_value = float(mass.get("value", ""))
        ixx = float(tensor.get("ixx", ""))
        iyy = float(tensor.get("iyy", ""))
        izz = float(tensor.get("izz", ""))
        ixy = float(tensor.get("ixy", "0"))
        ixz = float(tensor.get("ixz", "0"))
        iyz = float(tensor.get("iyz", "0"))
    except ValueError:
        return fallback_link_inertial(instances)
    if not all(math.isfinite(value) for value in (mass_value, ixx, iyy, izz, ixy, ixz, iyz)) or mass_value <= 0.0:
        return fallback_link_inertial(instances)
    origin = inertial.find("origin")
    try:
        position = parse_floats(origin.get("xyz") if origin is not None else None, 3, (0.0, 0.0, 0.0))
    except ValueError:
        return fallback_link_inertial(instances)
    # MuJoCo's fullinertia ordering is diagonal terms followed by xy, xz, yz.
    return {"pos": text_vector(position), "mass": f"{mass_value:.10g}", "fullinertia": text_vector((ixx, iyy, izz, ixy, ixz, iyz))}


def collision_box_attributes(instance: MeshInstance, warnings: list[str]) -> dict[str, str]:
    """Create a stable oriented box collision proxy for an arbitrary mesh."""
    bounds = obj_mesh_bounds(instance.source_file, instance.scale)
    if bounds is None:
        warnings.append(f"Used a default box collision proxy for unreadable mesh: {instance.source_file}")
        center = (0.0, 0.0, 0.0)
        half_extents = (0.05, 0.05, 0.05)
    else:
        lower, upper = bounds
        center = tuple((low + high) * 0.5 for low, high in zip(lower, upper))
        half_extents = tuple(max((high - low) * 0.5, MINIMUM_COLLISION_HALF_EXTENT_M) for low, high in zip(lower, upper))
    rotated_center = quaternion_rotate_vector(instance.quat_wxyz, center)
    position = tuple(instance.pos[index] + rotated_center[index] for index in range(3))
    return {"type": "box", "pos": text_vector(position), "quat": text_vector(instance.quat_wxyz), "size": text_vector(half_extents), "friction": "0.95 0.3 0.1"}


def sanitized_joint_axis(axis: ET.Element | None, joint_name: str, warnings: list[str]) -> str:
    """Return a finite non-zero joint axis, falling back for malformed source data."""
    value = axis.get("xyz", "0 0 1") if axis is not None else "0 0 1"
    try:
        components = parse_floats(value, 3, (0.0, 0.0, 1.0))
    except ValueError:
        warnings.append(f"Replaced malformed axis on joint '{joint_name}' with 0 0 1.")
        return "0 0 1"
    magnitude = math.sqrt(sum(component * component for component in components))
    if not math.isfinite(magnitude) or magnitude <= 1.0e-12:
        warnings.append(f"Replaced zero-length axis on joint '{joint_name}' with 0 0 1.")
        return "0 0 1"
    return text_vector(tuple(component / magnitude for component in components))


def joint_limit_attributes(limit: ET.Element | None, joint_name: str, warnings: list[str]) -> dict[str, str]:
    """Return an MJCF range only when the source limits are finite and ordered."""
    if limit is None or limit.get("lower") is None or limit.get("upper") is None:
        return {}
    try:
        lower = float(limit.get("lower", ""))
        upper = float(limit.get("upper", ""))
    except ValueError:
        warnings.append(f"Ignored malformed limits on joint '{joint_name}'.")
        return {}
    if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
        warnings.append(f"Ignored unordered limits on joint '{joint_name}'.")
        return {}
    return {"limited": "true", "range": text_vector((lower, upper))}


def write_normalized_urdf(source_path: Path, output_dir: Path, localizer: FileLocalizer) -> list[str]:
    """Copy a URDF while rewriting its mesh references relative to its output."""
    warnings: list[str] = []
    root = ET.parse(source_path).getroot()
    for link_index, link in enumerate(root.findall("link")):
        for role in ("visual", "collision"):
            for shape_index, shape in enumerate(list(link.findall(role))):
                shape.set("name", f"{role}_{link_index:04d}_{shape_index:04d}")
                mesh = shape.find("./geometry/mesh[@filename]")
                if mesh is None:
                    continue
                source_file = safe_source_file(source_path.parent, mesh.get("filename", ""), warnings)
                if source_file is None:
                    warnings.append(f"Removed {role} with an unavailable mesh: {mesh.get('filename')}")
                    link.remove(shape)
                    continue
                local_file = localizer.localize_mesh(source_file, role)
                mesh.set("filename", relative_reference(local_file, output_dir))
    for material in root.findall(".//material"):
        texture = material.find("texture[@filename]")
        if texture is None:
            continue
        source_file = safe_source_file(source_path.parent, texture.get("filename", ""), warnings)
        if source_file is None:
            material.remove(texture)
            warnings.append(f"Removed material texture with an unavailable file: {texture.get('filename')}")
            continue
        local_file = localizer.localize_texture(source_file)
        texture.set("filename", relative_reference(local_file, output_dir))
    (output_dir / "model.urdf").write_bytes(xml_bytes(root))
    return warnings


def urdf_joint_data(root: ET.Element) -> tuple[dict[str, ET.Element], dict[str, ET.Element], set[str]]:
    """Index URDF links and joints and identify link-tree roots."""
    links = {link.get("name", ""): link for link in root.findall("link")}
    children: dict[str, ET.Element] = {}
    child_names: set[str] = set()
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link"):
            children[child.get("link", "")] = joint
            child_names.add(child.get("link", ""))
    return links, children, set(links) - child_names


def write_urdf_mjcf(
    source_path: Path, output_dir: Path, asset_id: str, free_root: bool, localizer: FileLocalizer
) -> list[str]:
    """Convert the kinematic subset of a URDF into a corresponding MJCF file."""
    warnings: list[str] = []
    source_root = ET.parse(source_path).getroot()
    links, incoming_joints, roots = urdf_joint_data(source_root)
    if not roots:
        raise ValueError("The URDF has no root link.")
    mjcf_root = ET.Element("mujoco", model=sanitize_name(asset_id))
    ET.SubElement(
        mjcf_root,
        "compiler",
        angle="radian",
        inertiafromgeom="false",
        balanceinertia="true",
        boundmass="0.0001",
        boundinertia="1e-8",
    )
    mjcf_assets = ET.SubElement(mjcf_root, "asset")
    mesh_names: dict[tuple[Path, tuple[float, float, float]], str] = {}

    def mesh_name(instance: MeshInstance) -> str:
        """Create or reuse an MJCF mesh declaration for a URDF mesh instance."""
        key = (instance.source_file, instance.scale)
        if key in mesh_names:
            return mesh_names[key]
        if instance.source_file.suffix.lower() not in SUPPORTED_MJCF_MESH_SUFFIXES:
            warnings.append(f"MJCF may not load {instance.source_file.suffix} mesh: {instance.source_file}")
        name = f"mesh_{len(mesh_names):04d}"
        mesh_names[key] = name
        # Visual meshes may be open surfaces.  Shell inertia prevents MuJoCo
        # from rejecting those assets while it computes unused mesh volume.
        ET.SubElement(
            mjcf_assets,
            "mesh",
            name=name,
            file=relative_reference(instance.source_file, output_dir),
            scale=text_vector(instance.scale),
            inertia="shell",
        )
        return name

    children_by_parent: dict[str, list[ET.Element]] = {}
    for joint in source_root.findall("joint"):
        parent = joint.find("parent")
        if parent is not None and parent.get("link"):
            children_by_parent.setdefault(parent.get("link", ""), []).append(joint)

    def add_link(link_name: str, parent_body: ET.Element, joint: ET.Element | None, is_root: bool) -> None:
        """Recursively add a URDF link, its geometry, and its child joints to MJCF."""
        attributes = {"name": sanitize_name(link_name)}
        if joint is not None:
            origin = joint.find("origin")
            xyz = parse_floats(origin.get("xyz") if origin is not None else None, 3, (0.0, 0.0, 0.0))
            rpy = parse_floats(origin.get("rpy") if origin is not None else None, 3, (0.0, 0.0, 0.0))
            roll, pitch, yaw = rpy
            cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
            cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
            cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
            attributes["pos"] = text_vector(xyz)
            attributes["quat"] = text_vector((cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy))
        body = ET.SubElement(parent_body, "body", **attributes)
        if is_root and free_root:
            ET.SubElement(body, "freejoint", name=f"{sanitize_name(link_name)}_free")
        if joint is not None and joint.get("type") not in {"fixed", None}:
            joint_type = "slide" if joint.get("type") == "prismatic" else "hinge"
            joint_name = joint.get("name", link_name)
            axis = joint.find("axis")
            joint_attributes = {"name": sanitize_name(joint_name), "type": joint_type, "axis": sanitized_joint_axis(axis, joint_name, warnings)}
            limit = joint.find("limit")
            joint_attributes.update(joint_limit_attributes(limit, joint_name, warnings))
            ET.SubElement(body, "joint", **joint_attributes)
        link = links[link_name]
        visuals = mesh_instances_from_urdf(link, "visual", source_path.parent, warnings, localizer)
        collisions = mesh_instances_from_urdf(link, "collision", source_path.parent, warnings, localizer)
        ET.SubElement(body, "inertial", **urdf_link_inertial(link, [*visuals, *collisions]))
        for instance in visuals:
            if not mjcf_mesh_is_usable(instance):
                warnings.append(f"Skipped invalid MJCF visual mesh: {instance.source_file}")
                continue
            ET.SubElement(body, "geom", type="mesh", mesh=mesh_name(instance), pos=text_vector(instance.pos), quat=text_vector(instance.quat_wxyz), contype="0", conaffinity="0", group="1")
        for instance in collisions:
            ET.SubElement(body, "geom", **collision_box_attributes(instance, warnings))
        for child_joint in children_by_parent.get(link_name, []):
            child = child_joint.find("child")
            if child is not None and child.get("link") in links:
                add_link(child.get("link", ""), body, child_joint, False)

    worldbody = ET.SubElement(mjcf_root, "worldbody")
    for root_link in sorted(roots):
        add_link(root_link, worldbody, incoming_joints.get(root_link), True)
    (output_dir / "model.xml").write_bytes(xml_bytes(mjcf_root))
    return warnings


def write_metadata(
    asset: NormalizedAsset, output_dir: Path, mass_kg: float, free_root: bool, raw_id: str, object_name: str, index: int
) -> None:
    """Write the engine-neutral description and original-source provenance."""
    def mesh_record(instance: MeshInstance) -> dict[str, object]:
        """Convert one mesh instance into JSON-safe manifest data."""
        return {
            "file": relative_reference(instance.source_file, output_dir),
            "scale": list(instance.scale),
            "position_m": list(instance.pos),
            "quaternion_wxyz": list(instance.quat_wxyz),
            "material": instance.material,
        }

    payload = {
        "schema_version": 1,
        "id": asset.asset_id,
        "source_id": raw_id,
        "source": asset.source,
        "object_name": object_name,
        "index": index,
        "source_path": str(asset.source_path),
        "kind": asset.kind,
        "units": "m",
        "up_axis": "Z",
        "root_mobility": "free" if free_root else "fixed",
        "mass_kg": mass_kg,
        "visual_meshes": [mesh_record(instance) for instance in asset.visual_meshes],
        "collision_meshes": [mesh_record(instance) for instance in asset.collision_meshes],
        "warnings": asset.warnings,
    }
    (output_dir / "asset.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    source_payload = {"source": asset.source, "source_id": raw_id, "path": str(asset.source_path)}
    (output_dir / "source.json").write_text(json.dumps(source_payload, indent=2) + "\n", encoding="utf-8")


def source_entries(objects_root: Path, sources: set[str]) -> list[CatalogEntry]:
    """Discover raw models and assign source/object/zero-padded-index catalog IDs."""
    entries: list[CatalogEntry] = []
    for source in sorted(sources):
        source_dir = objects_root / "original" / source
        if not source_dir.is_dir():
            continue
        for model_path in sorted(source_dir.rglob("model.xml")):
            raw_id = "/".join(model_path.parent.relative_to(objects_root).parts)
            entries.append(CatalogEntry(source, raw_id, object_name_for_path(objects_root, source, model_path, "mjcf"), model_path, "mjcf"))
        for model_path in sorted(source_dir.rglob("*.urdf")):
            raw_id = "/".join(model_path.parent.relative_to(objects_root).parts)
            entries.append(CatalogEntry(source, raw_id, object_name_for_path(objects_root, source, model_path, "urdf"), model_path, "urdf"))
    for asset_dir in glb_asset_directories(objects_root, sources):
        object_name = object_name_for_path(objects_root, "robotwin", asset_dir, "glb")
        for visual_file in sorted((asset_dir / "visual").glob("*.glb")):
            raw_id = "/".join((*asset_dir.relative_to(objects_root).parts, visual_file.stem))
            entries.append(CatalogEntry("robotwin", raw_id, object_name, asset_dir, "glb", visual_file.stem))

    grouped: dict[tuple[str, str], list[CatalogEntry]] = defaultdict(list)
    for entry in entries:
        grouped[(entry.source, entry.object_name)].append(entry)
    numbered: list[CatalogEntry] = []
    for key, group in grouped.items():
        width = max(2, len(str(len(group))))
        for index, entry in enumerate(sorted(group, key=lambda item: item.raw_id), start=1):
            numbered.append(CatalogEntry(entry.source, entry.raw_id, entry.object_name, entry.entry_path, entry.entry_kind, entry.variant_name, index, width))
    return sorted(numbered, key=lambda entry: entry.catalog_id)


def write_glb_asset(entry: CatalogEntry, output_root: Path, mass_kg: float, free_root: bool, force: bool) -> dict[str, object]:
    """Convert one GLB-only RobotWin asset to OBJ and paired model files."""
    asset_dir = entry.entry_path
    output_dir = output_root / entry.source / entry.object_name / f"{entry.index:0{entry.index_width}d}"
    if output_dir.exists() and not force:
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "skipped", "reason": "output exists"}
    try:
        import trimesh
    except ImportError as error:
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "failed", "reason": f"trimesh is required for GLB conversion: {error}"}

    if output_dir.exists():
        shutil.rmtree(output_dir)
    visual_file = asset_dir / "visual" / f"{entry.variant_name}.glb"
    collision_file = asset_dir / "collision" / f"{entry.variant_name}.glb"
    if not visual_file.is_file():
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "skipped", "reason": "missing visual GLB file"}
    asset = NormalizedAsset(asset_id=entry.catalog_id, source=entry.source, source_path=asset_dir)

    def convert(files: list[Path], kind: str) -> list[MeshInstance]:
        """Export Y-up RobotWin GLBs with the pose needed for canonical Z-up output."""
        converted: list[MeshInstance] = []
        target_dir = output_dir / "meshes" / kind
        target_dir.mkdir(parents=True, exist_ok=True)
        for source_file in files:
            target_file = target_dir / f"{source_file.stem}.obj"
            loaded = trimesh.load(source_file, force="mesh")
            mesh = loaded.dump(concatenate=True) if isinstance(loaded, trimesh.Scene) else loaded
            mesh.export(target_file)
            converted.append(MeshInstance(target_file, quat_wxyz=ROBOTWIN_Y_UP_TO_Z_UP_QUAT))
        return converted

    try:
        asset.visual_meshes = convert([visual_file], "visual")
        asset.collision_meshes = convert([collision_file] if collision_file.is_file() else [], "collision")
        localize_rigid_asset(asset, output_dir)
        write_rigid_urdf(asset, output_dir, mass_kg)
        write_rigid_mjcf(asset, output_dir, mass_kg, free_root)
        write_metadata(asset, output_dir, mass_kg, free_root, entry.raw_id, entry.object_name, entry.index)
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "converted", "kind": "rigid_glb"}
    except Exception as error:  # noqa: BLE001 - individual corrupt source files should not stop a dataset run.
        shutil.rmtree(output_dir, ignore_errors=True)
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "failed", "reason": str(error)}


def glb_asset_directories(objects_root: Path, sources: set[str]) -> Iterable[Path]:
    """Find native RobotWin GLB assets that do not already have a URDF model."""
    if "robotwin" not in sources:
        return []
    robotwin = objects_root / "original" / "robotwin"
    directories: list[Path] = []
    for visual_dir in robotwin.rglob("visual"):
        asset_dir = visual_dir.parent
        if (asset_dir / "mobility.urdf").exists() or not list(visual_dir.glob("*.glb")):
            continue
        if (asset_dir / "collision").is_dir():
            directories.append(asset_dir)
    return sorted(set(directories))


def normalize_model(entry: CatalogEntry, output_root: Path, mass_kg: float, free_root: bool, force: bool) -> dict[str, object]:
    """Normalize one raw MJCF or URDF source model without touching raw files."""
    model_path = entry.entry_path
    output_dir = output_root / entry.source / entry.object_name / f"{entry.index:0{entry.index_width}d}"
    if output_dir.exists() and not force:
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "skipped", "reason": "output exists"}
    try:
        if output_dir.exists():
            shutil.rmtree(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        if entry.entry_kind == "mjcf":
            asset = extract_mjcf_asset(model_path, entry.source, entry.catalog_id, allow_empty=True)
            materialize_mjcf_primitive_fallback(model_path, output_dir, asset)
            if not asset.visual_meshes and not asset.collision_meshes:
                raise ValueError("The MJCF file does not contain usable mesh or box geoms.")
            localize_rigid_asset(asset, output_dir)
            write_rigid_urdf(asset, output_dir, mass_kg)
            write_rigid_mjcf(asset, output_dir, mass_kg, free_root)
            write_metadata(asset, output_dir, mass_kg, free_root, entry.raw_id, entry.object_name, entry.index)
            return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "converted", "kind": "rigid_mjcf", "warnings": asset.warnings}
        localizer = FileLocalizer(output_dir)
        urdf_warnings = write_normalized_urdf(model_path, output_dir, localizer)
        mjcf_warnings = write_urdf_mjcf(model_path, output_dir, entry.catalog_id, free_root, localizer)
        asset = NormalizedAsset(asset_id=entry.catalog_id, source=entry.source, source_path=model_path.parent, kind="articulated", warnings=[*urdf_warnings, *mjcf_warnings])
        write_metadata(asset, output_dir, mass_kg, free_root, entry.raw_id, entry.object_name, entry.index)
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "converted", "kind": "articulated_urdf", "warnings": asset.warnings}
    except Exception as error:  # noqa: BLE001 - report malformed third-party assets and continue the batch.
        shutil.rmtree(output_dir, ignore_errors=True)
        return {"id": entry.catalog_id, "source_id": entry.raw_id, "status": "failed", "reason": str(error)}


def parse_arguments() -> argparse.Namespace:
    """Parse command-line options for a safe, repeatable normalization run."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sources", nargs="+", choices=SOURCE_NAMES, default=list(SOURCE_NAMES), help="Raw collections to normalize.")
    parser.add_argument("--output", type=Path, default=None, help="Output directory; defaults to assets/objects/normalized.")
    parser.add_argument("--mass-kg", type=float, default=1.0, help="Fallback mass for generated rigid models.")
    parser.add_argument("--fixed-root", action="store_true", help="Generate fixed-root MJCF bodies instead of free bodies.")
    parser.add_argument("--force", action="store_true", help="Replace an existing generated asset directory.")
    parser.add_argument("--dry-run", action="store_true", help="Report model entry points without writing generated files.")
    parser.add_argument("--repair", action="store_true", help="Repair generated MJCF compatibility issues without recopying assets.")
    parser.add_argument("--rebuild-material-bundles", action="store_true", help="Deprecated compatibility flag; --repair now always rebuilds legacy OBJ material bundles.")
    return parser.parse_args()


def repair_mjcf_inertial_positions(output_root: Path) -> int:
    """Add MuJoCo's required inertial position attribute to generated MJCF files."""
    repaired = 0
    for model_path in output_root.rglob("model.xml"):
        root = ET.parse(model_path).getroot()
        changed = False
        for inertial in root.findall(".//inertial"):
            if inertial.get("pos") is None:
                inertial.set("pos", "0 0 0")
                changed = True
        if changed:
            model_path.write_bytes(xml_bytes(root))
            repaired += 1
    return repaired


def repair_normalized_urdfs(output_root: Path, sources: set[str]) -> tuple[int, list[tuple[Path, Path, str, bool]]]:
    """Repair selected generated URDF files and queue their MJCF files for rebuild."""
    repaired = 0
    rebuild_mjcf: list[tuple[Path, Path, str, bool]] = []
    for metadata_path in output_root.rglob("asset.json"):
        asset_directory = metadata_path.parent
        urdf_path = asset_directory / "model.urdf"
        source_path = asset_directory / "source.json"
        if not urdf_path.is_file() or not source_path.is_file():
            continue
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            source = json.loads(source_path.read_text(encoding="utf-8"))
            raw_directory = Path(source["path"])
        except (OSError, KeyError, TypeError, json.JSONDecodeError):
            continue
        if metadata.get("source") not in sources:
            continue
        raw_urdf = raw_directory / "mobility.urdf"
        if not raw_urdf.is_file():
            raw_urdf = raw_directory / "model.urdf"
        if metadata.get("kind") != "articulated" or not raw_urdf.is_file():
            continue
        root = ET.parse(urdf_path).getroot()
        localizer = FileLocalizer(asset_directory)
        changed = False
        geometry_changed = False
        for link_index, link in enumerate(root.findall("link")):
            for role in ("visual", "collision"):
                for shape_index, shape in enumerate(list(link.findall(role))):
                    name = f"{role}_{link_index:04d}_{shape_index:04d}"
                    if shape.get("name") != name:
                        shape.set("name", name)
                        changed = True
                    mesh = shape.find("./geometry/mesh[@filename]")
                    if mesh is None:
                        continue
                    reference = mesh.get("filename", "")
                    if not reference.startswith("/") and (asset_directory / reference).is_file():
                        continue
                    resolved = safe_source_file(raw_directory, reference, [])
                    if resolved is None:
                        link.remove(shape)
                    else:
                        local_file = localizer.localize_mesh(resolved, role)
                        mesh.set("filename", relative_reference(local_file, asset_directory))
                    changed = True
                    geometry_changed = True
        for material in root.findall(".//material"):
            texture = material.find("texture[@filename]")
            if texture is None:
                continue
            reference = texture.get("filename", "")
            if not reference.startswith("/") and (asset_directory / reference).is_file():
                continue
            resolved = safe_source_file(raw_directory, reference, [])
            if resolved is None:
                material.remove(texture)
            else:
                local_file = localizer.localize_texture(resolved)
                texture.set("filename", relative_reference(local_file, asset_directory))
            changed = True
        if changed:
            urdf_path.write_bytes(xml_bytes(root))
            repaired += 1
        # Rebuild every articulated MJCF.  In addition to path repairs, this
        # applies updated dynamics and collision-proxy rules without copying
        # any of the already-localized meshes again.
        rebuild_mjcf.append((asset_directory, urdf_path, str(metadata.get("id", "asset")), metadata.get("root_mobility") == "free"))
    return repaired, rebuild_mjcf


def rebuild_repaired_mjcf(entries: list[tuple[Path, Path, str, bool]]) -> int:
    """Regenerate MJCF only for URDF assets whose repaired geometry changed."""
    rebuilt = 0
    for asset_directory, raw_urdf, asset_id, free_root in entries:
        write_urdf_mjcf(raw_urdf, asset_directory, asset_id, free_root, FileLocalizer(asset_directory))
        rebuilt += 1
    return rebuilt


def repair_obj_material_bundles(output_root: Path, sources: set[str]) -> int:
    """Move legacy copied MTL files beside OBJ meshes for cross-engine texture lookup."""
    repaired = 0
    for metadata_path in output_root.rglob("asset.json"):
        asset_directory = metadata_path.parent
        relative = asset_directory.relative_to(output_root)
        if not relative.parts or relative.parts[0] not in sources:
            continue
        localizer = FileLocalizer(asset_directory)
        for obj_path in asset_directory.glob("meshes/visual/*.obj"):
            lines = obj_path.read_text(encoding="utf-8", errors="replace").splitlines()
            rewritten: list[str] = []
            changed = False
            for line in lines:
                match = re.match(r"^(\s*mtllib\s+)(.+?)\s*$", line, flags=re.IGNORECASE)
                if not match:
                    rewritten.append(line)
                    continue
                local_materials: list[str] = []
                for material_name in match.group(2).split():
                    source_material = (obj_path.parent / material_name).resolve()
                    if not source_material.is_file():
                        continue
                    if source_material.parent == obj_path.parent:
                        local_materials.append(material_name)
                    else:
                        local_materials.append(relative_reference(localizer._localize_material(source_material, obj_path.parent), obj_path.parent))
                        changed = True
                rewritten.append(f"{match.group(1)}{' '.join(local_materials)}" if local_materials else f"# {line}")
            if changed:
                obj_path.write_text("\n".join(rewritten) + "\n", encoding="utf-8")
                repaired += 1
    return repaired


def repair_legacy_mujoco_texture_paths(output_root: Path, sources: set[str]) -> int:
    """Make legacy root-material texture paths resolvable from their OBJ meshes."""
    repaired = 0
    for metadata_path in output_root.rglob("asset.json"):
        asset_directory = metadata_path.parent
        relative = asset_directory.relative_to(output_root)
        if not relative.parts or relative.parts[0] not in sources:
            continue
        for material_path in (asset_directory / "materials").glob("*.mtl"):
            lines = material_path.read_text(encoding="utf-8", errors="replace").splitlines()
            rewritten: list[str] = []
            changed = False
            for line in lines:
                match = re.match(r"^(\s*(?:map_Kd|map_d|bump|norm|disp)\s+)(.+?)\s*$", line, flags=re.IGNORECASE)
                if not match:
                    rewritten.append(line)
                    continue
                parts = match.group(2).split()
                source_texture = (material_path.parent / parts[-1]).resolve() if parts else None
                if source_texture is None or not source_texture.is_file():
                    rewritten.append(line)
                    continue
                parts[-1] = relative_reference(source_texture, asset_directory / "meshes" / "visual")
                rewritten.append(f"{match.group(1)}{' '.join(parts)}")
                changed = True
            if changed:
                material_path.write_text("\n".join(rewritten) + "\n", encoding="utf-8")
                repaired += 1
    return repaired


def progress_bar(entries: list[CatalogEntry], description: str) -> Iterable[CatalogEntry]:
    """Wrap batch entries in tqdm while retaining a dependency-free fallback."""
    try:
        from tqdm import tqdm
    except ImportError:
        return entries
    return tqdm(entries, desc=description, unit="asset", dynamic_ncols=True)


def main() -> int:
    """Run the selected conversions and write a machine-readable batch report."""
    args = parse_arguments()
    if args.mass_kg <= 0.0:
        print("--mass-kg must be positive.", file=sys.stderr)
        return 2
    objects_root = Path(__file__).resolve().parent
    output_root = (args.output or objects_root / "normalized").resolve()
    sources = set(args.sources)
    if args.repair:
        if args.dry_run:
            print("--repair and --dry-run cannot be used together.", file=sys.stderr)
            return 2
        if not output_root.is_dir():
            print(f"Normalized output directory does not exist: {output_root}", file=sys.stderr)
            return 2
        repaired_urdfs, rebuild_mjcf = repair_normalized_urdfs(output_root, sources)
        rebuilt_mjcf = rebuild_repaired_mjcf(rebuild_mjcf)
        repaired_legacy_textures = repair_legacy_mujoco_texture_paths(output_root, sources)
        repaired_obj_materials = repair_obj_material_bundles(output_root, sources)
        repaired_mjcf = repair_mjcf_inertial_positions(output_root)
        print(json.dumps({"repaired_urdf_files": repaired_urdfs, "rebuilt_mjcf_files": rebuilt_mjcf, "repaired_legacy_textures": repaired_legacy_textures, "repaired_obj_materials": repaired_obj_materials, "repaired_mjcf_files": repaired_mjcf}))
        return 0
    entries = source_entries(objects_root, sources)
    raw_models = [entry for entry in entries if entry.entry_kind in {"mjcf", "urdf"}]
    raw_glb_assets = [entry for entry in entries if entry.entry_kind == "glb"]
    if args.dry_run:
        print(f"Would normalize {len(raw_models)} MJCF/URDF models and {len(raw_glb_assets)} GLB-only assets into {output_root}.")
        return 0
    output_root.mkdir(parents=True, exist_ok=True)
    results = [
        normalize_model(entry, output_root, args.mass_kg, not args.fixed_root, args.force)
        for entry in progress_bar(raw_models, "Normalizing MJCF and URDF assets")
    ]
    results.extend(
        write_glb_asset(entry, output_root, args.mass_kg, not args.fixed_root, args.force)
        for entry in progress_bar(raw_glb_assets, "Converting RobotWin GLB assets")
    )
    summary = {
        "converted": sum(result["status"] == "converted" for result in results),
        "skipped": sum(result["status"] == "skipped" for result in results),
        "failed": sum(result["status"] == "failed" for result in results),
    }
    report = {"summary": summary, "results": results}
    (output_root / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary))
    return 1 if summary["failed"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
