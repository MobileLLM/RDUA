"""Resolved engine-neutral physical articulation model."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import lru_cache
import json
import math
from pathlib import Path
import struct
from types import MappingProxyType
from typing import Any, Literal, Mapping

from byorobotsim.embodiment_data import embodiment_root
from byorobotsim.tool_data import TOOL_ROOT

from .camera import CameraSpec, MountedCamera
from .document_validation import load_validated_document, validate_document
from .faces import RobotFace, VoxelFace, face_quat, normal_vec, opposite_face_normal
from .joint_profiles import load_joint_profiles, load_physics_defaults
from .voxel import ArmModule, ToolModule, JointModule, VoxelConnection, VoxelRobot, voxel_spec_from_document
from .spatial import (
    compose_transform,
    pose_from_look_at,
    quat_from_axis_angle,
    quat_from_two_vectors,
    quat_inv,
    quat_mul,
    rotate_vec,
)
from .types import Quat, RGBA, Transform, Vec3

ASSET_ROOT = embodiment_root() / "arms" / "armbot"
MANIFEST_PATH = ASSET_ROOT / "manifest.json"
EMBODIMENT_ROOT = ASSET_ROOT.parent.parent
# Retain the measured ArmBot envelope and pitch with simplified visual meshes.
ARM_MESH_REFERENCE_SIZE_UNITS = 10.0
ARM_MESH_CELL_SIZE_M = 0.084


def _armbot_manifest(path: str | Path = MANIFEST_PATH) -> Mapping[str, Any]:
    """Load the canonical ArmBot embodiment manifest."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, Mapping):
        raise ValueError("ArmBot manifest must be a JSON object")
    return data


def _armbot_mesh_data(manifest: Mapping[str, Any], mesh_id: str) -> Mapping[str, Any]:
    """Return one ArmBot mesh declaration with its physical properties."""
    meshes = manifest.get("meshes")
    if not isinstance(meshes, Mapping) or not isinstance(meshes.get(mesh_id), Mapping):
        raise ValueError(f"ArmBot manifest requires a '{mesh_id}' mesh declaration")
    return meshes[mesh_id]


@dataclass(frozen=True)
class RobotSpec:
    """Validated persisted robot topology and initial joint pose."""

    id: str
    voxel: VoxelRobot
    initial_pose_rad: Mapping[str, float] = field(default_factory=dict)

    @classmethod
    def from_yaml(cls, path: str | Path) -> "RobotSpec":
        """Load one YAML robot document and split it into core robot concerns."""
        source = Path(path)
        return cls.from_document(
            source.stem,
            load_validated_document(source, schema_name="robot.embodiment.schema.yaml"),
        )

    @classmethod
    def from_spec(cls, robot_id: str, data: Mapping[str, Any]) -> "RobotSpec":
        """Validate an in-memory robot document and resolve its core records."""
        return cls.from_document(
            robot_id,
            validate_document(data, schema_name="robot.embodiment.schema.yaml"),
        )

    @classmethod
    def from_document(cls, robot_id: str, data: Mapping[str, Any]) -> "RobotSpec":
        """Resolve one schema-validated document without retaining raw YAML."""
        voxel = VoxelRobot.from_spec(robot_id, voxel_spec_from_document(data))
        return cls(
            robot_id,
            voxel,
            MappingProxyType({
                joint_id: float(angle)
                for joint_id, angle in data.get("initial_pose_rad", {}).items()
            }),
        )


@dataclass(frozen=True)
class MeshAsset:
    """Immutable mesh data with optional source provenance and unit normalization."""

    name: str
    vertices: tuple[Vec3, ...]
    faces: tuple[tuple[int, int, int], ...]
    source_path: Path | None = None
    source_unit_scale: float = 1.0

    @classmethod
    def from_obj(cls, name: str, path: str | Path) -> "MeshAsset":
        """Load one OBJ file into immutable triangle mesh data."""
        source = Path(path)
        vertices: list[Vec3] = []
        faces: list[tuple[int, int, int]] = []
        for line in source.read_text(encoding="utf-8").splitlines():
            fields = line.split()
            if not fields or fields[0].startswith("#"):
                continue
            if fields[0] == "v":
                vertices.append(tuple(float(value) for value in fields[1:4]))
            elif fields[0] == "f":
                indices = [int(value.split("/")[0]) - 1 for value in fields[1:]]
                faces.extend(
                    (indices[0], indices[index], indices[index + 1])
                    for index in range(1, len(indices) - 1)
                )
        if not vertices or not faces:
            raise ValueError(f"Mesh asset '{source}' is empty")
        return cls(name, tuple(vertices), tuple(faces), source)

    @classmethod
    def from_stl(cls, name: str, path: str | Path) -> "MeshAsset":
        """Load one binary STL file into immutable triangle mesh data."""
        source = Path(path)
        data = source.read_bytes()
        if len(data) < 84:
            raise ValueError(f"STL mesh asset '{source}' is truncated")
        triangle_count = int.from_bytes(data[80:84], "little")
        expected_size = 84 + triangle_count * 50
        if len(data) != expected_size:
            raise ValueError(f"STL mesh asset '{source}' must be binary STL")
        vertices: list[Vec3] = []
        faces: list[tuple[int, int, int]] = []
        for index in range(triangle_count):
            offset = 84 + index * 50 + 12
            face: list[int] = []
            for vertex_index in range(3):
                vertex_offset = offset + vertex_index * 12
                vertex = tuple(
                    struct.unpack_from("<f", data, vertex_offset + axis * 4)[0]
                    for axis in range(3)
                )
                face.append(len(vertices))
                vertices.append(vertex)
            faces.append(tuple(face))  # type: ignore[arg-type]
        if not vertices:
            raise ValueError(f"Mesh asset '{source}' is empty")
        return cls(name, tuple(vertices), tuple(faces), source)

    @classmethod
    def from_file(
        cls, name: str, path: str | Path, *, unit_scale: float = 1.0,
    ) -> "MeshAsset":
        """Load one supported mesh format and optionally normalize its units."""
        source = Path(path).resolve()
        asset = cls._source_asset(source)
        if unit_scale == 1.0:
            return cls(name, asset.vertices, asset.faces, asset.source_path)
        if unit_scale <= 0.0:
            raise ValueError("Mesh unit scale must be positive")
        vertices = tuple(
            tuple(unit_scale * value for value in vertex)
            for vertex in asset.vertices
        )
        # Serializers materialize normalized vertices while browser clients can
        # still load the original source with this declared scale.
        return cls(name, vertices, asset.faces, asset.source_path, unit_scale)

    @staticmethod
    @lru_cache(maxsize=None)
    def _source_asset(source: Path) -> "MeshAsset":
        """Parse one source mesh once and share its immutable triangle data."""
        if source.suffix.lower() == ".obj":
            return MeshAsset.from_obj(source.stem, source)
        if source.suffix.lower() == ".stl":
            return MeshAsset.from_stl(source.stem, source)
        if source.suffix.lower() in {".dae", ".glb", ".gltf", ".ply"}:
            try:
                import trimesh
            except ImportError as exc:
                raise RuntimeError("Additional mesh formats require trimesh") from exc
            loaded = trimesh.load(source, force="scene", process=False)
            geometries = tuple(loaded.geometry.values())
            if not geometries:
                raise ValueError(f"Mesh asset '{source}' is empty")
            combined = trimesh.util.concatenate(geometries)
            vertices = tuple(tuple(float(value) for value in vertex) for vertex in combined.vertices)
            faces = tuple(tuple(int(value) for value in face) for face in combined.faces)
            return MeshAsset(source.stem, vertices, faces)
        raise ValueError(f"Unsupported mesh asset format '{source.suffix}'")

    @classmethod
    def default_armbot_assets(cls, manifest_path: str | Path = MANIFEST_PATH) -> dict[str, "MeshAsset"]:
        """Load the canonical meshes used by the fixed ArmBot profile."""
        manifest_source = Path(manifest_path)
        manifest = _armbot_manifest(manifest_source)
        assets = tuple(
            cls.from_file(
                f"armbot_{mesh_id}",
                manifest_source.parent / str(data["path"]),
                unit_scale=float(data.get("unit_scale", 1.0)),
            )
            for mesh_id in ("arm_cell", "joint_root", "joint_moving")
            for data in (_armbot_mesh_data(manifest, mesh_id),)
        )
        return {asset.name: asset for asset in assets}

    @classmethod
    def joint_housing_assets(cls, manifest_path: str | Path = MANIFEST_PATH) -> dict[str, "MeshAsset"]:
        """Load the joint housing and band at each profile's declared scale."""
        manifest_source = Path(manifest_path)
        manifest = _armbot_manifest(manifest_source)
        assets: dict[str, MeshAsset] = {}
        for profile in load_joint_profiles().values():
            for suffix in ("", "_band"):
                name = f"joint_housing_{profile.id}{suffix}"
                data = _armbot_mesh_data(manifest, name)
                assets[name] = cls.from_file(
                    name, manifest_source.parent / str(data["path"]),
                    unit_scale=float(data.get("unit_scale", 1.0)),
                )
        return assets

    @classmethod
    def arm_cell_assets(
        cls,
        cell_sizes_units: tuple[Vec3, ...],
        manifest_path: str | Path = MANIFEST_PATH,
    ) -> dict[Vec3, "MeshAsset"]:
        """Load the baked arm cube and scale it to each physical envelope."""
        if not cell_sizes_units:
            return {}
        manifest_source = Path(manifest_path)
        data = _armbot_mesh_data(_armbot_manifest(manifest_source), "arm_cell_smooth")
        source = manifest_source.parent / str(data["path"])
        unit_scale = float(data.get("unit_scale", 1.0))
        assets: dict[Vec3, MeshAsset] = {}
        for cell_size in cell_sizes_units:
            scale = tuple(value / ARM_MESH_REFERENCE_SIZE_UNITS for value in cell_size)
            suffix = "_".join(f"{value:g}".replace(".", "p") for value in cell_size)
            name = "armbot_arm_cell" if all(math.isclose(value, 1.0) for value in scale) else f"armbot_arm_cell_{suffix}"
            if scale[0] == scale[1] == scale[2]:
                assets[cell_size] = cls.from_file(name, source, unit_scale=unit_scale * scale[0])
            else:
                template = cls.from_file(name, source, unit_scale=unit_scale)
                vertices = tuple(
                    tuple(value * factor for value, factor in zip(vertex, scale))
                    for vertex in template.vertices
                )
                assets[cell_size] = cls(name, vertices, template.faces)
        return assets


def _joint_dimensions(module: JointModule, cell_size_m: float) -> Vec3:
    """Return the complete one-block joint housing dimensions in metres."""
    return tuple(value * cell_size_m for value in module.size)


def _joint_mesh_transform(module: JointModule, cell_size_m: float) -> Transform:
    """Orient the canonical +Z rotating face along the declared output face."""
    orientation = quat_from_two_vectors((0.0, 0.0, 1.0), module.axis)
    axis_index = next(index for index, value in enumerate(module.axis) if value)
    position = tuple(
        0.5 * module.size[axis_index] * cell_size_m * value
        for value in module.axis
    )
    return position, orientation


def _arm_cell_spans(module: ArmModule) -> tuple[tuple[float, ...], ...]:
    """Return complete, equally sized cube spans along each arm axis."""
    return tuple(
        (module.cube_size,) * round(size / module.cube_size) for size in module.size
    )


def _arm_cell_centers(spans: tuple[float, ...]) -> tuple[float, ...]:
    """Place adjacent ArmBot cell meshes so their measured envelopes touch."""
    scale = ARM_MESH_CELL_SIZE_M / ARM_MESH_REFERENCE_SIZE_UNITS
    cursor = -0.5 * sum(spans) * scale
    centers: list[float] = []
    for span in spans:
        width = span * scale
        centers.append(cursor + 0.5 * width)
        cursor += width
    return tuple(centers)


def _arm_physical_dimensions(module: ArmModule) -> Vec3:
    """Return the ArmBot mesh envelope dimensions represented by an arm module."""
    scale = ARM_MESH_CELL_SIZE_M / ARM_MESH_REFERENCE_SIZE_UNITS
    return tuple(value * scale for value in module.size)


def _physical_mount_face_position(
    module: ArmModule | JointModule, face: VoxelFace, cell_size_m: float,
) -> Vec3:
    """Scale the declared port to the ArmBot mesh or joint grid envelope."""
    if isinstance(module, JointModule):
        return tuple(value * cell_size_m for value in face.local_pos)
    scale = ARM_MESH_CELL_SIZE_M / ARM_MESH_REFERENCE_SIZE_UNITS
    # Preserve the first cube's tangential offset on multi-cube arms.
    return tuple(value * scale for value in face.local_pos)


@dataclass(frozen=True)
class MaterialSpec:
    """Surface reflection settings; omitted values retain each renderer's defaults."""

    reflectance: float = 0.0
    roughness: float | None = None
    specular: float | None = None

    def __post_init__(self) -> None:
        """Require finite, normalized coefficients for both rendering engines."""
        for name in ("reflectance", "roughness", "specular"):
            value = getattr(self, name)
            if value is not None and not 0.0 <= value <= 1.0:
                raise ValueError(f"Material {name} must be finite and in [0, 1]")


@dataclass(frozen=True)
class GeometrySpec:
    """Neutral link-local geometry with optional texture and surface material."""

    id: str
    shape: str
    size: tuple[float, ...] = ()
    mesh: str | None = None
    transform: Transform = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    rgba: RGBA = (0.7, 0.7, 0.7, 1.0)
    texture_path: Path | None = None
    texture_repeat: tuple[float, float] = (1.0, 1.0)
    collision_group: str = "robot"
    collision_mask: tuple[str, ...] = ("robot", "world")
    material: MaterialSpec | None = None

    @property
    def name(self) -> str:
        """Return the stable geometry ID used by backend name maps."""
        return self.id

    @property
    def position(self) -> Vec3:
        """Return the local geometry translation."""
        return self.transform[0]

    @property
    def quaternion(self) -> Quat:
        """Return the local geometry rotation."""
        return self.transform[1]


@dataclass(frozen=True)
class InertialSpec:
    """Mass, center of mass, and symmetric inertia tensor for one link."""

    mass_kg: float
    center_of_mass_m: Vec3
    inertia_kg_m2: tuple[float, float, float, float, float, float]

    def translated(self, offset: Vec3) -> "InertialSpec":
        """Place this link-local inertial model at a translated module position."""
        return InertialSpec(
            self.mass_kg,
            tuple(self.center_of_mass_m[index] + offset[index] for index in range(3)),
            self.inertia_kg_m2,
        )

    def transformed(self, transform: Transform) -> "InertialSpec":
        """Rotate and translate this mesh-local inertial model into a link frame."""
        position, quaternion = transform
        rotated_center = rotate_vec(quaternion, self.center_of_mass_m)
        center = tuple(position[index] + rotated_center[index] for index in range(3))
        ixx, ixy, ixz, iyy, iyz, izz = self.inertia_kg_m2
        tensor = ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz))
        rotation = tuple(
            tuple(
                rotate_vec(quaternion, tuple(1.0 if axis == column else 0.0 for axis in range(3)))[row]
                for column in range(3)
            )
            for row in range(3)
        )
        rotated = tuple(tuple(
            sum(
                rotation[row][left] * tensor[left][right] * rotation[column][right]
                for left in range(3)
                for right in range(3)
            )
            for column in range(3)
        ) for row in range(3))
        return InertialSpec(
            self.mass_kg,
            center,
            (rotated[0][0], rotated[0][1], rotated[0][2], rotated[1][1], rotated[1][2], rotated[2][2]),
        )

    @classmethod
    def combine(cls, inertials: tuple["InertialSpec", ...]) -> "InertialSpec":
        """Combine mesh inertias into one link model using the parallel-axis theorem."""
        if not inertials:
            raise ValueError("Cannot combine an empty set of inertial models")
        mass = sum(inertial.mass_kg for inertial in inertials)
        center = tuple(
            sum(inertial.mass_kg * inertial.center_of_mass_m[axis] for inertial in inertials) / mass
            for axis in range(3)
        )
        tensor = [[0.0 for _ in range(3)] for _ in range(3)]
        for inertial in inertials:
            ixx, ixy, ixz, iyy, iyz, izz = inertial.inertia_kg_m2
            values = ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz))
            offset = tuple(inertial.center_of_mass_m[axis] - center[axis] for axis in range(3))
            squared_distance = sum(value * value for value in offset)
            for row in range(3):
                for column in range(3):
                    tensor[row][column] += values[row][column] + inertial.mass_kg * (
                        (squared_distance if row == column else 0.0) - offset[row] * offset[column]
                    )
        return cls(
            mass,
            center,
            (tensor[0][0], tensor[0][1], tensor[0][2], tensor[1][1], tensor[1][2], tensor[2][2]),
        )


@dataclass(frozen=True)
class JointControlConfig:
    """Per-joint dynamics and operating limits shared by all joint modules."""

    coordinate_type: Literal["angular", "linear"] = "angular"
    damping: float = 0.0
    frictionloss: float = 0.0
    armature: float = 0.0
    position_limits: tuple[float, float] | None = None
    max_effort: float = 0.0
    kp: float = 0.0
    kd: float = 0.0
    motorized: bool = True

    @property
    def joint_limits_rad(self) -> tuple[float, float] | None:
        """Provide the former angular-only limit name for compatibility."""
        return self.position_limits

    @property
    def torque_limit_nm(self) -> float:
        """Provide the former torque-only effort name for compatibility."""
        return self.max_effort


@dataclass(frozen=True)
class PhysicalLink:
    """One rigid body in the resolved articulation graph."""

    id: str
    module_id: str
    frame: str
    inertial: InertialSpec
    visuals: tuple[GeometrySpec, ...]
    collisions: tuple[GeometrySpec, ...]

    @classmethod
    def from_arm_module(
        cls, module: ArmModule, config: "PhysicalConfig", cell_meshes: Mapping[Vec3, str],
    ) -> "PhysicalLink":
        """Create contiguous ArmBot cell visuals and one exact collision envelope."""
        dimensions = _arm_physical_dimensions(module)
        spans = _arm_cell_spans(module)
        centers = tuple(_arm_cell_centers(axis_spans) for axis_spans in spans)
        visuals = tuple(
            GeometrySpec(
                f"{module.module_id}_cell_{ix}_{iy}_{iz}_visual", "mesh",
                mesh=cell_meshes[(span_x, span_y, span_z)],
                transform=((center_x, center_y, center_z), (1.0, 0.0, 0.0, 0.0)),
                rgba=(0.92, 0.93, 0.94, 1.0),
            )
            for ix, (span_x, center_x) in enumerate(zip(spans[0], centers[0]))
            for iy, (span_y, center_y) in enumerate(zip(spans[1], centers[1]))
            for iz, (span_z, center_z) in enumerate(zip(spans[2], centers[2]))
        )
        collisions = (GeometrySpec(
            f"{module.module_id}_collision", "box",
            tuple(0.5 * value for value in dimensions),
            rgba=(0.92, 0.93, 0.94, 1.0),
        ),)
        volume = dimensions[0] * dimensions[1] * dimensions[2]
        inertial = _box_inertial(config.arm_density_kg_m3 * volume, dimensions, (0.0, 0.0, 0.0))
        return cls(module.module_id, module.module_id, "root", inertial, visuals, collisions)

    @classmethod
    def from_joint_module(
        cls, module: JointModule, config: "PhysicalConfig",
    ) -> tuple["PhysicalLink", "PhysicalLink"]:
        """Create one visible housing and one geometry-free motor output frame."""
        root = cls._joint_link(module, "root", config)
        moving = cls._joint_link(module, "moving", config)
        return root, moving

    @classmethod
    def from_tool_module(cls, module: ToolModule, config: "PhysicalConfig") -> "PhysicalLink":
        """Create the temporary fixed 10 cm tool placeholder."""
        cell = 10.0 * config.cell_size_m
        half_extents = (0.5 * cell,) * 3
        visual = GeometrySpec(
            f"{module.module_id}_placeholder", "box", half_extents,
            rgba=(0.95, 0.42, 0.08, 1.0),
        )
        collision = GeometrySpec(f"{module.module_id}_solid", "box", half_extents)
        inertial = _box_inertial(config.arm_unit_mass_kg, (cell, cell, cell), (0.0, 0.0, 0.0))
        return cls(module.module_id, module.module_id, "root", inertial, (visual,), (collision,))

    @classmethod
    def _joint_link(
        cls,
        module: JointModule,
        frame: str,
        config: "PhysicalConfig",
    ) -> "PhysicalLink":
        """Create either the visible housing or its tiny internal output link."""
        collisions = cls._joint_geometries(module, frame, config, "collision")
        visuals = cls._joint_geometries(module, frame, config, "visual")
        output_mass = min(0.0001, module.profile_spec.mass_kg * 0.001)
        dimensions = _joint_dimensions(module, config.cell_size_m)
        if frame == "root":
            inertial = _box_inertial(module.profile_spec.mass_kg - output_mass, dimensions, (0.0, 0.0, 0.0))
        else:
            inertial = _box_inertial(output_mass, (0.001, 0.001, 0.001), (0.0, 0.0, 0.0))
        return cls(f"{module.module_id}__{frame}", module.module_id, frame, inertial, visuals, collisions)

    @staticmethod
    def _joint_geometries(
        module: JointModule, frame: str, config: "PhysicalConfig",
        kind: Literal["visual", "collision"],
    ) -> tuple[GeometrySpec, ...]:
        """Create a rounded gray housing with a graphite band near its output."""
        if frame == "moving":
            return ()
        dimensions = _joint_dimensions(module, config.cell_size_m)
        if kind == "visual":
            return (GeometrySpec(
                f"{module.module_id}_housing_visual", "mesh",
                mesh=f"joint_housing_{module.profile}", transform=_joint_mesh_transform(module, config.cell_size_m),
                rgba=(0.44, 0.47, 0.51, 1.0),
            ), GeometrySpec(
                f"{module.module_id}_band_visual", "mesh",
                mesh=f"joint_housing_{module.profile}_band", transform=_joint_mesh_transform(module, config.cell_size_m),
                rgba=(0.22, 0.25, 0.29, 1.0),
            ))
        return (
            GeometrySpec(
                f"{module.module_id}_housing_collision", "box",
                tuple(0.5 * value for value in dimensions),
                rgba=(0.44, 0.47, 0.51, 1.0),
            ),
        )

    @property
    def name(self) -> str:
        """Return the deterministic backend link name."""
        return self.id

    @property
    def geometries(self) -> tuple[GeometrySpec, ...]:
        """Return visuals and collisions for serializer traversal."""
        return self.visuals + self.collisions


@dataclass(frozen=True)
class PhysicalJoint:
    """One fixed, revolute, or prismatic edge in the flat articulation graph."""

    id: str
    parent_link: str
    child_link: str
    type: str
    origin: Transform
    axis: Vec3 = (0.0, 0.0, 1.0)
    control: JointControlConfig = JointControlConfig()

    @classmethod
    def from_joint_module(
        cls,
        module: JointModule,
        root_link: PhysicalLink,
        moving_link: PhysicalLink,
        config: "PhysicalConfig",
    ) -> "PhysicalJoint":
        """Rotate the output frame through the center of its housing face axis."""
        return cls(
            module.module_id,
            root_link.id,
            moving_link.id,
            "revolute",
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            module.axis,
            replace(config.joint_control, max_effort=module.profile_spec.max_torque_nm,
                    motorized=module.profile_spec.motorized),
        )

    @classmethod
    def from_fixed_connection(
        cls, id: str, parent_link: str, child_link: str, origin: Transform,
    ) -> "PhysicalJoint":
        """Create an unactuated fixed connection between two physical links."""
        return cls(id, parent_link, child_link, "fixed", origin)

    @classmethod
    def from_prismatic_profile_joint(
        cls,
        joint_id: str,
        parent_link: str,
        child_link: str,
        origin: Transform,
        axis: Vec3,
        limits_m: tuple[float, float],
        effort_n: float,
        kp_n_per_m: float = 0.0,
        kd_n_s_per_m: float = 0.0,
        damping: float = 0.1,
    ) -> "PhysicalJoint":
        """Create one profile-owned linear gripper jaw joint."""
        return cls(
            joint_id,
            parent_link,
            child_link,
            "prismatic",
            origin,
            axis,
            JointControlConfig(
                coordinate_type="linear",
                damping=damping,
                armature=0.0,
                position_limits=limits_m,
                max_effort=effort_n,
                kp=kp_n_per_m,
                kd=kd_n_s_per_m,
            ),
        )

    @property
    def name(self) -> str:
        """Return the deterministic backend joint name."""
        return self.id


@dataclass(frozen=True)
class JointPose:
    """A complete mapping of physical joint coordinates in their SI units."""

    positions_rad: Mapping[str, float]

    def __post_init__(self) -> None:
        """Normalize input keys and values into an immutable mapping."""
        object.__setattr__(self, "positions_rad", MappingProxyType({str(key): float(value) for key, value in self.positions_rad.items()}))

    @property
    def targets_rad(self) -> Mapping[str, float]:
        """Expose the explicit radian-valued positions for control callers."""
        return self.positions_rad

    @property
    def positions(self) -> Mapping[str, float]:
        """Expose physical coordinates in radians or metres by joint type."""
        return self.positions_rad


@dataclass(frozen=True)
class CollisionContact:
    """One collision pair and optional FCL penetration details."""

    link_a: str
    geometry_a: str
    link_b: str
    geometry_b: str
    penetration_depth_m: float
    position_m: Vec3 | None = None
    normal: Vec3 | None = None


@dataclass(frozen=True)
class CollisionReport:
    """Collision contacts and minimum non-colliding clearance at one pose."""

    contacts: tuple[CollisionContact, ...]
    minimum_clearance_m: float | None

    @property
    def collision_free(self) -> bool:
        """Return whether no penetrating geometry pairs were found."""
        return not self.contacts


@dataclass(frozen=True)
class ControllerProfile:
    """Shared CyberGear target-to-torque controller defaults."""

    kp: float
    kd: float


@dataclass(frozen=True)
class GripperControl:
    """Map one normalized logical grip command to profile-owned joint targets."""

    module_id: str
    open_targets: Mapping[str, float]
    closed_targets: Mapping[str, float]

    def targets(self, grip: float) -> Mapping[str, float]:
        """Interpolate profile jaw positions for a normalized grip value."""
        value = max(0.0, min(1.0, float(grip)))
        return MappingProxyType({
            joint_id: self.open_targets[joint_id] + value * (
                self.closed_targets[joint_id] - self.open_targets[joint_id]
            )
            for joint_id in self.open_targets
        })


@dataclass(frozen=True)
class RobotFrame:
    """Name a semantic frame rigidly attached to one physical robot link."""

    id: str
    parent_link_id: str
    local_pose: Transform = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))


@dataclass(frozen=True)
class RobotMountFrame:
    """Describe a link-local attachment surface, defaulting to the robot root."""

    id: str
    local_pose: Transform
    size_m: tuple[float, float]
    parent_link_id: str | None = None

    @property
    def local_pos(self) -> Vec3:
        """Return the mount-surface origin in the robot root frame."""
        return self.local_pose[0]

    @property
    def local_quat(self) -> Quat:
        """Return the orientation whose local positive Z axis points outward."""
        return self.local_pose[1]


@dataclass(frozen=True)
class ToolProfile:
    """One manifest-defined end effector with a wrist camera and optional actuation."""

    profile_id: str
    asset_root: Path
    root_link_id: str
    links: Mapping[str, Mapping[str, Any]]
    joints: tuple[Mapping[str, Any], ...]
    mount_transform: Transform
    align_mount_to_module_face: bool
    frame_links: Mapping[str, str]
    collision_exclusions: tuple[tuple[str, str], ...]
    grip: Mapping[str, Mapping[str, float]]
    controller: Mapping[str, float]
    wrist_camera: CameraSpec
    camera_adapter: Mapping[str, Any] | None = None

    @classmethod
    def from_manifest(cls, profile_id: str) -> "ToolProfile":
        """Load and validate the asset manifest selected by a tool profile ID."""
        sources = tuple(TOOL_ROOT.glob("*/manifest.json"))
        matching_sources = []
        for source in sources:
            data = json.loads(source.read_text(encoding="utf-8"))
            if data.get("profile_id") == profile_id:
                matching_sources.append((source, data))
        if not matching_sources:
            raise ValueError(f"Unknown tool profile '{profile_id}'")
        if len(matching_sources) != 1:
            raise ValueError(f"Tool profile '{profile_id}' is declared by multiple manifests")
        source, data = matching_sources[0]
        links = data.get("links")
        joints = data.get("joints")
        if not isinstance(links, dict) or not isinstance(joints, list):
            raise ValueError(f"Tool manifest '{source}' must define links and joints")
        mount = data.get("mount", {})
        position = tuple(float(value) for value in mount.get("position_m", (0.0, 0.0, 0.0)))
        quaternion = tuple(float(value) for value in mount.get("quaternion_wxyz", (1.0, 0.0, 0.0, 0.0)))
        if len(position) != 3 or len(quaternion) != 4:
            raise ValueError(f"Tool manifest '{source}' has an invalid mount transform")
        camera = data.get("wrist_camera")
        if not isinstance(camera, Mapping):
            raise ValueError(f"Tool manifest '{source}' must define its wrist_camera")
        return cls(
            profile_id,
            source.parent,
            str(data["root_link"]),
            MappingProxyType(links),
            tuple(joints),
            (position, quaternion),  # type: ignore[arg-type]
            bool(mount.get("align_to_module_face", False)),
            MappingProxyType({str(key): str(value) for key, value in data.get("frames", {}).items()}),
            tuple(tuple(str(value) for value in pair) for pair in data.get("collision_exclusions", ())),
            MappingProxyType({
                str(state): MappingProxyType({str(key): float(value) for key, value in targets.items()})
                for state, targets in data.get("grip", {}).items()
            }),
            MappingProxyType({str(key): float(value) for key, value in data.get("controller", {}).items()}),
            CameraSpec(
                "wrist_camera",
                pose_from_look_at(tuple(camera["position_m"]), tuple(camera["look_at_m"]), tuple(camera["up"])),
                float(camera["vertical_fov_rad"]), tuple(camera["resolution"]),
                float(camera["near_m"]), float(camera["far_m"]),
            ),
            MappingProxyType(camera["mount_adapter"]) if camera.get("mount_adapter") else None,
        )

    def mounted_camera(self, module: ToolModule) -> MountedCamera:
        """Attach the profile camera to the fixed tool base with a module-scoped ID."""
        return self.camera_for(module.module_id)

    def camera_for(self, instance_id: str) -> MountedCamera:
        """Attach the profile camera using a robot-independent tool instance name."""
        camera = self.wrist_camera
        return MountedCamera(
            f"{instance_id}_wrist_camera", camera.local_pose, camera.vertical_fov_rad,
            camera.resolution, camera.near_m, camera.far_m,
            parent_link_id=f"{instance_id}__{self.root_link_id}",
        )

    def mount_transform_for(self, module: ToolModule, config: "PhysicalConfig") -> Transform:
        """Align the tool root and its authored offset to the selected mounting face."""
        if not self.align_mount_to_module_face:
            return self.mount_transform
        position = tuple(
            5.0 * config.cell_size_m * value
            for value in normal_vec(module.mount_face)
        )
        face_alignment = face_quat(opposite_face_normal(module.mount_face))
        # Positive document twists are counter-clockwise as viewed from the
        # block along the approach axis, the opposite of a right-hand turn.
        twist = quat_from_axis_angle((0.0, 0.0, 1.0), -math.radians(module.mount_twist_deg))
        return compose_transform(position, quat_mul(face_alignment, twist), *self.mount_transform)

    def resolve(self, module: ToolModule, config: "PhysicalConfig") -> tuple[
        list[PhysicalLink], list[PhysicalJoint], dict[tuple[str, str], str], dict[str, MeshAsset], GripperControl | None, frozenset[frozenset[str]],
    ]:
        """Instantiate a tool aligned to its modular robot attachment face."""
        return self.instantiate(module.module_id, self.mount_transform_for(module, config))

    def instantiate(self, instance_id: str, mount_transform: Transform) -> tuple[
        list[PhysicalLink], list[PhysicalJoint], dict[tuple[str, str], str], dict[str, MeshAsset], GripperControl | None, frozenset[frozenset[str]],
    ]:
        """Build physical tool geometry at an explicit mount without voxel offsets."""
        profile_root = self.asset_root

        def _link_id(link_id: str) -> str:
            """Return the module-scoped ID of one profile link."""
            return f"{instance_id}__{link_id}"

        links: list[PhysicalLink] = []
        meshes: dict[str, MeshAsset] = {}
        for link_id, data in self.links.items():
            mesh_name = _link_id(link_id)
            mesh_path = data.get("mesh")
            rgba = tuple(float(value) for value in data.get("rgba", (0.7, 0.7, 0.7, 1.0)))
            if len(rgba) != 4:
                raise ValueError(f"Tool profile '{self.profile_id}' link '{link_id}' has an invalid rgba")
            if mesh_path is None:
                if data.get("visual_meshes") is not None:
                    raise ValueError(
                        f"Tool profile '{self.profile_id}' link '{link_id}' visual_meshes requires mesh"
                    )
                visuals: tuple[GeometrySpec, ...] = ()
                collisions: tuple[GeometrySpec, ...] = ()
            else:
                meshes[mesh_name] = MeshAsset.from_file(mesh_name, profile_root / str(mesh_path))
                visual_meshes = data.get("visual_meshes")
                if visual_meshes is None:
                    visuals = (GeometrySpec(f"{mesh_name}_visual", "mesh", mesh=mesh_name, rgba=rgba),)
                else:
                    if not isinstance(visual_meshes, list):
                        raise ValueError(
                            f"Tool profile '{self.profile_id}' link '{link_id}' visual_meshes must be a list"
                        )
                    visual_geometries: list[GeometrySpec] = []
                    for index, visual_data in enumerate(visual_meshes):
                        if not isinstance(visual_data, Mapping) or "mesh" not in visual_data:
                            raise ValueError(
                                f"Tool profile '{self.profile_id}' link '{link_id}' has an invalid visual mesh"
                            )
                        visual_rgba = tuple(
                            float(value) for value in visual_data.get("rgba", rgba)
                        )
                        if len(visual_rgba) != 4:
                            raise ValueError(
                                f"Tool profile '{self.profile_id}' link '{link_id}' has an invalid visual mesh rgba"
                            )
                        visual_mesh_name = f"{mesh_name}_visual_{index}"
                        meshes[visual_mesh_name] = MeshAsset.from_file(
                            visual_mesh_name, profile_root / str(visual_data["mesh"])
                        )
                        visual_geometries.append(GeometrySpec(
                            f"{visual_mesh_name}_geometry", "mesh",
                            mesh=visual_mesh_name, rgba=visual_rgba,
                        ))
                    visuals = tuple(visual_geometries)
                collisions = (GeometrySpec(f"{mesh_name}_collision", "mesh", mesh=mesh_name),)
            if "collisions" in data:
                collision_geometries = []
                for index, shape in enumerate(data["collisions"]):
                    shape_type = shape["shape"]
                    size = tuple(float(value) for value in shape["size"])
                    lengths = {"box": 3, "cylinder": 2, "sphere": 1}
                    if shape_type not in lengths or len(size) != lengths[shape_type] or any(
                        not math.isfinite(value) or value <= 0 for value in size
                    ):
                        raise ValueError(f"Invalid collision primitive in tool '{self.profile_id}': {shape}")
                    collision_geometries.append(GeometrySpec(
                        f"{mesh_name}_collision_{index}", shape_type, size,
                        transform=(tuple(shape.get("position_m", (0., 0., 0.))),
                                   tuple(shape.get("quaternion_wxyz", (1., 0., 0., 0.)))),
                    ))
                collisions = tuple(collision_geometries)
            links.append(PhysicalLink(
                mesh_name, instance_id, "root" if link_id == self.root_link_id else link_id,
                InertialSpec(
                    float(data["mass_kg"]),
                    tuple(float(value) for value in data["center_of_mass_m"]),
                    tuple(float(value) for value in data["inertia_kg_m2"]),
                ),
                visuals, collisions,
            ))
        # Both original Gloria M parts are localized in the optical frame.
        # Their fitted cradle seats on the tool housing and follows its twist.
        camera_pose = self.wrist_camera.local_pose
        camera_directory = TOOL_ROOT / "wrist_camera"
        camera_parts = json.loads((camera_directory / "geometry.json").read_text())["parts"]
        camera_visuals: list[GeometrySpec] = []
        camera_collisions: list[GeometrySpec] = []
        camera_inertials: list[InertialSpec] = []
        for part_id, data in camera_parts.items():
            mesh_name = f"wrist_camera_{part_id}"
            collision_name = f"{mesh_name}_collision"
            meshes[mesh_name] = MeshAsset.from_file(mesh_name, camera_directory / data["mesh"])
            meshes[collision_name] = MeshAsset.from_file(collision_name, camera_directory / data["collision_mesh"])
            camera_visuals.append(GeometrySpec(
                f"{instance_id}_{mesh_name}", "mesh", mesh=mesh_name,
                transform=camera_pose, rgba=tuple(data["rgba"]),
            ))
            camera_collisions.append(GeometrySpec(
                f"{instance_id}_{collision_name}", "mesh", mesh=collision_name, transform=camera_pose,
            ))
            camera_inertials.append(InertialSpec(
                float(data["mass_kg"]), tuple(data["center_of_mass_m"]), tuple(data["inertia_kg_m2"]),
            ).transformed(camera_pose))
        if self.camera_adapter is not None:
            adapter = self.camera_adapter
            dimensions = tuple(float(value) for value in adapter["size_m"])
            center = tuple(float(value) for value in adapter["position_m"])
            mount = GeometrySpec(
                f"{instance_id}_wrist_camera_adapter", "box", tuple(value / 2. for value in dimensions),
                transform=(center, (1., 0., 0., 0.)), rgba=tuple(adapter["rgba"]),
            )
            camera_visuals.append(mount)
            camera_collisions.append(replace(mount, id=f"{mount.id}_collision"))
            camera_inertials.append(_box_inertial(float(adapter["mass_kg"]), dimensions, center))
        root_index = next(index for index, link in enumerate(links) if link.id == _link_id(self.root_link_id))
        root = links[root_index]
        links[root_index] = replace(
            root,
            visuals=(*root.visuals, *camera_visuals),
            collisions=(*root.collisions, *camera_collisions),
            inertial=InertialSpec.combine((root.inertial, *camera_inertials)),
        )
        anchor = PhysicalLink(
            instance_id, instance_id, "root",
            _box_inertial(0.0001, (0.01, 0.01, 0.01), (0.0, 0.0, 0.0)), (), (),
        )
        links.insert(0, anchor)
        joints = [PhysicalJoint.from_fixed_connection(
            f"{instance_id}__mount", anchor.id, _link_id(self.root_link_id), mount_transform,
        )]
        for data in self.joints:
            joint_id = f"{instance_id}__{data['id']}"
            origin = (
                tuple(float(value) for value in data["origin"]["position_m"]),
                tuple(float(value) for value in data["origin"].get("quaternion_wxyz", (1.0, 0.0, 0.0, 0.0))),
            )
            parent, child = _link_id(str(data["parent"])), _link_id(str(data["child"]))
            if data["type"] == "fixed":
                joints.append(PhysicalJoint.from_fixed_connection(joint_id, parent, child, origin))
            elif data["type"] == "prismatic":
                joints.append(PhysicalJoint.from_prismatic_profile_joint(
                    joint_id, parent, child, origin,
                    tuple(float(value) for value in data["axis"]),
                    tuple(float(value) for value in data["limits_m"]),
                    float(self.controller["max_force_n"]),
                    float(self.controller["kp_n_per_m"]),
                    float(self.controller["kd_n_s_per_m"]),
                    float(self.controller.get("damping", 0.1)),
                ))
            else:
                raise ValueError(f"Tool profile '{self.profile_id}' uses unsupported joint type '{data['type']}'")
        module_links = {(instance_id, "root"): anchor.id}
        module_links.update({
            (instance_id, frame_id): _link_id(link_id)
            for frame_id, link_id in self.frame_links.items()
        })
        control = None
        if self.grip:
            opened, closed = self.grip["open"], self.grip["closed"]
            movable = {joint.id: joint for joint in joints if joint.type != "fixed"}
            if not opened or opened.keys() != closed.keys():
                raise ValueError(f"Tool '{self.profile_id}' must define matching nonempty jaw targets")
            for joint_id in opened:
                joint = movable.get(f"{instance_id}__{joint_id}")
                if joint is None or any(not math.isfinite(float(value)) for value in (opened[joint_id], closed[joint_id])):
                    raise ValueError(f"Invalid grip joint '{joint_id}' in tool '{self.profile_id}'")
                limits = joint.control.position_limits
                if limits and any(not limits[0] <= value <= limits[1] for value in (opened[joint_id], closed[joint_id])):
                    raise ValueError(f"Grip targets exceed limits for '{joint_id}' in tool '{self.profile_id}'")
            control = GripperControl(
                instance_id,
                MappingProxyType({f"{instance_id}__{key}": value for key, value in opened.items()}),
                MappingProxyType({f"{instance_id}__{key}": value for key, value in closed.items()}),
            )
        exclusions = frozenset(
            frozenset((_link_id(first), _link_id(second)))
            for first, second in self.collision_exclusions
        )
        return links, joints, module_links, meshes, control, exclusions


@dataclass(frozen=True)
class PhysicalConfig:
    """The one ArmBot physical profile used for every voxel robot."""

    cell_size_m: float
    arm_cell_inertial: InertialSpec
    joint_root_inertial: InertialSpec
    joint_moving_inertial: InertialSpec
    joint_control: JointControlConfig
    controller: ControllerProfile

    @property
    def arm_unit_mass_kg(self) -> float:
        """Return the ArmBot cell mass for compatibility with placeholder links."""
        return self.arm_cell_inertial.mass_kg

    @property
    def arm_density_kg_m3(self) -> float:
        """Return the legacy 10 cm arm-cell mass as a volume density."""
        return self.arm_cell_inertial.mass_kg / (0.1 ** 3)

    @property
    def joint_module_mass_kg(self) -> float:
        """Return the default CyberGear one-block joint mass."""
        return load_joint_profiles()["cybergear"].mass_kg

    @classmethod
    def from_file(cls, path: str | Path = MANIFEST_PATH) -> "PhysicalConfig":
        """Load mesh inertia and shared profiled controller defaults."""
        manifest = _armbot_manifest(path)
        defaults = load_physics_defaults()
        if not math.isclose(float(manifest.get("grid_unit", 0.0)), float(defaults["grid_unit_m"])):
            raise ValueError("ArmBot manifest and physics defaults must use the same grid unit")
        controller_data = defaults.get("controller")
        if not isinstance(controller_data, Mapping):
            raise ValueError("Physics defaults require a controller declaration")

        def _inertial(mesh_id: str) -> InertialSpec:
            """Read one manifest mesh inertia with the engine-neutral tensor layout."""
            data = _armbot_mesh_data(manifest, mesh_id)
            center = tuple(float(value) for value in data["center_of_mass_m"])
            inertia = tuple(float(value) for value in data["inertia_kg_m2"])
            if len(center) != 3 or len(inertia) != 6:
                raise ValueError(f"ArmBot mesh '{mesh_id}' has invalid inertial dimensions")
            return InertialSpec(float(data["mass_kg"]), center, inertia)

        return cls(
            cell_size_m=float(defaults["grid_unit_m"]),
            arm_cell_inertial=_inertial("arm_cell"),
            joint_root_inertial=_inertial("joint_root"),
            joint_moving_inertial=_inertial("joint_moving"),
            joint_control=JointControlConfig(
                coordinate_type="angular",
                damping=float(controller_data["damping"]),
                frictionloss=float(controller_data["frictionloss_nm"]),
                armature=float(controller_data["armature"]),
                position_limits=(-4.0 * math.pi, 4.0 * math.pi),
                max_effort=max(profile.max_torque_nm for profile in load_joint_profiles().values()),
                kp=float(controller_data["torque_kp"]),
                kd=float(controller_data["torque_kd"]),
            ),
            controller=ControllerProfile(
                kp=float(controller_data["torque_kp"]),
                kd=float(controller_data["torque_kd"]),
            ),
        )


@dataclass(frozen=True)
class CompositeRobot:
    """Immutable physical articulation resolved from modular or imported input."""

    name: str
    voxel: VoxelRobot | None
    cell_size_m: float
    links: tuple[PhysicalLink, ...]
    joints: tuple[PhysicalJoint, ...]
    meshes: Mapping[str, MeshAsset]
    root_link: str
    module_links: Mapping[tuple[str, str], str]
    excluded_collision_pairs: frozenset[frozenset[str]] = field(default_factory=frozenset)
    controller: ControllerProfile = ControllerProfile(7.5, 0.35)
    cameras: tuple[MountedCamera, ...] = ()
    gripper_controls: Mapping[str, GripperControl] = field(default_factory=dict)
    frames: Mapping[str, RobotFrame] = field(default_factory=dict)
    mount_frames: Mapping[str, RobotMountFrame] = field(default_factory=dict)
    # Imported supports retain voxel=None and use named mounting frames.
    base_structure: VoxelRobot | None = None
    _collision_model_cache: dict[tuple[str, tuple[float, ...] | str], Any] = field(
        default_factory=dict, init=False, repr=False, compare=False,
    )

    @classmethod
    def from_voxel(cls, voxel: VoxelRobot, *, name: str | None = None) -> "CompositeRobot":
        """Resolve a voxel topology using the fixed ArmBot physical profile."""
        return cls._from_voxel(voxel, name=name)

    @classmethod
    def from_spec(cls, spec: RobotSpec, *, name: str | None = None) -> "CompositeRobot":
        """Resolve a full persisted robot specification into physical links and cameras."""
        if not isinstance(spec, RobotSpec):
            raise TypeError("CompositeRobot.from_spec requires a RobotSpec")
        return cls._from_voxel(spec.voxel, name=name or spec.id)

    @classmethod
    def _from_voxel(
        cls,
        voxel: VoxelRobot,
        *,
        name: str | None = None,
    ) -> "CompositeRobot":
        """Resolve structural topology and automatically equip tools with wrist cameras."""
        config = PhysicalConfig.from_file()
        if not math.isclose(voxel.grid_unit_m, config.cell_size_m):
            raise ValueError(
                f"Robot grid unit {voxel.grid_unit_m} does not match shared physics grid {config.cell_size_m}"
            )
        arm_cell_sizes = tuple(sorted({
            (module.cube_size,) * 3
            for module in voxel.modules.values() if isinstance(module, ArmModule)
        }))
        arm_cells = MeshAsset.arm_cell_assets(arm_cell_sizes)
        arm_meshes = {
            cell_size: asset.name for cell_size, asset in arm_cells.items()
        }
        arm_cell_assets = {
            asset.name: asset for asset in arm_cells.values()
        }
        available_housings = MeshAsset.joint_housing_assets()
        selected_profiles = {
            module.profile for module in voxel.modules.values()
            if isinstance(module, JointModule)
        }
        meshes = dict(arm_cell_assets)
        meshes.update({
            name: available_housings[name]
            for profile in sorted(selected_profiles)
            for name in (f"joint_housing_{profile}", f"joint_housing_{profile}_band")
        })
        cameras: list[MountedCamera] = []
        camera_frames: dict[str, RobotFrame] = {}

        def _resolve_modules() -> tuple[
            list[PhysicalLink], list[PhysicalJoint], dict[tuple[str, str], str], dict[str, GripperControl], frozenset[frozenset[str]],
        ]:
            """Create links and internal revolute joints for every voxel module."""
            links: list[PhysicalLink] = []
            joints: list[PhysicalJoint] = []
            module_links: dict[tuple[str, str], str] = {}
            gripper_controls: dict[str, GripperControl] = {}
            gripper_exclusions: set[frozenset[str]] = set()
            for module in voxel.modules.values():
                if isinstance(module, ArmModule):
                    link = PhysicalLink.from_arm_module(module, config, arm_meshes)
                    links.append(link)
                    module_links[(module.module_id, "root")] = link.id
                elif isinstance(module, JointModule):
                    root, moving = PhysicalLink.from_joint_module(module, config)
                    links.extend((root, moving))
                    module_links[(module.module_id, "root")] = root.id
                    module_links[(module.module_id, "moving")] = moving.id
                    joints.append(PhysicalJoint.from_joint_module(module, root, moving, config))
                elif isinstance(module, ToolModule):
                    profile = ToolProfile.from_manifest(module.profile)
                    camera = profile.mounted_camera(module)
                    cameras.append(camera)
                    frame_id = f"{module.module_id}/wrist_camera"
                    camera_frames[frame_id] = RobotFrame(frame_id, camera.parent_link_id, camera.local_pose)
                    result = profile.resolve(module, config)
                    gripper_links, gripper_joints, gripper_module_links, gripper_meshes, gripper_control, profile_exclusions = result
                    links.extend(gripper_links)
                    joints.extend(gripper_joints)
                    module_links.update(gripper_module_links)
                    meshes.update(gripper_meshes)
                    if gripper_control is not None:
                        gripper_controls[module.module_id] = gripper_control
                    gripper_exclusions.update(profile_exclusions)
            return links, joints, module_links, gripper_controls, frozenset(gripper_exclusions)

        def _physical_connection_transform(connection: VoxelConnection) -> Transform:
            """Join ArmBot CAD faces while retaining 10 cm topology for other profiles."""
            parent_module = voxel.modules[connection.parent]
            child_module = voxel.modules[connection.child]
            if isinstance(parent_module, (ArmModule, JointModule)) and isinstance(child_module, ToolModule):
                parent_face = voxel.module_faces(connection.parent)[connection.parent_face]
                child_face = voxel.module_faces(connection.child)[connection.child_face]
                parent_position = _physical_mount_face_position(parent_module, parent_face, config.cell_size_m)
                child_position = tuple(value * config.cell_size_m for value in child_face.local_pos)
                return tuple(parent_position[axis] - child_position[axis] for axis in range(3)), (1.0, 0.0, 0.0, 0.0)
            if not isinstance(parent_module, (ArmModule, JointModule)) or not isinstance(child_module, (ArmModule, JointModule)):
                position_voxels, quaternion = voxel.connection_transform(connection)
                return tuple(value * config.cell_size_m for value in position_voxels), quaternion
            parent_face = voxel.module_faces(connection.parent)[connection.parent_face]
            child_face = voxel.module_faces(connection.child)[connection.child_face]
            # Matching voxel ports already have opposing normals. Keep their
            # axes aligned so a child's rotation-face direction is not twisted.
            quaternion: Quat = (1.0, 0.0, 0.0, 0.0)
            parent_position = _physical_mount_face_position(parent_module, parent_face, config.cell_size_m)
            child_position = _physical_mount_face_position(child_module, child_face, config.cell_size_m)
            position = tuple(parent_position[axis] - child_position[axis] for axis in range(3))
            return position, quaternion

        def _resolve_connections(
            module_links: Mapping[tuple[str, str], str],
        ) -> list[PhysicalJoint]:
            """Connect module frames with fixed joints at matching voxel faces."""
            joints: list[PhysicalJoint] = []
            for index, connection in enumerate(voxel.connections):
                position_m, quaternion = _physical_connection_transform(connection)
                parent = module_links[(connection.parent, connection.parent_frame)]
                child = module_links[(connection.child, connection.child_frame)]
                joint_id = f"fixed__{index:03d}__{connection.parent}__{connection.child}"
                joints.append(
                    PhysicalJoint.from_fixed_connection(
                        joint_id, parent, child, (position_m, quaternion),
                    )
                )
            return joints

        links, joints, module_links, gripper_controls, gripper_exclusions = _resolve_modules()
        joints.extend(_resolve_connections(module_links))
        root_link = module_links[(voxel.root_module, "root")]
        joints = cls._orient_joint_tree(root_link, joints)
        return cls(
            name or voxel.robot_id,
            voxel,
            config.cell_size_m,
            tuple(links),
            tuple(joints),
            MappingProxyType(meshes),
            root_link,
            MappingProxyType(module_links),
            cls._collision_exclusions(voxel, module_links, joints).union(gripper_exclusions),
            config.controller,
            tuple(cameras),
            MappingProxyType(gripper_controls),
            MappingProxyType({
                **{
                    f"{module_id}/{frame_id}": RobotFrame(f"{module_id}/{frame_id}", link_id)
                    for (module_id, frame_id), link_id in module_links.items()
                    if isinstance(voxel.modules[module_id], ToolModule) and frame_id != "root"
                },
                **camera_frames,
            }),
        )

    def mount_face_position(self, face_ref: RobotFace) -> Vec3:
        """Return a root-local physical mount face while preserving voxel topology units."""
        if self.voxel is None:
            raise ValueError("Imported embodiments use named mount frames, not voxel faces")
        module = self.voxel.modules[face_ref.owner_id]
        face = self.voxel.module_faces(face_ref.owner_id)[face_ref.face_id]
        if isinstance(module, (ArmModule, JointModule)):
            return _physical_mount_face_position(module, face, self.cell_size_m)
        return tuple(value * self.cell_size_m for value in face.local_pos)

    def frame_transform(self, frame_id: str, pose: JointPose) -> Transform:
        """Return a semantic frame transform in robot-root coordinates."""
        transforms = self.forward_kinematics(pose)
        frame = self.frames.get(frame_id)
        if frame is None:
            if frame_id in transforms:
                return transforms[frame_id]
            raise KeyError(f"Unknown robot frame: {frame_id}")
        try:
            parent_pose = transforms[frame.parent_link_id]
        except KeyError:
            raise ValueError(
                f"Robot frame '{frame_id}' references unknown link "
                f"'{frame.parent_link_id}'"
            ) from None
        return compose_transform(*parent_pose, *frame.local_pose)

    @staticmethod
    def _orient_joint_tree(
        root_link: str,
        joints: list[PhysicalJoint],
    ) -> list[PhysicalJoint]:
        """Orient physical joints away from the selected robot root link."""
        adjacent: dict[str, list[PhysicalJoint]] = {}
        for joint in joints:
            adjacent.setdefault(joint.parent_link, []).append(joint)
            adjacent.setdefault(joint.child_link, []).append(joint)
        oriented: list[PhysicalJoint] = []
        visited = {root_link}
        pending = [root_link]
        while pending:
            parent = pending.pop(0)
            for joint in adjacent.get(parent, ()):
                if joint.parent_link == parent:
                    child = joint.child_link
                    directed = joint
                else:
                    child = joint.parent_link
                    directed = CompositeRobot._reverse_joint(joint)
                if child in visited:
                    continue
                visited.add(child)
                pending.append(child)
                oriented.append(directed)
        if len(oriented) != len(joints):
            raise ValueError("Physical joints cannot be oriented from the robot root")
        return oriented

    @staticmethod
    def _reverse_joint(joint: PhysicalJoint) -> PhysicalJoint:
        """Reverse one physical edge while preserving its positive joint direction."""
        position, quaternion = joint.origin
        inverse_quaternion = quat_inv(quaternion)
        inverse_position = rotate_vec(
            inverse_quaternion,
            tuple(-value for value in position),
        )
        axis = joint.axis
        if joint.type in ("revolute", "prismatic"):
            axis = rotate_vec(
                quaternion,
                tuple(-value for value in joint.axis),
            )
        return PhysicalJoint(
            joint.id,
            joint.child_link,
            joint.parent_link,
            joint.type,
            (inverse_position, inverse_quaternion),
            axis,
            joint.control,
        )

    @staticmethod
    def _collision_exclusions(
        voxel: VoxelRobot,
        module_links: Mapping[tuple[str, str], str],
        joints: list[PhysicalJoint],
    ) -> frozenset[frozenset[str]]:
        """Build physical-link pairs exempt from self-collision checks.

        Collision testing must ignore links that touch as part of a prescribed
        mechanical attachment. This includes each parent-child pair in
        ``joints`` and every physical-link pair across a declared voxel-module
        connection, because a module can contain more than one physical link.
        The returned immutable, order-independent link-ID pairs are consumed
        by :meth:`check_collisions`; all other self-collision pairs are still
        evaluated.
        """
        exclusions = {frozenset((joint.parent_link, joint.child_link)) for joint in joints}
        links_by_module = {
            module_id: {link_id for (owner_id, _), link_id in module_links.items() if owner_id == module_id}
            for module_id in voxel.modules
        }
        for connection in voxel.connections:
            for parent_link in links_by_module[connection.parent]:
                for child_link in links_by_module[connection.child]:
                    exclusions.add(frozenset((parent_link, child_link)))
        return frozenset(exclusions)

    def joint_pose_zero(self) -> JointPose:
        """Return a complete zero position for every movable physical joint."""
        return JointPose({joint.id: 0.0 for joint in self.joints if joint.type in ("revolute", "prismatic")})

    def forward_kinematics(self, pose: JointPose) -> Mapping[str, Transform]:
        """Resolve link transforms after validating a complete external pose."""
        def _validate_pose() -> dict[str, PhysicalJoint]:
            """Validate supplied movable-joint positions and return their joints."""
            revolute = {joint.id: joint for joint in self.joints if joint.type in ("revolute", "prismatic")}
            provided = set(pose.positions_rad)
            if provided != set(revolute):
                missing = sorted(set(revolute) - provided)
                unknown = sorted(provided - set(revolute))
                details = []
                if missing:
                    details.append(f"missing joints {missing}")
                if unknown:
                    details.append(f"unknown joints {unknown}")
                raise ValueError("JointPose must be complete: " + "; ".join(details))
            for joint_id, angle in pose.positions_rad.items():
                if not math.isfinite(angle):
                    raise ValueError(f"JointPose angle for '{joint_id}' must be finite")
                limits = revolute[joint_id].control.joint_limits_rad
                if limits is not None and not limits[0] <= angle <= limits[1]:
                    raise ValueError(
                        f"JointPose angle for '{joint_id}' ({angle:g} rad) is outside "
                        f"[{limits[0]:g}, {limits[1]:g}]"
                    )
            return revolute

        def _resolve_transforms() -> dict[str, Transform]:
            """Propagate parent link transforms through the physical joint graph."""
            transforms: dict[str, Transform] = {
                self.root_link: ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
            }
            pending = list(self.joints)
            while pending:
                progress = False
                for joint in tuple(pending):
                    if joint.parent_link not in transforms:
                        continue
                    local = joint.origin
                    if joint.type == "revolute":
                        rotation = quat_from_axis_angle(
                            joint.axis, pose.positions_rad[joint.id],
                        )
                        local = compose_transform(
                            local[0], local[1], (0.0, 0.0, 0.0), rotation,
                        )
                    elif joint.type == "prismatic":
                        local = compose_transform(
                            local[0], local[1],
                            tuple(value * pose.positions_rad[joint.id] for value in joint.axis),
                            (1.0, 0.0, 0.0, 0.0),
                        )
                    transforms[joint.child_link] = compose_transform(
                        *transforms[joint.parent_link], *local,
                    )
                    pending.remove(joint)
                    progress = True
                if not progress:
                    raise ValueError("Physical joint graph is disconnected or cyclic")
            return transforms

        _validate_pose()
        return MappingProxyType(_resolve_transforms())

    def visualize(self, pose: JointPose) -> None:
        """Open a static 3D view at ``pose`` without allocating a physics runtime."""
        from ..rendering.static_viewer import show_robot

        show_robot(self, pose)

    def check_collisions(self, pose: JointPose, *, calculate_clearance: bool = True) -> CollisionReport:
        """Report self-collisions and optionally the nearest clearance at ``pose``."""
        try:
            import fcl
            import numpy
            import trimesh
        except ImportError as exc:
            raise RuntimeError("Collision checking requires trimesh and python-fcl") from exc

        transforms = self.forward_kinematics(pose)

        # Build an FCL model once per reusable primitive or mesh asset. Building
        # CAD mesh BVHs dominates startup if repeated for every geometry pair.
        models = self._collision_model_cache

        def _collision_model(geometry: GeometrySpec) -> Any:
            """Return the reusable FCL shape or BVH for one collision geometry."""
            if geometry.shape == "box":
                key: tuple[str, tuple[float, ...] | str] = ("box", geometry.size)

                def factory() -> Any:
                    """Create the native box shape for this set of half-extents."""
                    return fcl.Box(*(2.0 * value for value in geometry.size))
            elif geometry.shape == "sphere":
                key = ("sphere", geometry.size)

                def factory() -> Any:
                    """Create the native sphere shape for this radius."""
                    return fcl.Sphere(geometry.size[0])
            elif geometry.shape == "cylinder":
                key = ("cylinder", geometry.size)

                def factory() -> Any:
                    """Create the native cylinder shape for this radius and height."""
                    return fcl.Cylinder(geometry.size[0], 2.0 * geometry.size[1])
            else:
                if geometry.shape != "mesh" or geometry.mesh is None:
                    raise ValueError(f"Unknown collision geometry '{geometry.id}'")
                key = ("mesh", geometry.mesh)

                def factory() -> Any:
                    """Build one FCL BVH from an immutable mesh asset."""
                    asset = self.meshes[geometry.mesh]
                    vertices = numpy.asarray(asset.vertices, dtype=numpy.float64)
                    faces = numpy.asarray(asset.faces, dtype=numpy.int32)
                    model = fcl.BVHModel()
                    model.beginModel(len(vertices), len(faces))
                    model.addSubModel(vertices, faces)
                    model.endModel()
                    return model

            model = models.get(key)
            if model is None:
                model = factory()
                models[key] = model
            return model

        # Build every transformed collision object once before comparing pairs.
        objects: list[tuple[str, GeometrySpec, Any]] = []
        for link in self.links:
            for geometry in link.collisions:
                position, quaternion = compose_transform(
                    *transforms[link.id], *geometry.transform,
                )
                matrix = trimesh.transformations.quaternion_matrix(quaternion)
                matrix[:3, 3] = position
                rotation = numpy.asarray(matrix[:3, :3], dtype=numpy.float64)
                translation = numpy.asarray(matrix[:3, 3], dtype=numpy.float64)
                objects.append((
                    link.id,
                    geometry,
                    fcl.CollisionObject(
                        _collision_model(geometry), fcl.Transform(rotation, translation),
                    ),
                ))

        # Evaluate every unordered pair once and collect contacts

        def _evaluate_collision_pair(
            left: tuple[str, GeometrySpec, Any],
            right: tuple[str, GeometrySpec, Any],
            fcl: Any,
        ) -> tuple[CollisionContact | None, float | None]:
            """Return one deepest penetration contact or a non-penetrating clearance."""
            # Prefer a collision query because it provides penetration depth, contact
            # position, and normal. A tiny non-penetrating touch is treated as zero
            # clearance rather than as a self-collision.
            collision_result = fcl.CollisionResult()
            count = fcl.collide(
                left[2],
                right[2],
                fcl.CollisionRequest(num_max_contacts=16, enable_contact=True),
                collision_result,
            )
            if count:
                penetrating = [
                    contact
                    for contact in collision_result.contacts
                    if float(getattr(contact, "penetration_depth", 0.0)) > 1.0e-7
                ]
                if not penetrating:
                    return None, 0.0 if calculate_clearance else None
                deepest = max(penetrating, key=lambda item: float(item.penetration_depth))
                point = getattr(deepest, "pos", None)
                normal = getattr(deepest, "normal", None)
                return CollisionContact(
                    left[0],
                    left[1].id,
                    right[0],
                    right[1].id,
                    float(deepest.penetration_depth),
                    tuple(float(value) for value in point) if point is not None else None,
                    tuple(float(value) for value in normal) if normal is not None else None,
                ), None

            if not calculate_clearance:
                return None, None

            # FCL found no overlap, so run a distance query and clamp numerical noise
            # near zero to an exact touching clearance.
            distance_result = fcl.DistanceResult()
            distance = float(fcl.distance(
                left[2],
                right[2],
                fcl.DistanceRequest(enable_nearest_points=True),
                distance_result,
            ))
            return None, 0.0 if distance <= 1.0e-7 else distance

        contacts: list[CollisionContact] = []
        minimum: float | None = None
        for left_index, left in enumerate(objects):
            for right in objects[left_index + 1:]:
                # Ignore geometry on the same rigid link and pairs that form a
                # prescribed mechanical attachment, since they must touch.
                if left[0] == right[0] or frozenset((left[0], right[0])) in self.excluded_collision_pairs:
                    continue
                contact, clearance = _evaluate_collision_pair(
                    left, right, fcl,
                )
                if contact is not None:
                    contacts.append(contact)
                if clearance is not None:
                    minimum = clearance if minimum is None else min(minimum, clearance)

        return CollisionReport(tuple(contacts), 0.0 if contacts else minimum)

    def require_collision_free(self, pose: JointPose) -> None:
        """Raise a concise error when a pose produces self-collision."""
        report = self.check_collisions(pose)
        if report.contacts:
            first = report.contacts[0]
            raise ValueError(f"Robot pose has {len(report.contacts)} collision(s); first: {first.link_a}/{first.geometry_a} with {first.link_b}/{first.geometry_b}")

def _box_inertial(mass: float, size: Vec3, center: Vec3) -> InertialSpec:
    """Compute a diagonal cuboid inertia tensor."""
    x, y, z = size
    return InertialSpec(
        mass,
        center,
        (
            mass * (y * y + z * z) / 12.0,
            0.0,
            0.0,
            mass * (x * x + z * z) / 12.0,
            0.0,
            mass * (x * x + y * y) / 12.0,
        ),
    )


def create_trimesh_mesh(
    geometry: GeometrySpec,
    meshes: Mapping[str, MeshAsset],
    trimesh: Any,
) -> Any:
    """Create one Trimesh primitive or named asset from a neutral geometry spec."""
    # Neutral boxes, spheres, and cylinders store half-extents or half-height,
    # matching both FCL and the project serializers. Trimesh expects full
    # extents for the box and cylinder height, so convert them here once.
    if geometry.shape == "box":
        return trimesh.creation.box(
            extents=tuple(2.0 * value for value in geometry.size),
        )
    if geometry.shape == "sphere":
        return trimesh.creation.icosphere(radius=geometry.size[0])
    if geometry.shape == "cylinder":
        return trimesh.creation.cylinder(
            radius=geometry.size[0], height=2.0 * geometry.size[1],
        )
    if geometry.shape != "mesh" or geometry.mesh is None or geometry.mesh not in meshes:
        raise ValueError(f"Unknown mesh geometry '{geometry.id}'")
    asset = meshes[geometry.mesh]
    return trimesh.Trimesh(
        vertices=asset.vertices,
        faces=asset.faces,
        process=False,
    )
