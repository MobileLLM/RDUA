"""Immutable unitless voxel robot topology."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from types import MappingProxyType
from typing import Any, ClassVar, Mapping

from byorobotsim.tool_data import SUPPORTED_TOOL_PROFILES

from .faces import (
    FACE_NORMALS,
    VoxelFace,
    face_outward_normal,
    face_quat,
    normal_vec,
    parse_face_ref,
)
from .joint_profiles import JointModuleProfile, joint_profile
from .types import Quat, Vec3


@dataclass(frozen=True)
class VoxelModuleSpec:
    """One structural module declared by a voxel robot document."""

    id: str
    type: str
    size: tuple[float, float, float] | None = None
    rotation_face: str | None = None
    profile: str | None = None
    mount_face: str | None = None
    mount_twist_deg: float = 0.0
    cube_size: float = 10.0


@dataclass(frozen=True)
class VoxelConnectionSpec:
    """One declared voxel port pair used to form the robot module tree."""

    a: str
    b: str


@dataclass(frozen=True)
class VoxelRobotSpec:
    """Topology and grid scale parsed from a robot DSL document."""

    modules: tuple[VoxelModuleSpec, ...]
    connections: tuple[VoxelConnectionSpec, ...] = ()
    root_module: str | None = None
    grid_unit_m: float = 0.01


@dataclass(frozen=True)
class VoxelModule:
    """Base structural module stored by a voxel robot."""

    module_id: str
    type: ClassVar[str]

    def mount_faces(self) -> dict[str, VoxelFace]:
        """Return the module's named unit-space connection ports."""
        raise NotImplementedError


@dataclass(frozen=True)
class ArmModule(VoxelModule):
    """A rigid grid of equally sized cubes measured in centimetre units."""

    size: tuple[float, float, float]
    cube_size: float = 10.0
    type: ClassVar[str] = "arm"

    def __post_init__(self) -> None:
        """Validate finite positive dimensions in grid units."""
        invalid_dimension = any(
            not math.isfinite(value) or value <= 0.0 for value in self.size
        )
        if len(self.size) != 3 or invalid_dimension:
            raise ValueError(f"Arm '{self.module_id}' size must contain three finite positive values")

        if not math.isfinite(self.cube_size) or self.cube_size != 10.0:
            raise ValueError(f"Arm '{self.module_id}' cube size must be exactly 10 cm")
        if any(
            not math.isclose(value / self.cube_size, round(value / self.cube_size), rel_tol=0.0, abs_tol=1e-9)
            or round(value / self.cube_size) < 1 for value in self.size
        ):
            raise ValueError(f"Arm '{self.module_id}' dimensions must be positive integer multiples of cube size")

    def mount_faces(self) -> dict[str, VoxelFace]:
        """Anchor each face to its first cube along the tangential dimensions."""
        return {
            normal: VoxelFace(
                normal, self.module_id,
                tuple(
                    0.5 * self.size[index] * value if value else
                    -0.5 * self.size[index] + 0.5 * self.cube_size
                    for index, value in enumerate(normal_vec(normal))
                ),
                face_quat(normal),
            )
            for normal in FACE_NORMALS
        }


@dataclass(frozen=True)
class JointModule(VoxelModule):
    """A profiled housing with one face attached to its rotating output frame."""

    rotation_face: str = "+x"
    profile: str = "cybergear"
    type: ClassVar[str] = "joint"

    def __post_init__(self) -> None:
        """Validate the canonical rotating output face and shared profile."""
        if self.rotation_face not in FACE_NORMALS:
            raise ValueError(f"Joint '{self.module_id}' rotation_face must be one of {sorted(FACE_NORMALS)}")
        joint_profile(self.profile)

    @property
    def profile_spec(self) -> JointModuleProfile:
        """Return the centrally managed size and motor definition."""
        return joint_profile(self.profile)

    @property
    def motorized(self) -> bool:
        """Return whether this profile supplies an actuator to the joint."""
        return self.profile_spec.motorized

    @property
    def size(self) -> Vec3:
        """Return profile dimensions oriented along this joint's output axis."""
        return self.profile_spec.oriented_size(self.rotation_face)

    @property
    def axis(self) -> Vec3:
        """Return the outward normal of the rotating output face."""
        return normal_vec(self.rotation_face)

    def mount_faces(self) -> dict[str, VoxelFace]:
        """Return six face-center ports with the rotation face on the output frame."""
        return {
            normal: VoxelFace(
                normal,
                self.module_id,
                tuple(0.5 * self.size[index] * value for index, value in enumerate(normal_vec(normal))),
                face_quat(normal),
                "moving" if normal == self.rotation_face else "root",
            )
            for normal in FACE_NORMALS
        }


@dataclass(frozen=True)
class ToolModule(VoxelModule):
    """A terminal tool profile with one selectable attachment face."""

    profile: str
    mount_face: str
    mount_twist_deg: float = 0.0
    type: ClassVar[str] = "tool"

    def __post_init__(self) -> None:
        """Validate the supported physical profile and mounting face."""
        if self.profile not in SUPPORTED_TOOL_PROFILES:
            raise ValueError(f"Unsupported tool profile '{self.profile}'; expected one of {SUPPORTED_TOOL_PROFILES}")
        if self.mount_face not in FACE_NORMALS:
            raise ValueError(f"Tool '{self.module_id}' mount_face must be one of {sorted(FACE_NORMALS)}")
        if not math.isfinite(self.mount_twist_deg):
            raise ValueError(f"Tool '{self.module_id}' mount_twist_deg must be finite")

    def mount_faces(self) -> dict[str, VoxelFace]:
        """Return the single exterior face permitted to attach this tool."""
        vector = normal_vec(self.mount_face)
        position = tuple(5.0 * value for value in vector)
        face = VoxelFace(self.mount_face, self.module_id, position, face_quat(self.mount_face))
        return {self.mount_face: face}


@dataclass(frozen=True)
class VoxelConnection:
    """A directed connection between two structural ports."""

    parent: str
    parent_face: str
    parent_frame: str
    child: str
    child_face: str
    child_frame: str


@dataclass(frozen=True)
class VoxelRobot:
    """A scaled module tree rooted at its selected kinematic base module."""

    robot_id: str
    modules: Mapping[str, VoxelModule]
    root_module: str
    connections: tuple[VoxelConnection, ...]
    grid_unit_m: float = 0.01
    @classmethod
    def from_spec(cls, robot_id: str, spec: VoxelRobotSpec) -> "VoxelRobot":
        """Construct topology from a grid-scaled voxel specification."""
        if not isinstance(spec, VoxelRobotSpec):
            raise TypeError("VoxelRobot.from_spec requires a VoxelRobotSpec")
        parsed_spec = spec
        if not math.isfinite(parsed_spec.grid_unit_m) or parsed_spec.grid_unit_m <= 0.0:
            raise ValueError("Voxel robot grid_unit_m must be finite and positive")

        modules: dict[str, VoxelModule] = {}
        for item in parsed_spec.modules:
            if item.type == "arm":
                assert item.size is not None
                module: VoxelModule = ArmModule(item.id, item.size, item.cube_size)
            elif item.type == "joint":
                assert item.rotation_face is not None
                assert item.profile is not None
                module = JointModule(item.id, item.rotation_face, item.profile)
            elif item.type == "tool":
                assert item.profile is not None and item.mount_face is not None
                module = ToolModule(item.id, item.profile, item.mount_face, item.mount_twist_deg)
            else:
                raise ValueError(f"Unsupported voxel module type '{item.type}'")
            modules[item.id] = module

        connections: list[VoxelConnection] = []
        children: set[str] = set()
        used_ports: set[tuple[str, str]] = set()
        outgoing = {module_id: 0 for module_id in modules}
        incoming = {module_id: 0 for module_id in modules}
        for item in parsed_spec.connections:
            left, right = parse_face_ref(item.a, modules), parse_face_ref(item.b, modules)
            if left.owner_id == right.owner_id:
                raise ValueError("Self-connection is not allowed")
            port_keys = ((left.owner_id, left.face_id), (right.owner_id, right.face_id))
            occupied = next((key for key in port_keys if key in used_ports), None)
            if occupied is not None:
                raise ValueError(f"Voxel face '{occupied[0]}:{occupied[1]}' already has a connection")
            if right.owner_id in children:
                raise ValueError(f"Child '{right.owner_id}' already has a parent")
            parent_faces = modules[left.owner_id].mount_faces()
            child_faces = modules[right.owner_id].mount_faces()
            cls._require_opposing_faces(parent_faces[left.face_id], child_faces[right.face_id])
            parent_face, child_face = parent_faces[left.face_id], child_faces[right.face_id]
            connections.append(VoxelConnection(left.owner_id, left.face_id, parent_face.frame, right.owner_id, right.face_id, child_face.frame))
            used_ports.update(port_keys)
            children.add(right.owner_id)
            outgoing[left.owner_id] += 1
            incoming[right.owner_id] += 1
        for module_id, module in modules.items():
            if isinstance(module, ToolModule) and (incoming[module_id] != 1 or outgoing[module_id] != 0):
                raise ValueError(f"Tool '{module_id}' must have exactly one incoming connection and no outgoing connections")
        roots = sorted(set(modules) - children)

        if len(roots) != 1:
            raise ValueError(f"Voxel robot must have one connected root; found {roots}")
        reachable = {roots[0]}
        while True:
            additions = {connection.child for connection in connections if connection.parent in reachable}
            if additions <= reachable:
                break
            reachable.update(additions)
        if reachable != set(modules):
            raise ValueError(f"Disconnected or cyclic voxel modules: {sorted(set(modules) - reachable)}")
        root_module = parsed_spec.root_module or roots[0]
        if root_module not in modules:
            raise ValueError(f"Voxel robot root_module '{root_module}' is not declared")
        oriented = cls._orient_connections(root_module, connections)
        return cls(
            robot_id,
            MappingProxyType(modules),
            root_module,
            oriented,
            parsed_spec.grid_unit_m,
        )

    @staticmethod
    def _orient_connections(
        root_module: str,
        connections: list[VoxelConnection],
    ) -> tuple[VoxelConnection, ...]:
        """Orient one validated module tree away from its selected root module."""
        adjacent: dict[str, list[VoxelConnection]] = {}
        for connection in connections:
            adjacent.setdefault(connection.parent, []).append(connection)
            adjacent.setdefault(connection.child, []).append(connection)
        oriented: list[VoxelConnection] = []
        visited = {root_module}
        pending = [root_module]
        while pending:
            parent = pending.pop(0)
            for connection in adjacent.get(parent, ()):
                if connection.parent == parent:
                    child = connection.child
                    directed = connection
                else:
                    child = connection.parent
                    directed = VoxelConnection(
                        connection.child,
                        connection.child_face,
                        connection.child_frame,
                        connection.parent,
                        connection.parent_face,
                        connection.parent_frame,
                    )
                if child in visited:
                    continue
                visited.add(child)
                pending.append(child)
                oriented.append(directed)
        if len(oriented) != len(connections):
            raise ValueError("Voxel robot connections cannot be oriented from root_module")
        return tuple(oriented)

    @staticmethod
    def _require_opposing_faces(left: VoxelFace, right: VoxelFace) -> None:
        """Require canonical outward normals to point in opposite directions."""
        a, b = face_outward_normal(left), face_outward_normal(right)
        if sum(a[index] * b[index] for index in range(3)) > -0.999:
            raise ValueError(f"Voxel connections require opposing faces: {left.ref.token()} -> {right.ref.token()}")

    def module_faces(self, module_id: str) -> Mapping[str, VoxelFace]:
        """Return the named ports belonging to one module."""
        try:
            return self.modules[module_id].mount_faces()
        except KeyError:
            raise KeyError(f"Unknown module '{module_id}'") from None

    def children_of(self, module_id: str) -> tuple[VoxelConnection, ...]:
        """Return ordered outgoing tree connections for a module."""
        return tuple(connection for connection in self.connections if connection.parent == module_id)

    def connection_transform(self, connection: VoxelConnection) -> tuple[Vec3, Quat]:
        """Return an untwisted zero-configuration attachment in voxel units."""
        parent_face = self.module_faces(connection.parent)[connection.parent_face]
        child_face = self.module_faces(connection.child)[connection.child_face]
        # Valid voxel connections use opposing local faces, so both modules
        # share the same coordinate frame. Rotating the child introduces an
        # arbitrary 180-degree twist that reverses its hinge directions.
        quaternion: Quat = (1.0, 0.0, 0.0, 0.0)
        rotated_child = child_face.local_pos
        position = tuple(parent_face.local_pos[index] - rotated_child[index] for index in range(3))
        return position, quaternion

    def joint_modules(self) -> tuple[JointModule, ...]:
        """Return structural joint modules in deterministic module order."""
        return tuple(module for module in self.modules.values() if isinstance(module, JointModule))

    def visualize(
        self,
        output_path: str | Path | None = None,
        *,
        show: bool = True,
    ) -> None:
        """Open a gridded 3D voxel view of the robot's zero configuration.

        The root module is translated so that its first root cube occupies the
        unit cell from ``[0, 0, 0]`` through ``[1, 1, 1]``. Arm cells are
        white, joint cells are grey, and tool placeholders are orange.
        Set ``output_path`` to save a PNG or other Matplotlib-supported image,
        and ``show=False`` for headless use.
        """
        from ..rendering.static_viewer import show_voxel

        show_voxel(self, output_path, show=show)


def voxel_spec_from_document(data: Mapping[str, Any]) -> VoxelRobotSpec:
    """Extract the grid topology from a schema-validated robot document."""
    modules: list[VoxelModuleSpec] = []
    seen: set[str] = set()
    for raw_module in data["modules"]:
        module_id = raw_module["id"]
        if module_id in seen:
            raise ValueError(
                f"Voxel module ID must be unique: {module_id!r}"
            )
        seen.add(module_id)
        module_type = raw_module["type"]
        if module_type == "arm":
            cube_size = float(raw_module.get("size", 10.0))
            size = tuple(float(value) * cube_size for value in raw_module["size_units"])
            modules.append(VoxelModuleSpec(module_id, module_type, size, cube_size=cube_size))
        elif module_type == "joint":
            modules.append(
                VoxelModuleSpec(
                    module_id, module_type,
                    rotation_face=raw_module["rotation_face"], profile=raw_module["profile"],
                )
            )
        elif module_type == "tool":
            modules.append(VoxelModuleSpec(
                module_id,
                module_type,
                profile=raw_module["profile"],
                mount_face=raw_module["mount_face"],
                mount_twist_deg=float(raw_module.get("mount_twist_deg", 0.0)),
            ))
        else:
            raise ValueError(f"Unsupported voxel module type '{module_type}'")

    connections = tuple(
        VoxelConnectionSpec(connection["a"], connection["b"])
        for connection in data["connections"]
    )
    return VoxelRobotSpec(
        tuple(modules),
        connections,
        data.get("root_module"),
        float(data["grid_unit"]),
    )


def modules_adjacent(robot: VoxelRobot, left: str, right: str) -> bool:
    """Return whether two modules have a direct tree connection."""
    return any({connection.parent, connection.child} == {left, right} for connection in robot.connections)
