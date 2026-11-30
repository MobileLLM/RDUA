"""Engine-neutral resolved workspace models for task-scene serialization."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from pathlib import Path
from types import MappingProxyType
from typing import Any, Literal, Mapping, TypeAlias
from xml.etree import ElementTree

from .spatial import (
    IDENTITY_TRANSFORM,
    compose_transform,
    pose_from_look_at,
    quat_from_axis_angle,
    quat_from_two_vectors,
    quat_mul,
    rotate_vec,
)
from .camera import CameraSpec
from .types import Transform, Vec3
from .robot import GeometrySpec, InertialSpec, MaterialSpec, MeshAsset
from .document_validation import load_validated_document, validate_document


# === Workspace Objects ===


@dataclass(frozen=True)
class WorkspaceBody:
    """One named static or free rigid body in a resolved workspace."""

    id: str
    pose: Transform = IDENTITY_TRANSFORM
    is_static: bool = True
    inertial: InertialSpec | None = None
    visuals: tuple[GeometrySpec, ...] = ()
    collisions: tuple[GeometrySpec, ...] = ()

    def __post_init__(self) -> None:
        """Validate the body's stable identifier and dynamic mass data."""
        _require_identifier(self.id, "Workspace body")
        if not self.is_static and self.inertial is None:
            raise ValueError(f"Dynamic workspace body '{self.id}' requires inertia")

    @property
    def size_m(self) -> tuple[float, float, float]:
        """Return the dimensions of this body's sole box collision shape."""
        boxes = tuple(item for item in self.collisions if item.shape == "box")
        if len(boxes) != 1 or len(boxes[0].size) != 3:
            raise ValueError(
                f"Workspace body '{self.id}' has no unambiguous box dimensions"
            )
        return tuple(float(value) * 2.0 for value in boxes[0].size)  # type: ignore[return-value]


# === Articulated Assets ===


@dataclass(frozen=True)
class ArticulatedLink:
    """One rigid link in an engine-neutral articulated workspace asset."""

    id: str
    inertial: InertialSpec
    visuals: tuple[GeometrySpec, ...] = ()
    collisions: tuple[GeometrySpec, ...] = ()

    def __post_init__(self) -> None:
        """Validate the link's stable identifier."""
        _require_identifier(self.id, "Articulated link")


@dataclass(frozen=True)
class ArticulatedJoint:
    """One fixed, revolute, or prismatic edge in an articulated asset."""

    id: str
    parent_link_id: str
    child_link_id: str
    type: Literal["fixed", "revolute", "prismatic"]
    origin: Transform = IDENTITY_TRANSFORM
    axis: Vec3 = (0.0, 0.0, 1.0)
    limits: tuple[float, float] | None = None
    damping: float = 0.0

    def __post_init__(self) -> None:
        """Validate joint topology and passive joint dynamics."""
        _require_identifier(self.id, "Articulated joint")
        _require_identifier(self.parent_link_id, "Articulated joint parent link")
        _require_identifier(self.child_link_id, "Articulated joint child link")
        if self.parent_link_id == self.child_link_id:
            raise ValueError(f"Articulated joint '{self.id}' cannot join a link to itself")
        if self.type not in {"fixed", "revolute", "prismatic"}:
            raise ValueError(f"Articulated joint '{self.id}' has unsupported type")
        if self.type == "fixed" and self.limits is not None:
            raise ValueError(f"Fixed joint '{self.id}' cannot define limits")
        if self.limits is not None and self.limits[0] >= self.limits[1]:
            raise ValueError(f"Joint '{self.id}' limits must be increasing")
        if self.damping < 0.0:
            raise ValueError(f"Joint '{self.id}' damping must be non-negative")


@dataclass(frozen=True)
class ArticulatedAsset:
    """Reusable resolved geometry and topology for one articulated object."""

    id: str
    root_link_id: str
    links: Mapping[str, ArticulatedLink]
    joints: tuple[ArticulatedJoint, ...] = ()
    meshes: Mapping[str, MeshAsset] = field(default_factory=dict)

    def __post_init__(self) -> None:
        """Freeze and validate the asset's tree topology and named resources."""
        _require_identifier(self.id, "Articulated asset")
        _require_identifier(self.root_link_id, "Articulated asset root link")
        links = _frozen_mapping(self.links)
        meshes = _frozen_mapping(self.meshes)
        object.__setattr__(self, "links", links)
        object.__setattr__(self, "meshes", meshes)
        if self.root_link_id not in links:
            raise ValueError(
                f"Articulated asset '{self.id}' has unknown root link "
                f"'{self.root_link_id}'"
            )
        if any(link_id != link.id for link_id, link in links.items()):
            raise ValueError("Articulated asset link mapping keys must match link IDs")

        joint_ids: set[str] = set()
        child_links: set[str] = set()
        children_by_link: dict[str, set[str]] = {}
        for joint in self.joints:
            if joint.id in joint_ids:
                raise ValueError(f"Articulated asset '{self.id}' repeats joint '{joint.id}'")
            joint_ids.add(joint.id)
            if joint.parent_link_id not in links or joint.child_link_id not in links:
                raise ValueError(
                    f"Articulated joint '{joint.id}' references an unknown link"
                )
            if joint.child_link_id == self.root_link_id:
                raise ValueError("An articulated asset root link cannot have a parent")
            if joint.child_link_id in child_links:
                raise ValueError(
                    f"Articulated asset '{self.id}' gives link "
                    f"'{joint.child_link_id}' multiple parents"
                )
            child_links.add(joint.child_link_id)
            children_by_link.setdefault(joint.parent_link_id, set()).add(
                joint.child_link_id
            )

        reachable = {self.root_link_id}
        pending = [self.root_link_id]
        while pending:
            link_id = pending.pop()
            for child_id in children_by_link.get(link_id, ()):
                if child_id not in reachable:
                    reachable.add(child_id)
                    pending.append(child_id)
        if reachable != set(links):
            missing = ", ".join(sorted(set(links) - reachable))
            raise ValueError(
                f"Articulated asset '{self.id}' is disconnected at: {missing}"
            )


@dataclass(frozen=True)
class UrdfAsset:
    """A deferred URDF source for one workspace articulation asset."""

    path: Path | str
    package_dir: Path | str | None = None
    scale: float = 1.0

    def __post_init__(self) -> None:
        """Normalize source paths without loading the deferred URDF file."""
        source = Path(self.path)
        package_dir = (
            None if self.package_dir is None else Path(self.package_dir)
        )
        object.__setattr__(self, "path", source)
        object.__setattr__(self, "package_dir", package_dir)
        if not source.name:
            raise ValueError("URDF asset path must name a file")
        if self.scale <= 0.0:
            raise ValueError("URDF asset scale must be positive")


@dataclass(frozen=True)
class NormalizedObjectAsset:
    """A paired MuJoCo and URDF source from the normalized object collection."""

    root: Path | str
    scale: float = 1.0

    def __post_init__(self) -> None:
        """Normalize the asset directory and require both supported model files."""
        root = Path(self.root)
        object.__setattr__(self, "root", root)
        if not root.is_dir():
            raise ValueError(f"Normalized object asset directory does not exist: {root}")
        if not (root / "model.xml").is_file() or not (root / "model.urdf").is_file():
            raise ValueError(
                f"Normalized object asset '{root}' must contain model.xml and model.urdf"
            )
        if self.scale <= 0.0:
            raise ValueError("Normalized object asset scale must be positive")

    @property
    def mujoco_path(self) -> Path:
        """Return the MuJoCo model selected for this engine-neutral asset."""
        return self.root / "model.xml"

    @property
    def sapien_path(self) -> Path:
        """Return the URDF model selected for this engine-neutral asset."""
        return self.root / "model.urdf"


ArticulationSource: TypeAlias = ArticulatedAsset | UrdfAsset | NormalizedObjectAsset


# === Workspace Articulations and Frames ===


@dataclass(frozen=True)
class WorkspaceArticulation:
    """One resolved or deferred articulated asset placed in a workspace."""

    id: str
    source: ArticulationSource
    root_pose: Transform = IDENTITY_TRANSFORM
    fixed_root: bool = True
    initial_joint_positions: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        """Freeze initial positions and validate resolved articulation limits."""
        _require_identifier(self.id, "Workspace articulation")
        positions = _frozen_mapping(self.initial_joint_positions)
        object.__setattr__(self, "initial_joint_positions", positions)
        if not isinstance(self.source, (ArticulatedAsset, UrdfAsset, NormalizedObjectAsset)):
            raise TypeError(
                "Workspace articulation source must be an ArticulatedAsset "
                "UrdfAsset, or NormalizedObjectAsset"
            )
        for joint_id, position in positions.items():
            if not math.isfinite(position):
                raise ValueError(
                    f"Workspace articulation '{self.id}' has non-finite "
                    f"position for joint '{joint_id}'"
                )
        if isinstance(self.source, (UrdfAsset, NormalizedObjectAsset)):
            return
        joints = {
            joint.id: joint
            for joint in self.source.joints
            if joint.type != "fixed"
        }
        unknown = set(positions) - set(joints)
        if unknown:
            labels = ", ".join(sorted(unknown))
            raise ValueError(
                f"Workspace articulation '{self.id}' has unknown joint positions: "
                f"{labels}"
            )
        for joint_id, position in positions.items():
            limits = joints[joint_id].limits
            if limits is not None and not limits[0] <= position <= limits[1]:
                raise ValueError(
                    f"Workspace articulation '{self.id}' position for joint "
                    f"'{joint_id}' is outside its limits"
                )


@dataclass(frozen=True)
class WorkspaceObject:
    """One normalized rigid object placed in a workspace independently of backend."""

    id: str
    source: NormalizedObjectAsset
    root_pose: Transform = IDENTITY_TRANSFORM
    fixed_root: bool = False
    initial_joint_positions: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        """Validate the object identifier and normalized source contract."""
        _require_identifier(self.id, "Workspace object")
        if not isinstance(self.source, NormalizedObjectAsset):
            raise TypeError("Workspace object source must be a NormalizedObjectAsset")
        if self.fixed_root:
            raise ValueError("Workspace objects must be movable; use fixtures for fixed assets")
        positions = _frozen_mapping(self.initial_joint_positions)
        object.__setattr__(self, "initial_joint_positions", positions)
        if any(not math.isfinite(position) for position in positions.values()):
            raise ValueError(f"Workspace object '{self.id}' has non-finite joint positions")


@dataclass(frozen=True)
class InfiniteGround:
    """One infinite layout plane with no finite bounds for robot mounting."""

    id: str
    elevation_m: float = 0.0
    appearance: tuple[float, float, float, float] = (0.72, 0.74, 0.78, 1.0)

    def __post_init__(self) -> None:
        """Validate the plane's stable identifier and finite elevation."""
        _require_identifier(self.id, "Infinite ground")
        if not math.isfinite(self.elevation_m):
            raise ValueError("Infinite ground elevation must be finite")


@dataclass(frozen=True)
class WorkspaceLayout:
    """Own the required ground plus optional fixed room enclosure bodies."""

    ground: WorkspaceBody | InfiniteGround
    walls: Mapping[str, WorkspaceBody] = field(default_factory=dict)
    roof: WorkspaceBody | None = None

    def __post_init__(self) -> None:
        """Freeze layout members and require all finite layout bodies to be fixed."""
        walls = _frozen_mapping(self.walls)
        object.__setattr__(self, "walls", walls)
        finite = self.finite_bodies
        if any(not body.is_static for body in finite.values()):
            raise ValueError("Layout bodies must be fixed")
        if any(key != body.id for key, body in walls.items()):
            raise ValueError("Workspace layout wall mapping keys must match body IDs")
        ids = [self.ground.id, *walls]
        if self.roof is not None:
            ids.append(self.roof.id)
        if len(ids) != len(set(ids)):
            raise ValueError("Workspace layout IDs must be unique")

    @property
    def finite_bodies(self) -> Mapping[str, WorkspaceBody]:
        """Return finite layout bodies in their explicit loading order."""
        result: dict[str, WorkspaceBody] = {}
        if isinstance(self.ground, WorkspaceBody):
            result[self.ground.id] = self.ground
        result.update(self.walls)
        if self.roof is not None:
            result[self.roof.id] = self.roof
        return MappingProxyType(result)


@dataclass(frozen=True)
class WorkspaceFrame:
    """A world, body-local, or articulation-link-local frame in a workspace."""

    entity_id: str | None
    link_id: str | None = None
    local_pose: Transform = IDENTITY_TRANSFORM

    def __post_init__(self) -> None:
        """Validate frame identifiers before workspace ownership resolution."""
        if self.entity_id is not None:
            _require_identifier(self.entity_id, "Workspace frame entity")
        if self.link_id is not None:
            if self.entity_id is None:
                raise ValueError("A world frame cannot name a link")
            _require_identifier(self.link_id, "Workspace frame link")


@dataclass(frozen=True)
class WorkspaceMount:
    """An atomic frame at the robot's base contact center, with outward local Z."""

    id: str
    frame: WorkspaceFrame

    def __post_init__(self) -> None:
        """Require a finite position and a unit quaternion for an exact mount frame."""
        _require_identifier(self.id, "Workspace mount")
        position, quaternion = self.frame.local_pose
        if len(position) != 3 or not all(math.isfinite(value) for value in position):
            raise ValueError(f"Workspace mount '{self.id}' requires three finite coordinates")
        if (len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion)
                or abs(sum(value * value for value in quaternion) - 1.0) > 1e-6):
            raise ValueError(f"Workspace mount '{self.id}' requires a unit quaternion")


@dataclass(frozen=True)
class WorkspaceRegion:
    """An oriented box whose zero local Z size defines a surface."""

    id: str
    frame: WorkspaceFrame
    size_m: Vec3
    allows: frozenset[str] = field(default_factory=frozenset)

    def __post_init__(self) -> None:
        """Validate region identifier, dimensions, and capabilities."""
        _require_identifier(self.id, "Workspace region")
        if (len(self.size_m) != 3 or not all(math.isfinite(value) for value in self.size_m)
                or self.size_m[0] <= 0.0 or self.size_m[1] <= 0.0 or self.size_m[2] < 0.0):
            raise ValueError(f"Workspace region '{self.id}' requires positive X/Y sizes and nonnegative Z")
        position, quaternion = self.frame.local_pose
        if len(position) != 3 or not all(math.isfinite(value) for value in position):
            raise ValueError(f"Workspace region '{self.id}' requires three finite coordinates")
        if (len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion)
                or abs(sum(value * value for value in quaternion) - 1.0) > 1e-6):
            raise ValueError(f"Workspace region '{self.id}' requires a unit quaternion")
        valid_capabilities = {"object_spawn", "object_goal"}
        if not self.allows.issubset(valid_capabilities):
            invalid = self.allows - valid_capabilities
            raise ValueError(
                f"Workspace region '{self.id}' has invalid capabilities: {invalid}"
            )

    @property
    def kind(self) -> Literal["surface", "volume"]:
        """Derive the geometric kind without storing a second source of truth."""
        return "surface" if self.size_m[2] == 0.0 else "volume"


# === Workspace Rendering ===


@dataclass(frozen=True)
class WorkspaceCamera(CameraSpec):
    """An engine-neutral default camera, optionally mounted to a workspace frame."""

    depth: bool = True
    parent: WorkspaceFrame | None = None

    def __post_init__(self) -> None:
        """Validate the camera identifier, clipping range, and image dimensions."""
        super().__post_init__()


@dataclass(frozen=True)
class WorkspaceLight:
    """An engine-neutral default directional or point light."""

    id: str
    type: Literal["directional", "point"]
    color: Vec3
    local_pose: Transform = IDENTITY_TRANSFORM
    parent: WorkspaceFrame | None = None
    shadow: bool = True

    def __post_init__(self) -> None:
        """Validate the light identifier and non-negative color channels."""
        _require_identifier(self.id, "Workspace light")
        if self.type not in {"directional", "point"}:
            raise ValueError(f"Workspace light '{self.id}' has unsupported type")
        if any(component < 0.0 for component in self.color):
            raise ValueError(f"Workspace light '{self.id}' color must be non-negative")


@dataclass(frozen=True)
class WorkspaceRendering:
    """Default engine-neutral lighting and cameras supplied by a workspace."""

    ambient: Vec3 = (0.25, 0.25, 0.25)
    cameras: tuple[WorkspaceCamera, ...] = ()
    lights: tuple[WorkspaceLight, ...] = ()
    main_camera_id: str | None = None

    def __post_init__(self) -> None:
        """Validate rendering defaults and the optional free-camera selection."""
        if any(component < 0.0 for component in self.ambient):
            raise ValueError("Workspace ambient light must be non-negative")
        _require_unique_ids(self.cameras, "Workspace camera")
        _require_unique_ids(self.lights, "Workspace light")
        if self.main_camera_id is not None and self.main_camera_id not in {
            camera.id for camera in self.cameras
        }:
            raise ValueError(
                f"Workspace main camera '{self.main_camera_id}' is not declared"
            )

    @property
    def main_camera(self) -> WorkspaceCamera | None:
        """Return the selected fixed workspace camera, when one is declared."""
        return next(
            (camera for camera in self.cameras if camera.id == self.main_camera_id),
            None,
        )


# === Workspace Document ===


@dataclass(frozen=True)
class Workspace:
    """Engine-neutral workspace with explicit layout, fixture, and object ownership."""

    id: str
    layout: WorkspaceLayout | None = None
    fixtures: Mapping[str, WorkspaceBody] = field(default_factory=dict)
    fixture_articulations: Mapping[str, WorkspaceArticulation] = field(default_factory=dict)
    objects: Mapping[str, WorkspaceObject] = field(default_factory=dict)
    task_objects: Mapping[str, WorkspaceObject | WorkspaceBody] = field(default_factory=dict)
    regions: Mapping[str, WorkspaceRegion] = field(default_factory=dict)
    rendering: WorkspaceRendering = field(default_factory=WorkspaceRendering)
    mounts: Mapping[str, WorkspaceMount] = field(default_factory=dict)
    fixture_parents: Mapping[str, WorkspaceFrame] = field(default_factory=dict)

    @classmethod
    def from_yaml(cls, path: str | Path) -> "Workspace":
        """Load and validate a workspace DSL document from YAML."""
        from .workspace_library import load_workspace_file

        return load_workspace_file(path)

    @classmethod
    def from_spec(cls, source: Mapping[str, Any]) -> "Workspace":
        """Validate an in-memory workspace specification and resolve its scene model."""
        document = validate_document(source, schema_name="workspace.schema.yaml")
        if isinstance(document["layout"], str):
            raise ValueError(
                "A composed workspace requires Workspace.from_yaml() so relative "
                "layout and style paths have a source directory"
            )
        return cls._from_document(document, None)

    @classmethod
    def _from_document(cls, data: Mapping[str, Any], source: Path | None) -> "Workspace":
        """Parse a YAML workspace document and resolve its neutral scene records."""
        raw_layout = data["layout"]
        declared_ids = [raw_layout["ground"]["id"]]
        declared_ids.extend(raw["id"] for raw in raw_layout.get("walls", []))
        if raw_layout.get("roof") is not None:
            declared_ids.append(raw_layout["roof"]["id"])
        declared_ids.extend(raw["id"] for raw in data.get("fixtures", []))
        declared_ids.extend(raw["id"] for raw in data.get("objects", []))
        if len(declared_ids) != len(set(declared_ids)):
            raise ValueError("Workspace layout, fixture, and object IDs must be globally unique")
        raw_ground = raw_layout["ground"]
        if raw_ground.get("infinite", False):
            appearance = raw_ground.get("appearance", {})
            ground: WorkspaceBody | InfiniteGround = InfiniteGround(
                raw_ground["id"], float(raw_ground.get("elevation_m", 0.0)),
                tuple(appearance.get("color_rgba", (0.72, 0.74, 0.78, 1.0))),
            )
        else:
            ground = _box_body(raw_ground, raw_ground["id"], source)
        walls = {raw["id"]: _box_body(raw, raw["id"], source) for raw in raw_layout.get("walls", [])}
        raw_roof = raw_layout.get("roof")
        layout = WorkspaceLayout(
            ground, walls,
            None if raw_roof is None else _box_body(raw_roof, raw_roof["id"], source),
        )
        fixtures: dict[str, WorkspaceBody] = {}
        articulations: dict[str, WorkspaceArticulation] = {}
        objects: dict[str, WorkspaceObject] = {}
        for entity in data.get("fixtures", []):
            entity_type = entity["type"]
            entity_id = entity["id"]
            if entity_type == "box":
                fixtures[entity_id] = _box_body(entity, entity_id, source)
            elif entity_type == "sphere":
                fixtures[entity_id] = _sphere_body(entity, entity_id, source)
            elif entity_type == "mesh":
                articulations[entity_id] = _fixture_asset(entity, entity_id, source)
            else:
                raise ValueError(f"Unsupported fixture type '{entity_type}'")
        for entity in data.get("objects", []):
            entity_id = entity["id"]
            objects[entity_id] = _workspace_object(entity, entity_id, source)
        fixture_parents = {
            entity["id"]: WorkspaceFrame(
                entity["parent"]["entity"], link_id=entity["parent"].get("link"),
                local_pose=_pose(entity["pose"]),
            )
            for entity in data.get("fixtures", []) if "parent" in entity
        }
        raw_regions = tuple(data.get("regions", ()))
        if len({raw["id"] for raw in raw_regions}) != len(raw_regions):
            raise ValueError("Workspace region IDs must be unique")
        regions = {
            raw["id"]: _declared_region(raw)
            for raw in raw_regions
        }
        raw_mounts = tuple(data.get("mounts", ()))
        if len({raw["id"] for raw in raw_mounts}) != len(raw_mounts):
            raise ValueError("Workspace mount IDs must be unique")
        mounts = {
            raw["id"]: WorkspaceMount(raw["id"], WorkspaceFrame(
                raw["target"], link_id=raw.get("link_id"),
                local_pose=(tuple(raw["position_m"]), tuple(raw["quaternion_wxyz"])),
            ))
            for raw in raw_mounts
        }
        workspace_id = data.get("id", source.stem if source is not None else "workspace")
        return cls(
            workspace_id, layout=layout, fixtures=fixtures,
            fixture_articulations=articulations,
            objects=objects, regions=regions, mounts=mounts, fixture_parents=fixture_parents,
            rendering=_workspace_rendering(data),
        )

    @classmethod
    def task_objects_from_document(cls, data: Mapping[str, Any], source: Path | None) -> Mapping[str, WorkspaceObject | WorkspaceBody]:
        """Resolve task objects and movable primitives from their manifest."""
        objects: dict[str, WorkspaceObject | WorkspaceBody] = {}
        for raw in data.get("objects", []):
            object_id = raw["id"]
            if object_id in objects:
                raise ValueError(f"Task object IDs must be unique: {object_id}")
            objects[object_id] = _workspace_object(raw, object_id, source)
        return MappingProxyType(objects)

    def compose(self, task_objects: Mapping[str, WorkspaceObject | WorkspaceBody]) -> "Workspace":
        """Append task-scoped objects, rejecting any global ID collision."""
        return Workspace(
            self.id, layout=self.layout, fixtures=self.fixtures,
            fixture_articulations=self.fixture_articulations, objects=self.objects,
            task_objects=task_objects, regions=self.regions, mounts=self.mounts,
            rendering=self.rendering, fixture_parents=self.fixture_parents,
        )

    def __post_init__(self) -> None:
        """Freeze named contents and validate all internal frame references."""
        _require_identifier(self.id, "Workspace")
        if not isinstance(self.layout, WorkspaceLayout):
            raise TypeError("Workspace requires a WorkspaceLayout")
        fixtures = _frozen_mapping(self.fixtures)
        articulations = _frozen_mapping(self.fixture_articulations)
        objects = _frozen_mapping(self.objects)
        task_objects = _frozen_mapping(self.task_objects)
        regions = _frozen_mapping(self.regions)
        mounts = _frozen_mapping(self.mounts)
        fixture_parents = _frozen_mapping(self.fixture_parents)
        object.__setattr__(self, "fixtures", fixtures)
        object.__setattr__(self, "fixture_articulations", articulations)
        object.__setattr__(self, "objects", objects)
        object.__setattr__(self, "task_objects", task_objects)
        object.__setattr__(self, "regions", regions)
        object.__setattr__(self, "mounts", mounts)
        object.__setattr__(self, "fixture_parents", fixture_parents)
        layout_ids = (*self.layout.finite_bodies,) if isinstance(self.layout.ground, WorkspaceBody) else (self.layout.ground.id,)
        entity_ids = (*layout_ids, *fixtures, *articulations, *objects, *task_objects)
        if len(entity_ids) != len(set(entity_ids)):
            duplicate_ids = ", ".join(sorted(
                entity_id for entity_id in set(entity_ids)
                if entity_ids.count(entity_id) > 1
            ))
            raise ValueError(
                f"Workspace '{self.id}' repeats entity IDs: {duplicate_ids}"
            )
        if any(body_id != body.id for body_id, body in fixtures.items()):
            raise ValueError("Workspace fixture mapping keys must match body IDs")
        if any(item_id != item.id for item_id, item in articulations.items()):
            raise ValueError("Workspace articulation mapping keys must match IDs")
        if any(item_id != item.id for item_id, item in objects.items()):
            raise ValueError("Workspace object mapping keys must match IDs")
        if any(item_id != item.id for item_id, item in task_objects.items()):
            raise ValueError("Workspace task object mapping keys must match IDs")
        if any(region_id != region.id for region_id, region in regions.items()):
            raise ValueError("Workspace region mapping keys must match region IDs")
        resolved: set[str] = set()

        def validate_parent(entity_id: str, chain: tuple[str, ...] = ()) -> None:
            """Reject unknown fixture parents and report the complete parent cycle."""
            if entity_id in chain:
                raise ValueError(f"Circular fixture parent: {' -> '.join((*chain, entity_id))}")
            if entity_id in resolved or entity_id not in fixture_parents:
                return
            if entity_id not in fixtures and entity_id not in articulations:
                raise ValueError(f"Fixture parent declared for unknown fixture '{entity_id}'")
            parent = fixture_parents[entity_id]
            self._validate_frame(parent)
            validate_parent(parent.entity_id, (*chain, entity_id))
            resolved.add(entity_id)

        for entity_id in fixture_parents:
            validate_parent(entity_id)
        # Keep initial world poses available to previews; retain relative poses in fixture_parents.
        fixtures = {
            key: replace(body, pose=self.frame_world_pose(WorkspaceFrame(key)))
            if key in fixture_parents else body
            for key, body in fixtures.items()
        }
        articulations = {
            key: replace(item, root_pose=self.frame_world_pose(WorkspaceFrame(key)))
            if key in fixture_parents else item
            for key, item in articulations.items()
        }
        object.__setattr__(self, "fixtures", _frozen_mapping(fixtures))
        object.__setattr__(self, "fixture_articulations", _frozen_mapping(articulations))
        for region in regions.values():
            self._validate_frame(region.frame)
        if any(mount_id != mount.id for mount_id, mount in mounts.items()):
            raise ValueError("Workspace mount mapping keys must match mount IDs")
        for mount in mounts.values():
            self._validate_frame(mount.frame)
            self.frame_world_pose(mount.frame)
        for camera in self.rendering.cameras:
            if camera.parent is not None:
                self._validate_frame(camera.parent)
        for light in self.rendering.lights:
            if light.parent is not None:
                self._validate_frame(light.parent)

    @property
    def bodies(self) -> Mapping[str, WorkspaceBody]:
        """Return finite layout and primitive fixture bodies for runtime compatibility."""
        return MappingProxyType({**self.layout.finite_bodies, **self.fixtures})

    @property
    def articulations(self) -> Mapping[str, WorkspaceArticulation]:
        """Return fixed fixture articulations for runtime compatibility."""
        return self.fixture_articulations

    @property
    def all_objects(self) -> Mapping[str, WorkspaceObject | WorkspaceBody]:
        """Return persistent workspace objects followed by task-scoped objects."""
        return MappingProxyType({**self.objects, **self.task_objects})

    def _validate_frame(self, frame: WorkspaceFrame) -> None:
        """Require a world frame or an existing body or articulation link."""
        if frame.entity_id is None:
            return
        if isinstance(self.layout.ground, InfiniteGround) and frame.entity_id == self.layout.ground.id:
            raise ValueError("An infinite layout ground cannot be a robot mount target")
        if frame.entity_id in self.bodies or isinstance(self.all_objects.get(frame.entity_id), WorkspaceBody):
            if frame.link_id is not None:
                raise ValueError(
                    f"Workspace body frame '{frame.entity_id}' cannot name a link"
                )
            return
        try:
            articulation = self.articulations.get(frame.entity_id) or self.all_objects[frame.entity_id]
        except KeyError:
            raise ValueError(
                f"Workspace '{self.id}' frame references unknown entity "
                f"'{frame.entity_id}'"
            ) from None
        if frame.link_id is None:
            return
        if (
            isinstance(articulation.source, ArticulatedAsset)
            and frame.link_id not in articulation.source.links
        ):
            raise ValueError(
                f"Workspace articulation frame '{frame.entity_id}' names "
                f"unknown link '{frame.link_id}'"
            )
        if isinstance(articulation.source, (NormalizedObjectAsset, UrdfAsset)):
            _asset_link_pose(articulation, frame.link_id)

    def region_world_pose(
        self, region_id: str, offset_m: Vec3 = (0.0, 0.0, 0.0),
        *, joint_positions: Mapping[str, float] | None = None,
    ) -> Transform:
        """Resolve a region using supplied joint positions, or authored initial state."""
        try:
            region = self.regions[region_id]
        except KeyError:
            raise ValueError(f"Workspace '{self.id}' has no region '{region_id}'") from None
        return compose_transform(
            *self.frame_world_pose(region.frame, joint_positions=joint_positions),
            offset_m, (1.0, 0.0, 0.0, 0.0),
        )

    def frame_world_pose(
        self, frame: WorkspaceFrame, *, joint_positions: Mapping[str, float] | None = None,
    ) -> Transform:
        """Resolve a world, body, or link frame using authored or supplied joint positions."""
        self._validate_frame(frame)
        if frame.entity_id is None:
            return frame.local_pose
        item = self.bodies.get(frame.entity_id) or self.articulations.get(frame.entity_id) or self.all_objects[frame.entity_id]
        parent = self.fixture_parents.get(frame.entity_id)
        body_pose = (
            self.frame_world_pose(parent, joint_positions=joint_positions)
            if parent is not None else item.pose if isinstance(item, WorkspaceBody) else item.root_pose
        )
        if frame.link_id is not None:
            body_pose = _asset_link_pose(replace(item, root_pose=body_pose), frame.link_id, joint_positions)
        return compose_transform(*body_pose, *frame.local_pose)

    def mount_world_pose(
        self, mount_id: str, *, joint_positions: Mapping[str, float] | None = None,
    ) -> Transform:
        """Resolve one atomic robot base contact frame in world coordinates."""
        try:
            mount = self.mounts[mount_id]
        except KeyError:
            raise ValueError(f"Workspace '{self.id}' has no mount '{mount_id}'") from None
        return self.frame_world_pose(mount.frame, joint_positions=joint_positions)


# === Workspace Document Parsing ===


def _asset_link_pose(
    asset: WorkspaceArticulation | WorkspaceObject, link_id: str,
    joint_positions: Mapping[str, float] | None = None,
) -> Transform:
    """Evaluate an asset link using its root pose and initial or supplied joint positions."""
    positions = {**asset.initial_joint_positions, **(joint_positions or {})}
    if isinstance(asset.source, ArticulatedAsset):
        if link_id not in asset.source.links:
            raise ValueError(f"Unknown asset link '{link_id}'")
        parents = {joint.child_link_id: joint for joint in asset.source.joints}
        chain = []
        while link_id in parents:
            joint = parents[link_id]
            chain.append(joint)
            link_id = joint.parent_link_id
        pose = asset.root_pose
        for joint in reversed(chain):
            pose = compose_transform(*pose, *joint.origin)
            value = float(positions.get(joint.id, 0.0))
            if joint.type == 'revolute':
                motion = ((0.0, 0.0, 0.0), quat_from_axis_angle(joint.axis, value))
            elif joint.type == 'prismatic':
                motion = (tuple(v * value for v in joint.axis), (1.0, 0.0, 0.0, 0.0))
            else:
                continue
            pose = compose_transform(*pose, *motion)
        return pose
    if isinstance(asset.source, NormalizedObjectAsset):
        root = ElementTree.parse(asset.source.mujoco_path).find('./worldbody/body')
        if root is not None and root.get('name') == link_id:
            return asset.root_pose
        urdf_path = asset.source.sapien_path
    else:
        urdf_path = asset.source.path
    robot = ElementTree.parse(urdf_path).getroot()
    links = {link.get('name') for link in robot.findall('link')}
    if link_id not in links:
        raise ValueError(f"Unknown asset region link '{link_id}'")
    parents = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    chain = []
    visited = set()
    while link_id in parents:
        if link_id in visited:
            raise ValueError('Cyclic asset link hierarchy')
        visited.add(link_id)
        joint = parents[link_id]
        chain.append(joint)
        link_id = joint.find('parent').get('link')
    pose = asset.root_pose
    for joint in reversed(chain):
        origin = joint.find('origin')
        xyz = tuple(float(v) * asset.source.scale for v in
                    (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split())
        rpy = tuple(float(v) for v in
                    (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split())
        rotation = quat_mul(quat_from_axis_angle((0, 0, 1), rpy[2]),
                            quat_mul(quat_from_axis_angle((0, 1, 0), rpy[1]),
                                     quat_from_axis_angle((1, 0, 0), rpy[0])))
        local = (xyz, rotation)
        pose = compose_transform(*pose, *local)
        kind = joint.get('type')
        if kind == 'fixed':
            continue
        axis_node = joint.find('axis')
        axis = tuple(float(v) for v in
                     (axis_node.get('xyz', '1 0 0') if axis_node is not None else '1 0 0').split())
        value = float(positions.get(joint.get('name'), 0.0))
        if not math.isfinite(value):
            raise ValueError('Region joint positions must be finite')
        if kind == 'prismatic':
            motion = (tuple(v * value * asset.source.scale for v in axis), (1.0, 0.0, 0.0, 0.0))
        elif kind in ('revolute', 'continuous'):
            motion = ((0.0, 0.0, 0.0), quat_from_axis_angle(axis, value))
        else:
            raise ValueError(f"Unsupported region joint type '{kind}'")
        pose = compose_transform(*pose, *motion)
    return pose


def _declared_region(data: Mapping[str, Any]) -> WorkspaceRegion:
    """Parse an explicit region pose in world, entity-root, or named-link coordinates."""
    reference = data["frame"]
    entity_id = None if reference == "world" else reference["entity"]
    link_id = None if reference == "world" else reference.get("link")
    frame = WorkspaceFrame(
        entity_id, link_id=link_id,
        local_pose=(tuple(data["position_m"]), tuple(data["quaternion_wxyz"])),
    )
    return WorkspaceRegion(data["id"], frame, tuple(data["size_m"]), frozenset(data.get("allows", ())))


def _box_body(
    data: Mapping[str, Any], entity_id: str, source: Path | None,
) -> WorkspaceBody:
    """Resolve one box document entity into a neutral rigid workspace body."""
    size_m = tuple(data["size_m"])
    pose = _pose(data.get("pose", {}))
    appearance = data.get("appearance", {})
    color = tuple(appearance.get("color_rgba", (0.72, 0.74, 0.78, 1.0)))
    texture_path, texture_repeat = _appearance_texture(appearance, source)
    is_static = data.get("static", True)
    half_extents = tuple(value * 0.5 for value in size_m)
    return WorkspaceBody(
        entity_id,
        pose=pose,
        is_static=is_static,
        inertial=None if is_static else _box_inertial(size_m),
        visuals=(GeometrySpec(
            f"{entity_id}/visual", "box", half_extents, rgba=color,
            texture_path=texture_path, texture_repeat=texture_repeat,
            material=MaterialSpec(**appearance["material"]) if "material" in appearance else None,
        ),),
        collisions=(GeometrySpec(f"{entity_id}/collision", "box", half_extents),),
    )


def _sphere_body(
    data: Mapping[str, Any], entity_id: str, source: Path | None,
) -> WorkspaceBody:
    """Resolve one sphere document entity into a neutral rigid workspace body."""
    radius_m = float(data["radius_m"])
    pose = _pose(data.get("pose", {}))
    appearance = data.get("appearance", {})
    color = tuple(appearance.get("color_rgba", (0.72, 0.74, 0.78, 1.0)))
    texture_path, texture_repeat = _appearance_texture(appearance, source)
    is_static = data.get("static", True)
    return WorkspaceBody(
        entity_id,
        pose=pose,
        is_static=is_static,
        inertial=None if is_static else _sphere_inertial(radius_m),
        visuals=(GeometrySpec(
            f"{entity_id}/visual", "sphere", (radius_m,), rgba=color,
            texture_path=texture_path, texture_repeat=texture_repeat,
            material=MaterialSpec(**appearance["material"]) if "material" in appearance else None,
        ),),
        collisions=(GeometrySpec(f"{entity_id}/collision", "sphere", (radius_m,)),),
    )


def _workspace_object(
    data: Mapping[str, Any], entity_id: str, source: Path | None,
) -> WorkspaceObject | WorkspaceBody:
    """Resolve one movable normalized object or primitive declaration."""
    if "box" in data:
        box = {**data["box"], "id": entity_id, "pose": data.get("pose", {}), "static": False}
        return _box_body(box, entity_id, source)
    if "sphere" in data:
        sphere = {**data["sphere"], "id": entity_id, "pose": data.get("pose", {}), "static": False}
        return _sphere_body(sphere, entity_id, source)
    path = Path(data["asset"]["path"])
    if not path.is_absolute() and source is not None:
        path = (source.parent / path).resolve()
    return WorkspaceObject(
        entity_id,
        NormalizedObjectAsset(path, scale=float(data.get("scale", 1.0))),
        root_pose=_pose(data.get("pose", {})),
        initial_joint_positions={
            str(joint_id): float(value)
            for joint_id, value in data.get("initial_joints_rad", {}).items()
        },
    )


def _fixture_asset(
    data: Mapping[str, Any], entity_id: str, source: Path | None,
) -> WorkspaceArticulation:
    """Resolve one fixed normalized fixture asset and its initial joint positions."""
    path = Path(data["asset"]["path"])
    if not path.is_absolute() and source is not None:
        path = (source.parent / path).resolve()
    return WorkspaceArticulation(
        entity_id, NormalizedObjectAsset(path, scale=float(data.get("scale", 1.0))),
        root_pose=_pose(data.get("pose", {})), fixed_root=True,
        initial_joint_positions={
            str(joint_id): float(value)
            for joint_id, value in data.get("initial_joints_rad", {}).items()
        },
    )


def _workspace_rendering(data: Mapping[str, Any]) -> WorkspaceRendering:
    """Resolve document lighting and cameras into workspace rendering records."""
    lighting = data.get("lighting", {})
    lights = (
        *(
            WorkspaceLight(
                f"directional/{index}",
                "directional",
                tuple(raw["color"]),
                local_pose=(
                    (0.0, 0.0, 0.0),
                    quat_from_two_vectors(
                        (1.0, 0.0, 0.0),
                        tuple(raw["direction"]),
                    ),
                ),
                shadow=raw.get("shadow", True),
            )
            for index, raw in enumerate(lighting.get("directional", []))
        ),
        *(
            WorkspaceLight(
                f"point/{index}",
                "point",
                tuple(raw["color"]),
                local_pose=(
                    tuple(raw["position_m"]),
                    (1.0, 0.0, 0.0, 0.0),
                ),
                shadow=raw.get("shadow", True),
            )
            for index, raw in enumerate(lighting.get("points", []))
        ),
    )
    cameras = tuple(
        _workspace_camera(raw)
        for raw in data.get("cameras", [])
    )
    return WorkspaceRendering(
        ambient=tuple(lighting.get("ambient", (0.25, 0.25, 0.25))),
        cameras=cameras,
        lights=lights,
        main_camera_id=data.get("main_camera_id"),
    )


def _workspace_camera(data: Mapping[str, Any]) -> WorkspaceCamera:
    """Resolve one look-at camera declaration into its engine-neutral record."""
    position = tuple(data["position_m"])
    look_at = tuple(data["look_at_m"])
    return WorkspaceCamera(
        data["id"],
        pose_from_look_at(position, look_at, tuple(data.get("up", (0.0, 0.0, 1.0)))),
        float(data["vertical_fov_rad"]),
        tuple(data["resolution"]),
        float(data["near_m"]),
        float(data["far_m"]),
        bool(data.get("depth", True)),
    )


def _box_inertial(size_m: Vec3) -> InertialSpec:
    """Create the default uniform-density inertial model for a dynamic box."""
    x, y, z = size_m
    mass = max(1.0e-3, x * y * z * 500.0)
    return InertialSpec(
        mass,
        (0.0, 0.0, 0.0),
        (
            mass * (y * y + z * z) / 12.0, 0.0, 0.0,
            mass * (x * x + z * z) / 12.0, 0.0,
            mass * (x * x + y * y) / 12.0,
        ),
    )


def _sphere_inertial(radius_m: float) -> InertialSpec:
    """Create the default uniform-density inertial model for a dynamic sphere."""
    mass = max(1.0e-3, 4.0 * math.pi * radius_m ** 3 * 500.0 / 3.0)
    inertia = 2.0 * mass * radius_m ** 2 / 5.0
    return InertialSpec(mass, (0.0, 0.0, 0.0), (inertia, 0.0, 0.0, inertia, 0.0, inertia))


# === Parsing Helpers ===


def _pose(data: Mapping[str, Any]) -> Transform:
    """Parse a position and WXYZ quaternion, defaulting omitted orientation to identity."""
    if any(key in data for key in ("quaternion", "euler_xyz_rad", "axis_angle")):
        raise ValueError("YAML pose orientations must use quaternion_wxyz in WXYZ order")
    quaternion = data.get("quaternion_wxyz", (1.0, 0.0, 0.0, 0.0))
    return (
        tuple(data.get("position_m", (0.0, 0.0, 0.0))),
        tuple(quaternion),
    )


def _appearance_texture(
    appearance: Mapping[str, Any], source: Path | None,
) -> tuple[Path | None, tuple[float, float]]:
    """Resolve an optional visual texture path relative to its workspace document."""
    texture = appearance.get("texture")
    if texture is None:
        return None, (1.0, 1.0)
    path = Path(texture["path"])
    if not path.is_absolute() and source is not None:
        path = (source.parent / path).resolve()
    repeat = tuple(float(value) for value in texture.get("repeat", (1.0, 1.0)))
    if any(value <= 0.0 for value in repeat):
        raise ValueError("Workspace texture repeat values must be positive")
    return path, repeat


# === Validation Helpers ===


def _frozen_mapping(values: Mapping[str, object]) -> Mapping[str, object]:
    """Return an immutable copy of a named mapping used by a frozen model."""
    return MappingProxyType(dict(values))


def _require_identifier(value: str, label: str) -> None:
    """Reject empty identifiers that cannot become stable backend names."""
    if not value:
        raise ValueError(f"{label} ID must not be empty")


def _require_unique_ids(items: tuple[object, ...], label: str) -> None:
    """Require presentation items to expose non-repeating string IDs."""
    ids = [str(getattr(item, "id")) for item in items]
    if len(ids) != len(set(ids)):
        raise ValueError(f"{label} IDs must be unique")


__all__ = [
    "ArticulatedAsset",
    "ArticulatedJoint",
    "ArticulatedLink",
    "ArticulationSource",
    "InfiniteGround",
    "NormalizedObjectAsset",
    "UrdfAsset",
    "Workspace",
    "WorkspaceArticulation",
    "WorkspaceBody",
    "WorkspaceCamera",
    "WorkspaceFrame",
    "WorkspaceLight",
    "WorkspaceLayout",
    "WorkspaceMount",
    "WorkspaceObject",
    "WorkspaceRegion",
    "WorkspaceRendering",
]
