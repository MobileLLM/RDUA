"""CPU-capable SAPIEN 3 runtime."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path
import re
import tempfile
from xml.etree import ElementTree
from time import perf_counter
from typing import Any, Mapping

import numpy as np

from ...core.spatial import (
    compose_transform,
    principal_inertia_frame,
    quat_from_two_vectors,
    quat_mul,
    rotate_vec,
)
from ...core import CompositeRobot
from ...core.robot import GeometrySpec, InertialSpec, MaterialSpec, MeshAsset
from ...core.workspace import ArticulatedAsset, InfiniteGround, NormalizedObjectAsset, UrdfAsset, WorkspaceBody, WorkspaceFrame, WorkspaceObject
from ..base import (
    ArticulationJointState,
    BaseRuntime,
    BodyState,
    CameraFrame,
    ContactState,
    JointState,
    PoseState,
    RenderingUnavailableError,
    RobotDescriptionArtifact,
    SceneDescriptionArtifact,
    SimulationConfig,
)
from ..base.naming import (
    workspace_articulation,
    workspace_body,
    workspace_object,
    scene_camera,
    workspace_light,
)
from .viewer import SapienViewer


SAPIEN_RENDER_MAX_MATERIALS = 512
"""Reserve sufficient SAPIEN material descriptors for textured workspaces."""

SAPIEN_RENDER_MAX_TEXTURES = 2048
"""Reserve sufficient SAPIEN texture descriptors for textured workspaces."""

_sapien_renderer_configured = False


class SapienRuntime(BaseRuntime):
    def __init__(
        self,
        robot: CompositeRobot,
        artifact: RobotDescriptionArtifact | SceneDescriptionArtifact,
        config: SimulationConfig,
    ):
        """Record engine-neutral inputs and build the native SAPIEN runtime."""
        super().__init__(config.timestep)
        self.scene_artifact = (
            artifact if isinstance(artifact, SceneDescriptionArtifact) else None
        )
        self.artifacts = artifact.robot if self.scene_artifact is not None else artifact
        self.robot = robot
        self.config = config

        self._temporary_package: tempfile.TemporaryDirectory[str] | None = None
        self._urdf_path: Path | None = None
        self._workspace_mesh_paths: dict[tuple[str, str], Path] = {}
        self._textured_box_mesh_paths: dict[
            tuple[tuple[float, float, float], tuple[float, float]], Path,
        ] = {}
        self._workspace_texture_paths: dict[Path, Path] = {}
        self._workspace_urdf_paths: dict[str, Path] = {}
        self._normalized_object_urdf_paths: dict[str, Path] = {}
        self._workspace_materials: dict[
            tuple[Path | None, tuple[float, float], tuple[float, ...], MaterialSpec | None], Any,
        ] = {}

        self._viewer_controller = SapienViewer(enabled=not self.config.headless)
        self._graphics = False
        self.scene: Any | None = None
        self.ground: Any | None = None
        self.articulation = None
        self.lights: list[Any] = []
        self.workspace_bodies: dict[str, Any] = {}
        self.workspace_articulations: dict[str, Any] = {}
        self.workspace_objects: dict[str, tuple[Any, ...]] = {}
        self.workspace_links: dict[tuple[str, str], Any] = {}
        self._attachment_drives: list[Any] = []
        self.workspace_joint_indices: dict[tuple[str, str], int] = {}
        self._cameras: dict[str, Any] = {}
        self.workspace_lights: dict[str, Any] = {}
        self._initial_body_poses: dict[str, Any] = {}
        self._initial_object_poses: dict[str, tuple[Any, ...]] = {}
        self._initial_articulation_poses: dict[str, Any] = {}
        self._initial_articulation_qpos: dict[str, np.ndarray] = {}
        self._dynamic_body_components: dict[str, Any] = {}
        self._parented_lights: dict[str, tuple[Any, WorkspaceFrame, Any]] = {}

        self._last_targets: dict[str, float] = {}
        self._last_torques: dict[str, float] = {}
        self._control_mode: dict[str, str] = {}
        self._build_profile_s: dict[str, float] = {}
        self._next_interactive_render_time: float | None = None

        self._build()

    @property
    def build_profile_s(self) -> Mapping[str, float]:
        """Return elapsed time for the native SAPIEN runtime construction stages."""
        return dict(self._build_profile_s)

    def _record_build_duration(self, stage: str, start: float) -> None:
        """Record the elapsed duration of one native runtime build stage."""
        self._build_profile_s[stage] = perf_counter() - start

    def _build(self) -> None:
        """Allocate physics, workspace, robot, and optional rendering."""
        try:
            import sapien
        except ImportError as exc:
            raise RuntimeError("SAPIEN backend requires sapien>=3,<4") from exc

        self._graphics = (
            not self.config.headless
            if self.config.graphics is None
            else bool(self.config.graphics)
        )
        if not self.config.headless and not self._graphics:
            raise ValueError("SAPIEN viewer requires graphics=True")

        start = perf_counter()
        self._materialize_urdf_package()
        self._record_build_duration("package_materialization", start)
        start = perf_counter()
        physics = self._create_physics_system(sapien)
        physics.config.gravity = self.config.gravity
        systems: list[Any] = [physics]
        if self._graphics:
            try:
                self._configure_renderer_capacity(sapien)
                systems.append(sapien.render.RenderSystem(
                    device=None if self.config.simulation_device == "cpu" else self.config.simulation_device,
                ))
            except Exception as exc:
                self.close()
                raise RuntimeError(
                    "SAPIEN could not create a render system; a working Vulkan "
                    "graphics device is required"
                ) from exc
        self._record_build_duration("physics_and_render_system", start)

        try:
            start = perf_counter()
            self.scene = sapien.Scene(systems)
            self.scene.set_timestep(self._timestep)
            if self.scene_artifact is None:
                self._create_ground(sapien)
                self._configure_default_lights(sapien)
            else:
                self._build_workspace(sapien)
            self._record_build_duration("scene_and_workspace", start)

            start = perf_counter()
            self.articulation = self._load_robot()
            self._build_attachments(sapien)
            self._record_build_duration("robot_urdf_loading", start)
            start = perf_counter()
            if self._graphics:
                self._build_robot_cameras(sapien)
            self._index_joints_and_actuators()
            self._capture_workspace_reset_state()
            self._update_parented_lights()
            main_camera = (
                None
                if self.scene_artifact is None
                else self.scene_artifact.workspace.rendering.main_camera
            )
            self._viewer_controller.launch(self.scene, main_camera)
            self._record_build_duration("runtime_indexing", start)
        except Exception:
            self.close()
            raise

    def _create_physics_system(self, sapien: Any) -> Any:
        """Construct CPU physics; CUDA runtimes override this factory."""
        return sapien.physx.PhysxCpuSystem()

    @staticmethod
    def _configure_renderer_capacity(sapien: Any) -> None:
        """Configure global descriptor capacity before creating a render system."""
        global _sapien_renderer_configured
        if _sapien_renderer_configured:
            return
        sapien.render.set_global_config(
            max_num_materials=SAPIEN_RENDER_MAX_MATERIALS,
            max_num_textures=SAPIEN_RENDER_MAX_TEXTURES,
        )
        _sapien_renderer_configured = True

    def _materialize_urdf_package(self) -> None:
        """Write robot URDF, assets, and workspace meshes to temporary files."""
        self._temporary_package = tempfile.TemporaryDirectory(prefix="armbot-sapien-")
        package_directory = Path(self._temporary_package.name)
        self._urdf_path = package_directory / "robot.urdf"
        self._urdf_path.write_text(self.artifacts.xml, encoding="utf-8")
        for relative_path, content in sorted(self.artifacts.assets.items()):
            target = package_directory / relative_path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(content)
        if not self._graphics:
            physics_xml = re.sub(
                r"\s*<visual\b[^>]*>.*?</visual>",
                "",
                self.artifacts.xml,
                flags=re.DOTALL,
            )
            self._urdf_path.write_text(physics_xml, encoding="utf-8")

        if self.scene_artifact is None:
            return
        mesh_directory = package_directory / "workspace_meshes"
        for articulation_id, articulation in self.scene_artifact.workspace.articulations.items():
            source = articulation.source
            if not isinstance(source, ArticulatedAsset):
                continue
            for mesh_name, mesh in source.meshes.items():
                path = mesh_directory / articulation_id / f"{mesh_name}.obj"
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(_mesh_to_obj(mesh), encoding="utf-8")
                self._workspace_mesh_paths[(articulation_id, mesh_name)] = path
        for articulation_id, item in self.scene_artifact.workspace.articulations.items():
            source = item.source
            if isinstance(source, UrdfAsset):
                self._workspace_urdf_paths[articulation_id] = (
                    self._materialize_workspace_urdf(
                        package_directory,
                        f"articulations/{articulation_id}",
                        source.path,
                    )
                )
        for object_id, item in self.scene_artifact.workspace.all_objects.items():
            if not isinstance(item, WorkspaceObject):
                continue
            self._normalized_object_urdf_paths[object_id] = (
                self._materialize_workspace_urdf(
                    package_directory,
                    f"objects/{object_id}",
                    item.source.sapien_path,
                )
            )
        for articulation_id, item in self.scene_artifact.workspace.fixture_articulations.items():
            if isinstance(item.source, NormalizedObjectAsset):
                self._normalized_object_urdf_paths[articulation_id] = (
                    self._materialize_workspace_urdf(
                        package_directory, f"fixtures/{articulation_id}", item.source.sapien_path,
                    )
                )

    def _materialize_workspace_urdf(
        self, package_directory: Path, relative_stem: str, source_path: Path,
    ) -> Path:
        """Write one workspace URDF with its mesh and texture paths made absolute."""
        source_root = source_path.parent
        urdf_xml = source_path.read_text(encoding="utf-8")

        def resolve_path(match: re.Match[str]) -> str:
            """Resolve one relative URDF resource path against its source file."""
            resource_path = match.group(2)
            if resource_path.startswith(("/", "package://")):
                return match.group(1) + resource_path + match.group(3)
            return (
                match.group(1)
                + str((source_root / resource_path).resolve())
                + match.group(3)
            )

        urdf_xml = re.sub(
            r'(<(?:mesh|texture)\b[^>]*\bfilename=")(.*?)(")',
            resolve_path,
            urdf_xml,
        )
        if not self._graphics:
            urdf_xml = re.sub(
                r"\s*<visual\b[^>]*>.*?</visual>", "", urdf_xml,
                flags=re.DOTALL,
            )
        target_path = package_directory / f"{relative_stem}.urdf"
        target_path.parent.mkdir(parents=True, exist_ok=True)
        target_path.write_text(urdf_xml, encoding="utf-8")
        return target_path

    def _load_robot(self):
        """Load the robot URDF and apply its prepared task-scene root pose."""
        if self.scene is None or self._urdf_path is None:
            raise RuntimeError("SAPIEN scene and robot URDF must exist before loading")
        try:
            import sapien
        except ImportError as exc:
            raise RuntimeError("SAPIEN backend requires sapien>=3,<4") from exc
        loader = self.scene.create_urdf_loader()
        loader.fix_root_link = bool(
            self.scene_artifact is not None
            and self.scene_artifact.fixed_robot_root
        )
        try:
            articulation = loader.load(str(self._urdf_path))
        except Exception as exc:
            if self._graphics:
                raise RuntimeError(
                    "SAPIEN could not load visual assets; verify the Vulkan renderer "
                    "and generated URDF"
                ) from exc
            raise
        if articulation is None:
            raise RuntimeError("SAPIEN failed to load generated robot URDF")
        if self.scene_artifact is not None:
            articulation.set_root_pose(
                _sapien_pose(sapien, self.scene_artifact.robot_root_pose)
            )
        return articulation

    def _build_workspace(self, sapien: Any) -> None:
        workspace = self.scene_artifact.workspace
        self._load_layout(sapien)
        self._load_fixtures(sapien)
        self._load_objects(sapien)
        self._build_fixture_parents(sapien)
        if self._graphics:
            self._build_workspace_rendering(sapien)

    def _build_fixture_parents(self, sapien: Any) -> None:
        """Rigidly constrain dynamic fixture roots to their declared parent links."""
        workspace = self.scene_artifact.workspace
        for fixture_id, frame in workspace.fixture_parents.items():
            parent = self._frame_entity(frame)
            child = self._frame_entity(WorkspaceFrame(fixture_id))
            for entity_id in (fixture_id, frame.entity_id):
                articulation = self.workspace_articulations.get(entity_id)
                if articulation is not None:
                    articulation.set_solver_position_iterations(64)
                    articulation.set_solver_velocity_iterations(16)
            self._create_rigid_drive(sapien, parent, child, frame.local_pose)

    def _create_rigid_drive(self, sapien: Any, parent: Any, child: Any, relative_pose: Any) -> None:
        """Lock a child root to a parent frame using the shared rigid-drive settings."""
        drive = self.scene.create_drive(parent, _sapien_pose(sapien, relative_pose), child, sapien.Pose())
        drive.set_limit_x(0, 0)
        drive.set_limit_y(0, 0)
        drive.set_limit_z(0, 0)
        # PhysX requires strictly ordered angular limits; a tiny interval acts as a rigid weld.
        drive.set_limit_twist(-1e-5, 1e-5)
        drive.set_limit_pyramid(-1e-5, 1e-5, -1e-5, 1e-5)
        drive.set_drive_target(sapien.Pose())
        drive.set_drive_property_swing(1e8, 1e3)
        drive.set_drive_property_twist(1e8, 1e3)
        self._attachment_drives.append(drive)

    def _build_attachments(self, sapien: Any) -> None:
        """Lock secondary robot links to their authored workspace attachment frames."""
        if self.scene_artifact is None:
            return
        if self.scene_artifact.attachments:
            self.articulation.set_solver_position_iterations(64)
            self.articulation.set_solver_velocity_iterations(16)
        links = {link.name: link for link in self.articulation.get_links()}
        for attachment in self.scene_artifact.attachments:
            parent = self._frame_entity(attachment.workspace_frame)
            articulation = self.workspace_articulations.get(attachment.workspace_frame.entity_id)
            if articulation is not None:
                articulation.set_solver_position_iterations(64)
                articulation.set_solver_velocity_iterations(16)
            child = links[attachment.robot_link_id]
            self._create_rigid_drive(sapien, parent, child, attachment.robot_in_workspace)
        if self.scene_artifact.attachments or self.scene_artifact.workspace.fixture_parents:
            self._exclude_attachment_contacts(sapien, links)

    def _exclude_attachment_contacts(self, sapien: Any, links: dict[str, Any]) -> None:
        """Apply declared self-collision exclusions and rigid attachment contact exclusions."""
        entities = {('robot', key): link.entity for key, link in links.items()}
        pairs = {frozenset(('robot', key) for key in pair) for pair in self.robot.excluded_collision_pairs}
        # Match MuJoCo's parent-body filtering after fixed links are fused into rigid clusters.
        clusters = {link.id: {link.id} for link in self.robot.links}
        for joint in self.robot.joints:
            if joint.type == 'fixed':
                merged = clusters[joint.parent_link] | clusters[joint.child_link]
                for key in merged:
                    clusters[key] = merged
        for joint in self.robot.joints:
            neighbors = clusters[joint.parent_link] | clusters[joint.child_link]
            pairs.update(frozenset((('robot', first), ('robot', second)))
                         for first in neighbors for second in neighbors if first != second)
        for attachment in self.scene_artifact.attachments:
            frame = attachment.workspace_frame
            key = ('workspace', frame.entity_id, frame.link_id)
            entities[key] = self._frame_entity(frame)
            pairs.add(frozenset((('robot', attachment.robot_link_id), key)))
        for fixture_id, frame in self.scene_artifact.workspace.fixture_parents.items():
            parent_key = ('workspace', frame.entity_id, frame.link_id)
            child_key = ('workspace', fixture_id, None)
            entities[parent_key] = self._frame_entity(frame)
            entities[child_key] = self._frame_entity(WorkspaceFrame(fixture_id))
            pairs.add(frozenset((parent_key, child_key)))
        # Root aliases may refer to the same native entity; assign each shape one combined mask.
        canonical = {key: id(entity) for key, entity in entities.items()}
        entities = {id(entity): entity for entity in entities.values()}
        pairs = {frozenset(canonical[key] for key in pair) for pair in pairs}
        pairs = {pair for pair in pairs if len(pair) == 2}
        remaining = set(pairs)
        masks = {key: 0 for key in entities}
        bit = 0
        # A shared ignore bit represents a clique, avoiding accidental exclusions.
        while remaining:
            clique = set(min(remaining, key=lambda pair: repr(sorted(pair))))
            for key in sorted(entities, key=repr):
                if key not in clique and all(frozenset((key, member)) in pairs for member in clique):
                    clique.add(key)
            if bit >= 32:
                raise ValueError('SAPIEN attachment collision exclusions exceed 32 independent groups')
            for key in clique:
                masks[key] |= 1 << bit
            remaining = {pair for pair in remaining if not pair.issubset(clique)}
            bit += 1
        for key, entity in entities.items():
            component = next(item for item in entity.components if isinstance(item, sapien.physx.PhysxRigidBaseComponent))
            for shape in component.get_collision_shapes():
                groups = list(shape.get_collision_groups())
                groups[2] = masks[key]
                groups[3] = (groups[3] & 0xffff0000) | 65534
                shape.set_collision_groups(groups)

    def _load_layout(self, sapien: Any) -> None:
        """Create only the explicit layout ground, walls, and roof bodies."""
        workspace = self.scene_artifact.workspace
        if isinstance(workspace.layout.ground, InfiniteGround):
            self._create_ground(sapien, workspace.layout.ground.elevation_m)
        for body_id, body in workspace.layout.finite_bodies.items():
            self._build_workspace_body(sapien, body_id, body)

    def _load_fixtures(self, sapien: Any) -> None:
        """Create fixed primitive fixtures and fixed/articulated fixture assets."""
        workspace = self.scene_artifact.workspace
        for body_id, body in workspace.fixtures.items():
            self._build_workspace_body(sapien, body_id, body)
        for articulation_id, item in workspace.fixture_articulations.items():
            if articulation_id in workspace.fixture_parents:
                item = replace(item, fixed_root=False)
            if isinstance(item.source, ArticulatedAsset):
                native = self._build_articulated_asset(sapien, articulation_id, item)
            elif isinstance(item.source, NormalizedObjectAsset):
                native = self._load_normalized_object(sapien, articulation_id, item)
            else:
                native = self._load_workspace_urdf(sapien, articulation_id, item)
            if isinstance(native, tuple):
                self.workspace_objects[articulation_id] = native
            else:
                self.workspace_articulations[articulation_id] = native
                self._index_workspace_articulation(articulation_id, item, native)
                self._apply_workspace_joint_positions(articulation_id, item, native)

    def _load_objects(self, sapien: Any) -> None:
        """Create persistent workspace and task-scoped movable assets and primitives."""
        workspace = self.scene_artifact.workspace
        for object_id, item in workspace.all_objects.items():
            if isinstance(item, WorkspaceBody):
                self.workspace_objects[object_id] = self._build_task_primitive(
                    sapien, object_id, item,
                )
                continue
            native = self._load_normalized_object(sapien, object_id, item)
            if isinstance(native, tuple):
                self.workspace_objects[object_id] = native
            else:
                self.workspace_articulations[object_id] = native
                self._index_workspace_articulation(object_id, item, native)
                self._apply_workspace_joint_positions(object_id, item, native)

    def _build_task_primitive(
        self, sapien: Any, object_id: str, body: WorkspaceBody,
    ) -> tuple[Any, ...]:
        """Build one dynamic task primitive with the workspace-object name."""
        builder = self.scene.create_actor_builder()
        for geometry in body.collisions:
            self._add_geometry(sapien, builder, geometry, True, None)
        if self._graphics:
            for geometry in body.visuals:
                self._add_geometry(sapien, builder, geometry, False, None)
        assert body.inertial is not None
        self._set_mass_and_inertia(sapien, builder, body.inertial)
        builder.set_initial_pose(_sapien_pose(sapien, body.pose))
        actor = builder.build(name=workspace_object(object_id))
        return (actor,)

    def _build_workspace_body(self, sapien: Any, body_id: str, body) -> None:
        """Build one finite layout or primitive fixture body."""
        builder = self.scene.create_actor_builder()
        for geometry in body.collisions:
            self._add_geometry(sapien, builder, geometry, True, None)
        if self._graphics:
            for geometry in body.visuals:
                self._add_geometry(sapien, builder, geometry, False, None)
        mounted = body_id in self.scene_artifact.workspace.fixture_parents
        if not body.is_static and body.inertial is not None:
            self._set_mass_and_inertia(sapien, builder, body.inertial)
        builder.set_initial_pose(_sapien_pose(sapien, body.pose))
        actor = (
            builder.build_static(name=workspace_body(body_id))
            if body.is_static and not mounted
            else builder.build(name=workspace_body(body_id))
        )
        self.workspace_bodies[body_id] = actor
        if not body.is_static or mounted:
            component = actor.find_component_by_type(
                sapien.physx.PhysxRigidDynamicComponent
            )
            if component is not None:
                self._dynamic_body_components[body_id] = component


    def _build_articulated_asset(self, sapien: Any, articulation_id: str, item):
        source = item.source
        assert isinstance(source, ArticulatedAsset)
        builder = self.scene.create_articulation_builder()
        builder.set_initial_pose(_sapien_pose(sapien, item.root_pose))
        children: dict[str, list] = {}
        joints_by_child = {}
        for joint in source.joints:
            children.setdefault(joint.parent_link_id, []).append(joint.child_link_id)
            joints_by_child[joint.child_link_id] = joint

        link_builders: dict[str, Any] = {}
        pending = [source.root_link_id]
        while pending:
            link_id = pending.pop(0)
            joint = joints_by_child.get(link_id)
            parent = None if joint is None else link_builders[joint.parent_link_id]
            link_builder = builder.create_link_builder(parent)
            link_builders[link_id] = link_builder
            link_builder.set_name(workspace_articulation(articulation_id, link_id))
            if joint is not None:
                link_builder.set_joint_name(
                    workspace_articulation(articulation_id, joint.id)
                )
                pose_in_parent = _joint_parent_pose(sapien, joint.origin, joint.axis)
                limits = joint.limits or (
                    (-math.pi, math.pi)
                    if joint.type == "revolute"
                    else (-1.0e6, 1.0e6)
                )
                link_builder.set_joint_properties(
                    joint.type,
                    limits if joint.type != "fixed" else (),
                    pose_in_parent,
                    sapien.Pose(),
                    damping=joint.damping,
                )
            link = source.links[link_id]
            self._set_mass_and_inertia(sapien, link_builder, link.inertial)
            for geometry in link.collisions:
                self._add_geometry(
                    sapien, link_builder, geometry, True, articulation_id
                )
            if self._graphics:
                for geometry in link.visuals:
                    self._add_geometry(
                        sapien, link_builder, geometry, False, articulation_id
                    )
            pending.extend(children.get(link_id, ()))

        articulation = builder.build(fix_root_link=item.fixed_root)
        articulation.set_name(f"workspace/articulation/{articulation_id}")
        return articulation

    def _load_workspace_urdf(self, sapien: Any, articulation_id: str, item):
        """Load one declared workspace articulation from its authored URDF."""
        source = item.source
        assert isinstance(source, UrdfAsset)
        native = self._load_urdf(
            sapien,
            self._workspace_urdf_paths[articulation_id],
            scale=source.scale,
            fixed_root=item.fixed_root,
            root_pose=item.root_pose,
            name=f"workspace/articulation/{articulation_id}",
            package_dir=source.package_dir,
        )
        if isinstance(native, tuple):
            raise RuntimeError(
                f"Workspace articulation '{articulation_id}' URDF has no joints"
            )
        return native

    def _load_normalized_object(self, sapien: Any, object_id: str, item):
        """Load a normalized object as its authored rigid body or articulation."""
        return self._load_urdf(
            sapien,
            self._normalized_object_urdf_paths[object_id],
            scale=item.source.scale,
            fixed_root=item.fixed_root,
            root_pose=item.root_pose,
            name=f"workspace/object/{object_id}",
        )

    def _load_urdf(
        self, sapien: Any, urdf_path: Path, *, scale: float, fixed_root: bool,
        root_pose, name: str, package_dir: Path | None = None,
    ) -> Any | tuple[Any, ...]:
        """Load one URDF as either a native articulation or rigid actor group."""
        loader = self.scene.create_urdf_loader()
        loader.fix_root_link = fixed_root
        loader.scale = scale
        try:
            articulation = loader.load(
                str(urdf_path),
                package_dir=None if package_dir is None else str(package_dir),
            )
        except Exception as exc:
            if "multiple objects" not in str(exc):
                raise RuntimeError(f"SAPIEN could not load URDF '{urdf_path}'") from exc
        else:
            if articulation is None:
                raise RuntimeError(f"SAPIEN returned no articulation for '{urdf_path}'")
            articulation.set_name(name)
            articulation.set_root_pose(_sapien_pose(sapien, root_pose))
            return articulation

        _, actors = loader.load_multiple(
            str(urdf_path),
            package_dir=None if package_dir is None else str(package_dir),
        )
        if not actors:
            raise RuntimeError(f"SAPIEN returned no rigid actors for '{urdf_path}'")
        native_actors = tuple(actors)
        for index, actor in enumerate(native_actors):
            actor.set_name(f"{name}/{index}")
            local_pose = (tuple(actor.pose.p), tuple(actor.pose.q))
            actor.set_pose(_sapien_pose(
                sapien, compose_transform(*root_pose, *local_pose),
            ))
            if fixed_root:
                component = actor.find_component_by_type(
                    sapien.physx.PhysxRigidDynamicComponent
                )
                if component is not None:
                    component.set_kinematic(True)
        return native_actors

    def _index_workspace_articulation(self, articulation_id, item, articulation) -> None:
        """Index authored links and joints and retain normalized joint friction."""
        source = item.source
        dynamics = {}
        if isinstance(source, NormalizedObjectAsset):
            dynamics = {joint.get("name"): joint.find("dynamics")
                        for joint in ElementTree.parse(source.sapien_path).findall("joint")}
        links = {link.name: link for link in articulation.get_links()}
        if isinstance(source, ArticulatedAsset):
            for link_id in source.links:
                native_name = workspace_articulation(articulation_id, link_id)
                try:
                    self.workspace_links[(articulation_id, link_id)] = links[native_name]
                except KeyError:
                    raise RuntimeError(
                        f"Workspace articulation '{articulation_id}' link "
                        f"'{link_id}' was not built"
                    ) from None
        else:
            for link in articulation.get_links():
                self.workspace_links[(articulation_id, link.name)] = link
        for index, joint in enumerate(articulation.get_active_joints()):
            joint_id = joint.name
            authored = dynamics.get(joint_id)
            if authored is not None and authored.get("friction") is not None:
                joint.set_friction(float(authored.get("friction")))
            prefix = f"workspace/articulation/{articulation_id}/"
            if joint_id.startswith(prefix):
                joint_id = joint_id[len(prefix):]
            self.workspace_joint_indices[(articulation_id, joint_id)] = index

    def _apply_workspace_joint_positions(self, articulation_id, item, articulation) -> None:
        active = {
            joint.name: index
            for index, joint in enumerate(articulation.get_active_joints())
        }
        qpos = articulation.get_qpos()
        for joint_id, position in item.initial_joint_positions.items():
            native_name = (
                workspace_articulation(articulation_id, joint_id)
                if isinstance(item.source, ArticulatedAsset)
                else joint_id
            )
            try:
                index = active[native_name]
            except KeyError:
                raise ValueError(
                    f"Workspace articulation '{articulation_id}' has unknown "
                    f"initial joint '{joint_id}'"
                ) from None
            qpos[index] = float(position)
        articulation.set_qpos(qpos)
        articulation.set_qvel(np.zeros_like(qpos))

    def _add_geometry(
        self,
        sapien: Any,
        builder: Any,
        geometry: GeometrySpec,
        collision: bool,
        articulation_id: str | None,
    ) -> None:
        pose = _sapien_pose(sapien, geometry.transform)
        method_suffix = "collision" if collision else "visual"
        kwargs: dict[str, Any] = {"pose": pose}
        if not collision:
            kwargs["material"] = self._workspace_material(sapien, geometry)
            kwargs["name"] = geometry.id
        if geometry.shape == "box":
            if not collision and geometry.texture_path is not None:
                getattr(builder, "add_visual_from_file")(
                    str(self._textured_box_mesh_path(geometry)), **kwargs,
                )
            else:
                kwargs["half_size"] = geometry.size
                getattr(builder, f"add_box_{method_suffix}")(**kwargs)
        elif geometry.shape == "sphere":
            kwargs["radius"] = geometry.size[0]
            getattr(builder, f"add_sphere_{method_suffix}")(**kwargs)
        elif geometry.shape == "cylinder":
            kwargs["radius"] = geometry.size[0]
            kwargs["half_length"] = geometry.size[1]
            getattr(builder, f"add_cylinder_{method_suffix}")(**kwargs)
        else:
            if articulation_id is None:
                raise ValueError(
                    f"Workspace geometry '{geometry.id}' mesh materialization path "
                    "is not supported for standalone bodies"
                )
            path = self._workspace_mesh_paths[(articulation_id, str(geometry.mesh))]
            getattr(
                builder,
                "add_convex_collision_from_file"
                if collision
                else "add_visual_from_file",
            )(str(path), **kwargs)

    def _workspace_material(self, sapien: Any, geometry: GeometrySpec) -> Any:
        """Return the cached SAPIEN material for one workspace visual geometry."""
        texture_path = geometry.texture_path
        surface = geometry.material
        key = (texture_path, geometry.texture_repeat, tuple(geometry.rgba), surface)
        material = self._workspace_materials.get(key)
        if material is not None:
            return material
        if texture_path is None and surface is None:
            return tuple(geometry.rgba)
        material = sapien.render.RenderMaterial(base_color=list(geometry.rgba))
        if texture_path is not None:
            texture = sapien.render.RenderTexture2D(
                str(self._sapien_texture_path(texture_path)), address_mode="repeat", srgb=True,
            )
            material.set_base_color_texture(texture)
        if surface is not None:
            if surface.roughness is not None:
                material.set_roughness(surface.roughness)
            if surface.specular is not None:
                material.set_specular(surface.specular)
        self._workspace_materials[key] = material
        return material

    def _sapien_texture_path(self, texture_path: Path) -> Path:
        """Return an RGB-compatible source path for a SAPIEN base-color texture."""
        cached_path = self._workspace_texture_paths.get(texture_path)
        if cached_path is not None:
            return cached_path
        from PIL import Image

        with Image.open(texture_path) as image:
            if image.mode in {"RGB", "RGBA"}:
                prepared_path = texture_path
            else:
                if self._temporary_package is None:
                    raise RuntimeError("SAPIEN temporary package is not initialized")
                directory = Path(self._temporary_package.name) / "workspace_textures"
                directory.mkdir(parents=True, exist_ok=True)
                prepared_path = directory / f"texture_{len(self._workspace_texture_paths)}.png"
                if image.mode.startswith("I;16"):
                    grayscale = np.asarray(image, dtype=np.uint16)
                    values = (
                        (grayscale.astype(np.uint32) * 255 + 32767) // 65535
                    ).astype(np.uint8)
                    converted = Image.fromarray(
                        np.repeat(values[..., np.newaxis], 3, axis=2), mode="RGB",
                    )
                else:
                    converted = image.convert("RGB")
                converted.save(prepared_path)
        self._workspace_texture_paths[texture_path] = prepared_path
        return prepared_path

    def _textured_box_mesh_path(self, geometry: GeometrySpec) -> Path:
        """Materialize a UV-scaled box mesh for one textured visual geometry."""
        if len(geometry.size) != 3:
            raise ValueError(
                f"Textured SAPIEN box '{geometry.id}' must have three half sizes"
            )
        half_x, half_y, half_z = geometry.size
        half_size = (float(half_x), float(half_y), float(half_z))
        key = (half_size, geometry.texture_repeat)
        path = self._textured_box_mesh_paths.get(key)
        if path is not None:
            return path
        if self._temporary_package is None:
            raise RuntimeError("SAPIEN temporary package is not initialized")
        directory = Path(self._temporary_package.name) / "workspace_textured_boxes"
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"box_{len(self._textured_box_mesh_paths)}.obj"
        path.write_text(
            _textured_box_to_obj(half_size, geometry.texture_repeat), encoding="utf-8",
        )
        self._textured_box_mesh_paths[key] = path
        return path

    def _set_mass_and_inertia(
        self, sapien: Any, builder: Any, inertial: InertialSpec
    ) -> None:
        principal_inertia, quaternion = principal_inertia_frame(
            inertial.inertia_kg_m2
        )
        builder.set_mass_and_inertia(
            inertial.mass_kg,
            sapien.Pose(inertial.center_of_mass_m, quaternion),
            principal_inertia,
        )

    def _build_workspace_rendering(self, sapien: Any) -> None:
        workspace = self.scene_artifact.workspace

        # Increase ambient light for better visibility in SAPIEN
        ambient = list(workspace.rendering.ambient)
        ambient = [c * 1.5 for c in ambient]  # Boost ambient light
        self.scene.set_ambient_light(ambient)

        for camera in workspace.rendering.cameras:
            name = scene_camera(camera.id)
            width, height = camera.resolution
            if camera.parent is None:
                component = self.scene.add_camera(
                    name, width, height, camera.vertical_fov_rad,
                    camera.near_m, camera.far_m,
                )
                component.set_pose(_sapien_pose(sapien, camera.local_pose))
            else:
                entity = self._frame_entity(camera.parent)
                local_pose = compose_transform(
                    *camera.parent.local_pose, *camera.local_pose
                )
                component = self.scene.add_mounted_camera(
                    name, entity, _sapien_pose(sapien, local_pose), width, height,
                    camera.vertical_fov_rad, camera.near_m, camera.far_m,
                )
            self._cameras[camera.id] = component

        for light in workspace.rendering.lights:
            pose = self._resolve_frame_pose(light.parent, light.local_pose)
            position, quaternion = pose

            # Boost light intensity for SAPIEN
            light_color = [c * 1.3 for c in light.color]

            if light.type == "directional":
                direction = rotate_vec(quaternion, (1.0, 0.0, 0.0))
                component = self.scene.add_directional_light(
                    direction, light_color, shadow=light.shadow, position=position
                )
            else:
                component = self.scene.add_point_light(
                    position, light_color, shadow=light.shadow
                )
            self.workspace_lights[light.id] = component
            self.lights.append(component)
            if light.parent is not None:
                self._parented_lights[light.id] = (
                    component, light.parent, light.local_pose
                )

    def _build_robot_cameras(self, sapien: Any) -> None:
        """Create declared cameras rigidly mounted to native robot links."""
        links = {link.name: link.entity for link in self.articulation.get_links()}
        for camera in self.robot.cameras:
            try:
                entity = links[camera.parent_link_id]
            except KeyError:
                raise RuntimeError(
                    f"Robot link for camera '{camera.id}' was not loaded: {camera.parent_link_id}"
                ) from None
            width, height = camera.resolution
            component = self.scene.add_mounted_camera(
                scene_camera(camera.id), entity, _sapien_pose(sapien, camera.local_pose),
                width, height, camera.vertical_fov_rad, camera.near_m, camera.far_m,
            )
            self._cameras[camera.id] = component

    def _frame_entity(self, frame: WorkspaceFrame):
        """Resolve an entity root or named link for native constraints and rendering."""
        if frame.entity_id in self.workspace_bodies:
            return self.workspace_bodies[frame.entity_id]
        if frame.link_id is not None:
            link = self.workspace_links.get((frame.entity_id, frame.link_id))
            if link is not None:
                return link.entity
        articulation = self.workspace_articulations.get(frame.entity_id)
        if frame.link_id is None and articulation is not None:
            return articulation.get_links()[0].entity
        actors = self.workspace_objects.get(frame.entity_id)
        if actors:
            if len(actors) != 1:
                raise ValueError(f"Fixture parent '{frame.entity_id}' requires one rigid root actor")
            return actors[0]
        raise ValueError(f"Unknown workspace frame: {frame.entity_id}:{frame.link_id}")

    def _resolve_frame_pose(self, frame: WorkspaceFrame | None, local_pose):
        if frame is None:
            return local_pose
        entity_pose = self._frame_entity(frame).pose
        parent_pose = (tuple(entity_pose.p), tuple(entity_pose.q))
        return compose_transform(
            *parent_pose,
            *compose_transform(*frame.local_pose, *local_pose),
        )

    def _update_parented_lights(self) -> None:
        if not self._graphics:
            return
        try:
            import sapien
        except ImportError:
            return
        for component, frame, local_pose in self._parented_lights.values():
            component.set_pose(
                _sapien_pose(sapien, self._resolve_frame_pose(frame, local_pose))
            )

    def _capture_workspace_reset_state(self) -> None:
        for body_id, actor in self.workspace_bodies.items():
            self._initial_body_poses[body_id] = actor.pose
        for articulation_id, articulation in self.workspace_articulations.items():
            self._initial_articulation_poses[articulation_id] = articulation.root_pose
            self._initial_articulation_qpos[articulation_id] = np.array(
                articulation.get_qpos(), copy=True
            )
        for object_id, actors in self.workspace_objects.items():
            self._initial_object_poses[object_id] = tuple(actor.pose for actor in actors)

    def _create_ground(self, sapien: Any, elevation_m: float = 0.0) -> None:
        if self.scene is None:
            raise RuntimeError("SAPIEN scene must exist before adding ground")
        ground_material = None
        if self._graphics:
            ground_material = sapien.render.RenderMaterial()
            ground_material.set_base_color((0.88, 0.91, 0.94, 1.0))
            ground_material.set_roughness(0.72)
            ground_material.set_metallic(0.0)
            ground_material.set_specular(0.28)
        self.ground = self.scene.add_ground(
            elevation_m,
            render=self._graphics,
            render_material=ground_material,
            render_half_size=[6.0, 6.0],
        )

    def _index_joints_and_actuators(self) -> None:
        if self.articulation is None:
            raise RuntimeError("SAPIEN articulation must exist before indexing joints")
        self._joint_qpos_addr.clear()
        self._joint_qvel_addr.clear()
        self._actuator_ctrl_addr.clear()
        index_by_name = {
            joint.name: index
            for index, joint in enumerate(self.articulation.get_active_joints())
        }
        for joint_id, joint_name in self.artifacts.joint_name_by_id.items():
            try:
                index = index_by_name[joint_name]
            except KeyError:
                raise RuntimeError(
                    f"Joint not found in articulation: {joint_name}"
                ) from None
            self._joint_qpos_addr[joint_id] = index
        for joint_id, qpos_addr in self._joint_qpos_addr.items():
            self._joint_qvel_addr[joint_id] = qpos_addr
        for joint_id in self.artifacts.actuator_name_by_id:
            self._actuator_ctrl_addr[joint_id] = self._joint_qpos_addr[joint_id]
        self._initialize_control_state(list(self._actuator_ctrl_addr))

    def _configure_default_lights(self, sapien: Any) -> None:
        if self.scene is None:
            raise RuntimeError("SAPIEN scene must exist before configuring lights")
        if self._graphics:
            self.scene.set_ambient_light([0.10, 0.115, 0.14])
            self.lights.append(self.scene.add_directional_light(
                [1.0, 0.65, -1.8], [1.35, 1.16, 0.92], shadow=True,
                shadow_scale=6.0, shadow_near=-4.0, shadow_far=8.0,
                shadow_map_size=4096,
            ))
            self.lights.append(self.scene.add_directional_light(
                [-0.8, -0.4, -1.0], [0.28, 0.38, 0.58], shadow=False,
            ))
            self.lights.append(self.scene.add_point_light(
                [0.3, -1.5, 2.4], [1.15, 0.72, 0.42], shadow=True,
                shadow_near=0.1, shadow_far=7.0, shadow_map_size=2048,
            ))

    def set_joint_pose(self, targets_rad: Mapping[str, float]) -> None:
        qpos = self.articulation.get_qpos()
        for joint_id, value in targets_rad.items():
            qpos_addr = self._joint_qpos_addr.get(joint_id)
            if qpos_addr is None:
                raise KeyError(f"Unknown joint id: {joint_id}")
            qpos[qpos_addr] = float(value)
        self.articulation.set_qpos(qpos)
        self.articulation.set_qvel(qpos * 0)

    def _apply_torque_control(self) -> None:
        qf = self.articulation.get_qf()
        qpos, qvel = self.articulation.get_qpos(), self.articulation.get_qvel()
        for joint_id, ctrl_addr in self._actuator_ctrl_addr.items():
            qf[ctrl_addr] = self._control_torque(
                joint_id,
                float(qpos[self._joint_qpos_addr[joint_id]]),
                float(qvel[self._joint_qvel_addr[joint_id]]),
            )
        self.articulation.set_qf(qf)

    def get_joint_state(self, joint_id: str) -> JointState:
        qpos_addr = self._joint_qpos_addr.get(joint_id)
        qvel_addr = self._joint_qvel_addr.get(joint_id)
        if qpos_addr is None or qvel_addr is None:
            raise KeyError(f"Unknown joint id: {joint_id}")
        qpos, qvel = self.articulation.get_qpos(), self.articulation.get_qvel()
        qf = self.articulation.get_qf()
        return JointState(
            position=float(qpos[qpos_addr]),
            velocity=float(qvel[qvel_addr]),
            effort=float(qf[qvel_addr]),
            coordinate_type=str(self.get_joint_meta(joint_id)["coordinate_type"]),
        )

    def entity_pose(self, entity_id: str, *, link_id: str | None = None) -> PoseState:
        """Return a workspace entity or articulation-link world pose."""
        try:
            if link_id is None:
                entity = self.workspace_bodies.get(entity_id)
                if entity is None:
                    articulation = self.workspace_articulations.get(entity_id)
                    entity = (
                        articulation
                        if articulation is not None
                        else self.workspace_objects[entity_id][0]
                    )
            else:
                link = self.workspace_links.get((entity_id, link_id))
                if link is not None:
                    entity = link.entity
                else:
                    workspace = self.scene_artifact.workspace
                    item = workspace.all_objects.get(entity_id) or workspace.articulations.get(entity_id)
                    source = getattr(item, "source", None)
                    root = ElementTree.parse(source.mujoco_path).find("./worldbody/body") if isinstance(source, NormalizedObjectAsset) else None
                    if root is None or link_id != root.get("name"):
                        raise KeyError((entity_id, link_id))
                    entity = self.workspace_objects[entity_id][0]
        except KeyError:
            raise KeyError(f"Unknown workspace entity or link: {entity_id}:{link_id}") from None
        pose = (
            entity.root_pose
            if link_id is None and entity_id in self.workspace_articulations
            else entity.pose
        )
        return PoseState(
            tuple(float(value) for value in pose.p),
            tuple(float(value) for value in pose.q),
        )

    def body_state(self, entity_id: str) -> BodyState:
        """Return world pose and velocity for one workspace body."""
        import sapien

        try:
            actor = self.workspace_bodies.get(entity_id)
            body = self.scene_artifact.workspace.bodies.get(entity_id)
            if actor is None:
                actor = self.workspace_objects[entity_id][0]
                is_static = False
            else:
                is_static = body.is_static and entity_id not in self.scene_artifact.workspace.fixture_parents
        except (KeyError, AttributeError):
            raise KeyError(f"Unknown workspace body or object: {entity_id}") from None
        component = self._dynamic_body_components.get(entity_id)
        if component is None:
            component = actor.find_component_by_type(
                sapien.physx.PhysxRigidDynamicComponent
            )
        linear = (0.0, 0.0, 0.0) if component is None else tuple(float(v) for v in component.linear_velocity)
        angular = (0.0, 0.0, 0.0) if component is None else tuple(float(v) for v in component.angular_velocity)
        return BodyState(self.entity_pose(entity_id), linear, angular, is_static)

    def robot_link_pose(self, link_id: str) -> PoseState:
        """Return one articulation link's current world pose from SAPIEN state."""
        if self.articulation is None:
            raise RuntimeError("SAPIEN runtime is closed")
        for link in self.articulation.get_links():
            if link.name != link_id:
                continue
            pose = link.entity.pose
            return PoseState(
                tuple(float(value) for value in pose.p),
                tuple(float(value) for value in pose.q),
            )
        raise KeyError(f"Unknown robot link: {link_id}")

    def contacts(self) -> tuple[ContactState, ...]:
        """Map PhysX contact actors to stable workspace entity and link IDs."""
        owners = {actor: (name, None) for name, actor in self.workspace_bodies.items()}
        owners.update({actor: (name, None) for name, actors in self.workspace_objects.items() for actor in actors})
        owners.update({link.entity: key for key, link in self.workspace_links.items()})
        result = []
        for contact in self.scene.get_contacts():
            a, b = (owners.get(body.entity, ("robot", body.entity.name)) for body in contact.bodies)
            for point in contact.points:
                result.append(ContactState(a[0], b[0], a[1], b[1], max(0.0, -float(point.separation))))
        return tuple(result)

    def articulation_joint_state(self, articulation_id: str, joint_id: str) -> ArticulationJointState:
        """Return a passive workspace joint's generalized state."""
        try:
            articulation = self.workspace_articulations[articulation_id]
            index = self.workspace_joint_indices[(articulation_id, joint_id)]
        except KeyError:
            raise KeyError(f"Unknown workspace joint: {articulation_id}:{joint_id}") from None
        return ArticulationJointState(float(articulation.get_qpos()[index]), float(articulation.get_qvel()[index]))

    def set_entity_pose(self, entity_id: str, pose: PoseState) -> None:
        """Set one workspace body's or articulation root's pose."""
        try:
            import sapien
        except ImportError as exc:
            raise RuntimeError("SAPIEN backend requires sapien>=3,<4") from exc
        articulation = self.workspace_articulations.get(entity_id)
        if articulation is not None:
            articulation.set_root_pose(sapien.Pose(pose.position, pose.quaternion))
            articulation.set_qvel(np.zeros_like(articulation.get_qvel()))
            return
        component = self._dynamic_body_components.get(entity_id)
        actor = self.workspace_bodies.get(entity_id)
        if component is None and entity_id in self.workspace_objects:
            actor = self.workspace_objects[entity_id][0]
            component = actor.find_component_by_type(
                sapien.physx.PhysxRigidDynamicComponent
            )
        if component is None:
            raise ValueError(f"Workspace entity '{entity_id}' is not dynamic")
        assert actor is not None
        actor.set_pose(sapien.Pose(pose.position, pose.quaternion))
        component.set_linear_velocity((0.0, 0.0, 0.0))
        component.set_angular_velocity((0.0, 0.0, 0.0))

    def set_articulation_joint_positions(self, articulation_id: str, positions_rad: Mapping[str, float]) -> None:
        """Set passive workspace joint positions and clear velocities."""
        try:
            articulation = self.workspace_articulations[articulation_id]
        except KeyError:
            raise KeyError(f"Unknown workspace articulation: {articulation_id}") from None
        qpos = articulation.get_qpos()
        for joint_id, position in positions_rad.items():
            try:
                index = self.workspace_joint_indices[(articulation_id, joint_id)]
            except KeyError:
                raise KeyError(f"Unknown workspace joint: {articulation_id}:{joint_id}") from None
            qpos[index] = float(position)
        articulation.set_qpos(qpos)
        articulation.set_qvel(np.zeros_like(qpos))

    def _sync_interactive_viewer_if_due(self) -> bool:
        """Render one SAPIEN viewer frame when its simulation-time deadline arrives."""
        if not self._viewer_controller.is_running:
            self._next_interactive_render_time = None
            return False
        if (
            self._next_interactive_render_time is not None
            and self.time < self._next_interactive_render_time
        ):
            return True
        if not self._viewer_controller.sync(self.scene):
            self._next_interactive_render_time = None
            return False

        render_period = 1.0 / self.config.interactive_render_fps
        if self._next_interactive_render_time is None:
            self._next_interactive_render_time = 0.0
        while self._next_interactive_render_time <= self.time:
            self._next_interactive_render_time += render_period
        return True

    def step(self, steps: int = 1) -> None:
        """Advance physics at its configured rate and refresh the viewer at its display rate."""
        for _ in range(max(0, steps)):
            self._apply_torque_control()
            self.scene.step()
            self._update_parented_lights()
            self._advance_clock()
            viewer_active = self._sync_interactive_viewer_if_due()
            self._delay_viewer(viewer_active)

    def reset(self) -> None:
        """Restore native state and schedule the next interactive viewer refresh."""
        robot_qpos = self.articulation.get_qpos()
        self.articulation.set_qpos(robot_qpos * 0)
        self.articulation.set_qvel(robot_qpos * 0)
        for body_id, actor in self.workspace_bodies.items():
            actor.set_pose(self._initial_body_poses[body_id])
            component = self._dynamic_body_components.get(body_id)
            if component is not None:
                component.set_linear_velocity((0.0, 0.0, 0.0))
                component.set_angular_velocity((0.0, 0.0, 0.0))
        for articulation_id, articulation in self.workspace_articulations.items():
            articulation.set_root_pose(
                self._initial_articulation_poses[articulation_id]
            )
            articulation.set_root_linear_velocity((0.0, 0.0, 0.0))
            articulation.set_root_angular_velocity((0.0, 0.0, 0.0))
            qpos = self._initial_articulation_qpos[articulation_id]
            articulation.set_qpos(qpos)
            articulation.set_qvel(np.zeros_like(qpos))
        if self.workspace_objects:
            import sapien
        for object_id, actors in self.workspace_objects.items():
            for actor, pose in zip(actors, self._initial_object_poses[object_id]):
                actor.set_pose(pose)
                component = actor.find_component_by_type(
                    sapien.physx.PhysxRigidDynamicComponent
                )
                if component is not None:
                    component.set_linear_velocity((0.0, 0.0, 0.0))
                    component.set_angular_velocity((0.0, 0.0, 0.0))
        self._update_parented_lights()
        self._reset_clock()
        self._next_interactive_render_time = 0.0
        self._reset_control_outputs()
        for joint_id, target in self._last_targets.items():
            self.set_target(joint_id, target)
        self._sync_interactive_viewer_if_due()

    @property
    def camera_ids(self) -> tuple[str, ...]:
        """Return declared task cameras indexed by public camera ID."""
        return tuple(self._cameras)

    def capture_camera(self, camera_id: str) -> CameraFrame:
        """Render RGB and configured metric depth from one task camera."""
        if not self._graphics:
            raise RenderingUnavailableError("Camera capture requires SimulationConfig(graphics=True)")
        try:
            component = self._cameras[camera_id]
        except KeyError:
            raise KeyError(f"Unknown camera ID: {camera_id}") from None
        self.scene.update_render()
        component.take_picture()
        color = np.asarray(component.get_picture("Color"))
        rgb = np.clip(color[..., :3] * 255.0, 0, 255).astype(np.uint8)
        depth_m = None
        workspace_cameras = (
            () if self.scene_artifact is None
            else self.scene_artifact.workspace.rendering.cameras
        )
        spec = next(
            item for item in (*workspace_cameras, *self.robot.cameras)
            if item.id == camera_id
        )
        if spec.depth:
            position = np.asarray(component.get_picture("Position"))
            raw_depth = -position[..., 2]
            valid = (
                np.isfinite(raw_depth)
                & (raw_depth >= spec.near_m)
                & (raw_depth <= spec.far_m)
            )
            depth_m = np.where(valid, raw_depth, spec.far_m).astype(np.float32)
        width, height = spec.resolution
        focal = height / (2.0 * np.tan(spec.vertical_fov_rad / 2.0))
        intrinsics = np.array([[focal, 0, (width - 1) / 2], [0, focal, (height - 1) / 2], [0, 0, 1]])
        camera_to_world = np.asarray(component.get_model_matrix()).copy()
        camera_to_world[:3, :3] = camera_to_world[:3, :3] @ np.diag([1, -1, -1])
        return CameraFrame(camera_id, self.time, rgb, depth_m, intrinsics, camera_to_world, spec.near_m, spec.far_m)

    def close(self) -> None:
        self._viewer_controller.close()
        self.articulation = None
        self.workspace_bodies.clear()
        self.workspace_articulations.clear()
        self.workspace_objects.clear()
        self.workspace_links.clear()
        self._attachment_drives.clear()
        self._textured_box_mesh_paths.clear()
        self._workspace_texture_paths.clear()
        self._cameras.clear()
        self.workspace_lights.clear()
        self.scene = None
        if self._temporary_package is not None:
            self._temporary_package.cleanup()
            self._temporary_package = None

    @property
    def is_viewer_running(self) -> bool:
        return self._viewer_controller.is_running


def _sapien_pose(sapien: Any, transform):
    position, quaternion = transform
    return sapien.Pose(position, quaternion)


def _mesh_to_obj(mesh: MeshAsset) -> str:
    lines = [f"v {x:.10g} {y:.10g} {z:.10g}" for x, y, z in mesh.vertices]
    lines.extend(
        f"f {first + 1} {second + 1} {third + 1}"
        for first, second, third in mesh.faces
    )
    return "\n".join(lines) + "\n"


def _textured_box_to_obj(
    half_size: tuple[float, float, float], texture_repeat: tuple[float, float],
) -> str:
    """Return an OBJ box whose UV coordinates encode the requested texture repeat."""
    half_x, half_y, half_z = half_size
    repeat_u, repeat_v = texture_repeat
    faces = (
        ((-half_x, -half_y, half_z), (half_x, -half_y, half_z),
         (half_x, half_y, half_z), (-half_x, half_y, half_z)),
        ((-half_x, half_y, -half_z), (half_x, half_y, -half_z),
         (half_x, -half_y, -half_z), (-half_x, -half_y, -half_z)),
        ((-half_x, -half_y, -half_z), (half_x, -half_y, -half_z),
         (half_x, -half_y, half_z), (-half_x, -half_y, half_z)),
        ((half_x, half_y, -half_z), (-half_x, half_y, -half_z),
         (-half_x, half_y, half_z), (half_x, half_y, half_z)),
        ((half_x, -half_y, -half_z), (half_x, half_y, -half_z),
         (half_x, half_y, half_z), (half_x, -half_y, half_z)),
        ((-half_x, half_y, -half_z), (-half_x, -half_y, -half_z),
         (-half_x, -half_y, half_z), (-half_x, half_y, half_z)),
    )
    texture_coordinates = (
        (0.0, 0.0), (repeat_u, 0.0), (repeat_u, repeat_v), (0.0, repeat_v),
    )
    lines: list[str] = []
    for face_index, face in enumerate(faces):
        vertex_offset = face_index * 4
        for vertex in face:
            lines.append(f"v {vertex[0]:.10g} {vertex[1]:.10g} {vertex[2]:.10g}")
        for u, v in texture_coordinates:
            lines.append(f"vt {u:.10g} {v:.10g}")
        indices = tuple(vertex_offset + index + 1 for index in range(4))
        lines.append(
            f"f {indices[0]}/{indices[0]} {indices[1]}/{indices[1]} "
            f"{indices[2]}/{indices[2]}"
        )
        lines.append(
            f"f {indices[0]}/{indices[0]} {indices[2]}/{indices[2]} "
            f"{indices[3]}/{indices[3]}"
        )
    return "\n".join(lines) + "\n"


def _joint_parent_pose(sapien: Any, origin, axis):
    axis_rotation = quat_from_two_vectors((1.0, 0.0, 0.0), axis)
    return sapien.Pose(origin[0], quat_mul(origin[1], axis_rotation))
