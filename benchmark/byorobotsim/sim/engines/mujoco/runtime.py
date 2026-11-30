"""MuJoCo stepping runtime and viewer lifecycle."""

from __future__ import annotations

from typing import Mapping
from xml.etree import ElementTree

import numpy as np

import mujoco

from ....mujoco_assets import load_model
from ...core import CompositeRobot
from ...core.workspace import ArticulatedAsset, NormalizedObjectAsset, WorkspaceObject
from ..base import (
    ArticulationJointState,
    BaseRuntime,
    BodyState,
    ContactState,
    JointState,
    PoseState,
    CameraFrame,
    RenderingUnavailableError,
    RobotDescriptionArtifact,
    SceneDescriptionArtifact,
    SimulationConfig,
)
from ..base.naming import robot_actuator, robot_joint, robot_link
from .viewer import MujocoViewer


class MujocoRuntime(BaseRuntime):
    """Own mutable MuJoCo state and apply shared torque control."""

    def __init__(
        self,
        robot: CompositeRobot,
        artifact: RobotDescriptionArtifact | SceneDescriptionArtifact,
        config: SimulationConfig,
    ):
        """Compile MJCF and allocate mutable MuJoCo state."""
        super().__init__(config.timestep)
        self.robot = robot
        self.scene_artifact = (
            artifact if isinstance(artifact, SceneDescriptionArtifact) else None
        )
        self.artifacts = artifact.robot if self.scene_artifact is not None else artifact
        self._xml = (
            self.scene_artifact.xml
            if self.scene_artifact is not None
            else self.artifacts.xml
        )
        self.config = config

        self.model: mujoco.MjModel | None = None
        self.data: mujoco.MjData | None = None
        self._viewer_controller = MujocoViewer(enabled=not self.config.headless)

        # Control state
        self._last_targets: dict[str, float] = {}
        self._last_torques: dict[str, float] = {}
        self._control_mode: dict[str, str] = {}
        self.workspace_body_ids: dict[str, int] = {}
        self.workspace_object_ids: dict[str, int] = {}
        self.workspace_link_ids: dict[tuple[str, str], int] = {}
        self.workspace_joint_addrs: dict[tuple[str, str], tuple[int, int]] = {}
        self._camera_ids: dict[str, int] = {}
        self._camera_renderers: dict[tuple[int, int], mujoco.Renderer] = {}
        self.workspace_light_ids: dict[str, int] = {}
        self._workspace_initial_qpos: dict[int, float] = {}

        self._build()

    def _build(self) -> None:
        """Compile MJCF text and initialize native MuJoCo state."""
        self._viewer_controller.close()

        # Allocate MuJoCo model and data
        self.model = load_model(self._xml)
        self.model.opt.timestep = self._timestep
        self.model.opt.gravity[:] = self.config.gravity
        self.model.opt.cone = {
            "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL,
            "elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
        }[self.config.mujoco_cone]
        self.model.opt.impratio = self.config.mujoco_impratio
        self.model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        self.data = mujoco.MjData(self.model)
        self._index_workspace_state()
        self._apply_workspace_initial_positions()
        mujoco.mj_forward(self.model, self.data)

        self._index_joints_and_actuators()

        # Launch the viewer
        main_camera = (
            None
            if self.scene_artifact is None
            else self.scene_artifact.workspace.rendering.main_camera
        )
        self._viewer_controller.launch(self.model, self.data, main_camera)

    def _index_joints_and_actuators(self) -> None:
        """Resolve serialized joint and actuator names to native array offsets."""
        self._joint_qpos_addr.clear()
        self._joint_qvel_addr.clear()
        self._actuator_ctrl_addr.clear()

        # Resolve joint names to qpos and qvel addresses in the MuJoCo model
        for joint_key, joint_name in self.artifacts.joint_name_by_id.items():
            native_joint_name = (
                robot_joint(joint_name)
                if self.scene_artifact is not None
                else joint_name
            )
            model_joint_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, native_joint_name
            )

            if model_joint_id < 0:
                raise RuntimeError(f"Joint not found in model: {native_joint_name}")

            self._joint_qpos_addr[joint_key] = int(self.model.jnt_qposadr[model_joint_id])
            self._joint_qvel_addr[joint_key] = int(self.model.jnt_dofadr[model_joint_id])

        # Resolve actuator names to ctrl addresses in the MuJoCo model
        for joint_id, actuator_name in self.artifacts.actuator_name_by_id.items():
            native_actuator_name = (
                robot_actuator(actuator_name)
                if self.scene_artifact is not None
                else actuator_name
            )
            actuator_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, native_actuator_name
            )

            if actuator_id < 0:
                raise RuntimeError(
                    f"Actuator not found in model: {native_actuator_name}"
                )

            self._actuator_ctrl_addr[joint_id] = int(actuator_id)

        # Initialize control state for all actuators (0 torque)
        self._initialize_control_state(list(self._actuator_ctrl_addr))

    def _index_workspace_state(self) -> None:
        """Resolve workspace names and capture initial passive joint positions."""
        if self.scene_artifact is None:
            self._index_cameras(self.robot.cameras)
            return
        from ..base.naming import (
            workspace_articulation,
            workspace_body,
            workspace_light,
            workspace_object,
        )

        workspace = self.scene_artifact.workspace
        for body_id in workspace.bodies:
            native_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, workspace_body(body_id)
            )
            if native_id < 0:
                raise RuntimeError(f"Workspace body not found in model: {body_id}")
            self.workspace_body_ids[body_id] = int(native_id)

        for object_id in workspace.all_objects:
            native_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_BODY, workspace_object(object_id)
            )
            if native_id < 0:
                raise RuntimeError(f"Workspace object not found in model: {object_id}")
            self.workspace_object_ids[object_id] = int(native_id)

        def index_normalized_asset(entity_id, source, initial_positions) -> None:
            """Index authored normalized link and joint names after MJCF namespacing."""
            xml_root = ElementTree.parse(source.mujoco_path).getroot()
            root_body = xml_root.find("./worldbody/body")
            for raw_body in xml_root.findall("./worldbody/body") + xml_root.findall("./worldbody/body//body"):
                raw_name = raw_body.get("name")
                if raw_name is None:
                    continue
                native_id = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY,
                    workspace_object(entity_id) if raw_body is root_body else workspace_object(entity_id, raw_name),
                )
                if native_id >= 0:
                    self.workspace_link_ids[(entity_id, raw_name)] = int(native_id)
            for raw_joint in xml_root.findall("./worldbody/body//joint"):
                raw_name = raw_joint.get("name")
                if raw_name is None:
                    continue
                native_id = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT,
                    workspace_object(entity_id, raw_name),
                )
                if native_id < 0:
                    continue
                address = int(self.model.jnt_qposadr[native_id])
                self.workspace_joint_addrs[(entity_id, raw_name)] = (
                    address, int(self.model.jnt_dofadr[native_id]),
                )
                if raw_name in initial_positions:
                    self._workspace_initial_qpos[address] = float(initial_positions[raw_name])

        for object_id, item in workspace.all_objects.items():
            if isinstance(item, WorkspaceObject):
                index_normalized_asset(object_id, item.source, item.initial_joint_positions)
        for fixture_id, item in workspace.fixture_articulations.items():
            if isinstance(item.source, NormalizedObjectAsset):
                native_id = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_BODY, workspace_object(fixture_id),
                )
                if native_id >= 0:
                    self.workspace_object_ids[fixture_id] = int(native_id)
                index_normalized_asset(fixture_id, item.source, item.initial_joint_positions)

        for articulation_id, articulation in workspace.articulations.items():
            source = articulation.source
            if not isinstance(source, ArticulatedAsset):
                continue
            for link_id in source.links:
                native_id = mujoco.mj_name2id(
                    self.model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    workspace_articulation(articulation_id, link_id),
                )
                if native_id < 0:
                    raise RuntimeError(
                        f"Workspace articulation '{articulation_id}' link "
                        f"'{link_id}' was not found in model"
                    )
                self.workspace_link_ids[(articulation_id, link_id)] = int(native_id)
            for joint_id, position in articulation.initial_joint_positions.items():
                native_id = mujoco.mj_name2id(
                    self.model,
                    mujoco.mjtObj.mjOBJ_JOINT,
                    workspace_articulation(articulation_id, joint_id),
                )
                if native_id < 0:
                    raise RuntimeError(
                        f"Workspace articulation '{articulation_id}' joint "
                        f"'{joint_id}' was not found in model"
                    )
                address = int(self.model.jnt_qposadr[native_id])
                self._workspace_initial_qpos[address] = float(position)
            for joint in source.joints:
                if joint.type == "fixed":
                    continue
                native_id = mujoco.mj_name2id(
                    self.model, mujoco.mjtObj.mjOBJ_JOINT,
                    workspace_articulation(articulation_id, joint.id),
                )
                if native_id >= 0:
                    self.workspace_joint_addrs[(articulation_id, joint.id)] = (
                        int(self.model.jnt_qposadr[native_id]),
                        int(self.model.jnt_dofadr[native_id]),
                    )

        self._index_cameras((*workspace.rendering.cameras, *self.robot.cameras))
        for light in workspace.rendering.lights:
            native_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_LIGHT, workspace_light(light.id)
            )
            if native_id >= 0:
                self.workspace_light_ids[light.id] = int(native_id)

    def robot_link_pose(self, link_id: str) -> PoseState:
        """Return one robot body's current world pose from MuJoCo state."""
        if self.model is None or self.data is None:
            raise RuntimeError("MuJoCo runtime is closed")
        native_name = robot_link(link_id) if self.scene_artifact is not None else link_id
        body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, native_name,
        )
        if body_id < 0:
            raise KeyError(f"Unknown robot link: {link_id}")
        return PoseState(
            tuple(float(value) for value in self.data.xpos[body_id]),
            tuple(float(value) for value in self.data.xquat[body_id]),
        )

    def _index_cameras(self, cameras) -> None:
        """Resolve each serialized scene camera to its MuJoCo numeric ID."""
        from ..base.naming import scene_camera
        for camera in cameras:
            native_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_CAMERA, scene_camera(camera.id)
            )
            if native_id >= 0:
                self._camera_ids[camera.id] = int(native_id)

    def _apply_workspace_initial_positions(self) -> None:
        """Restore configured initial values for passive workspace joints."""
        for address, position in self._workspace_initial_qpos.items():
            self.data.qpos[address] = position

    # ==== Control Methods ====

    def set_joint_pose(self, targets_rad: Mapping[str, float]) -> None:
        """Set a static joint pose directly in MuJoCo state."""
        for joint_id, target in targets_rad.items():
            joint_name = self.artifacts.joint_name_by_id.get(str(joint_id))
            if joint_name is None:
                continue
            if self.scene_artifact is not None:
                joint_name = robot_joint(joint_name)
            model_joint_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                joint_name,
            )
            if model_joint_id < 0:
                continue
            qpos_addr = int(self.model.jnt_qposadr[model_joint_id])
            qvel_addr = int(self.model.jnt_dofadr[model_joint_id])
            self.data.qpos[qpos_addr] = float(target)
            if qvel_addr >= 0:
                self.data.qvel[qvel_addr] = 0.0
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)

    @property
    def camera_ids(self) -> tuple[str, ...]:
        """Return declared task cameras indexed by public camera ID."""
        return tuple(self._camera_ids)

    def capture_camera(self, camera_id: str) -> CameraFrame:
        """Render RGB and configured metric depth from one task camera."""
        if self.config.graphics is False:
            raise RenderingUnavailableError("Camera capture requires SimulationConfig(graphics=True)")
        try:
            native_id = self._camera_ids[camera_id]
        except KeyError:
            raise KeyError(f"Unknown camera ID: {camera_id}") from None
        workspace_cameras = () if self.scene_artifact is None else self.scene_artifact.workspace.rendering.cameras
        spec = next(item for item in (*workspace_cameras, *self.robot.cameras) if item.id == camera_id)
        width, height = spec.resolution
        renderer = self._camera_renderers.get((width, height))
        if renderer is None:
            renderer = mujoco.Renderer(self.model, height=height, width=width)
            self._camera_renderers[(width, height)] = renderer
        # MuJoCo stores clipping distances relative to model extent, while
        # camera specs use metres. Apply each camera's range for this capture.
        previous_clip = (self.model.vis.map.znear, self.model.vis.map.zfar)
        self.model.vis.map.znear = spec.near_m / self.model.stat.extent
        self.model.vis.map.zfar = spec.far_m / self.model.stat.extent
        try:
            renderer.update_scene(self.data, camera=native_id)
            rgb = np.asarray(renderer.render()).copy()
            depth_m = None
            if spec.depth:
                renderer.enable_depth_rendering()
                try:
                    raw_depth = np.asarray(renderer.render()).copy()
                finally:
                    renderer.disable_depth_rendering()
                depth_m = np.nan_to_num(
                    raw_depth, nan=spec.far_m, posinf=spec.far_m, neginf=spec.far_m,
                ).astype(np.float32, copy=False)
                depth_m = np.clip(depth_m, spec.near_m, spec.far_m)
        finally:
            self.model.vis.map.znear, self.model.vis.map.zfar = previous_clip
        focal = height / (2.0 * np.tan(spec.vertical_fov_rad / 2.0))
        intrinsics = np.array([[focal, 0, (width - 1) / 2], [0, focal, (height - 1) / 2], [0, 0, 1]])
        camera_to_world = np.eye(4)
        # MuJoCo cameras use OpenGL axes; point clouds use optical x-right/y-down/z-forward.
        camera_to_world[:3, :3] = self.data.cam_xmat[native_id].reshape(3, 3) @ np.diag([1, -1, -1])
        camera_to_world[:3, 3] = self.data.cam_xpos[native_id]
        return CameraFrame(camera_id, self.time, rgb, depth_m, intrinsics, camera_to_world, spec.near_m, spec.far_m)

    def _apply_torque_control(self) -> None:
        """Use native PD actuators so velocity feedback is integrated implicitly."""
        for joint_id, ctrl_addr in self._actuator_ctrl_addr.items():
            bias = self.model.actuator_biasprm[ctrl_addr]
            bias[:] = 0.0
            self.model.actuator_biastype[ctrl_addr] = mujoco.mjtBias.mjBIAS_AFFINE
            if self._control_mode[joint_id] == "torque":
                self.model.actuator_gainprm[ctrl_addr, 0] = 1.0
                self.model.actuator_ctrllimited[ctrl_addr] = True
                self.data.ctrl[ctrl_addr] = self._last_torques[joint_id]
            else:
                meta = self.get_joint_meta(joint_id)
                kp = float(meta.get("kp", self.config.torque_kp))
                kd = float(meta.get("kd", self.config.torque_kd))
                self.model.actuator_gainprm[ctrl_addr, 0] = kp
                bias[1:3] = (-kp, -kd)
                # Targets are already joint-limit clamped; force limits remain active.
                self.model.actuator_ctrllimited[ctrl_addr] = False
                self.data.ctrl[ctrl_addr] = self._last_targets[joint_id]

    # === State Access Methods ===

    def get_joint_state(self, joint_id: str) -> JointState:
        """Return the observed generalized state for one MuJoCo joint."""
        qpos_addr = self._joint_qpos_addr.get(joint_id)
        qvel_addr = self._joint_qvel_addr.get(joint_id)

        if qpos_addr is None or qvel_addr is None:
            raise KeyError(f"Unknown joint id: {joint_id}")

        return JointState(
            position=float(self.data.qpos[qpos_addr]),
            velocity=float(self.data.qvel[qvel_addr]),
            effort=float(self.data.qfrc_actuator[qvel_addr]),
            coordinate_type=str(self.get_joint_meta(joint_id)["coordinate_type"]),
        )

    def entity_pose(self, entity_id: str, *, link_id: str | None = None) -> PoseState:
        """Return a workspace entity or articulation-link world pose."""
        try:
            if link_id is None:
                body_id = self.workspace_body_ids.get(entity_id)
                if body_id is None:
                    body_id = self.workspace_object_ids[entity_id]
            else:
                body_id = self.workspace_link_ids[(entity_id, link_id)]
        except KeyError:
            raise KeyError(f"Unknown workspace entity or link: {entity_id}:{link_id}") from None
        return PoseState(
            tuple(float(value) for value in self.data.xpos[body_id]),
            tuple(float(value) for value in self.data.xquat[body_id]),
        )

    def body_state(self, entity_id: str) -> BodyState:
        """Return world pose and velocity for one workspace body."""
        try:
            body_id = self.workspace_body_ids.get(entity_id)
            if body_id is None:
                body_id = self.workspace_object_ids[entity_id]
            body = self.scene_artifact.workspace.bodies.get(entity_id)
            if body is not None:
                is_static = body.is_static
            elif entity_id in self.scene_artifact.workspace.fixture_articulations:
                is_static = True
            else:
                is_static = False
            if entity_id in self.scene_artifact.workspace.fixture_parents:
                is_static = False
        except (KeyError, AttributeError):
            raise KeyError(f"Unknown workspace body or object: {entity_id}") from None
        velocity = self.data.cvel[body_id]
        return BodyState(
            self.entity_pose(entity_id),
            tuple(float(value) for value in velocity[3:6]),
            tuple(float(value) for value in velocity[0:3]),
            is_static,
        )

    def contacts(self) -> tuple[ContactState, ...]:
        """Map native contact bodies to stable workspace entity and link IDs."""
        owners = {body: (entity, None) for entity, body in
                  {**self.workspace_body_ids, **self.workspace_object_ids}.items()}
        owners.update({body: key for key, body in self.workspace_link_ids.items()})
        result = []
        for contact in self.data.contact:
            first, second = (int(self.model.geom_bodyid[g]) for g in contact.geom)
            a = owners.get(first, ("robot" if first else "ground", self.model.body(first).name))
            b = owners.get(second, ("robot" if second else "ground", self.model.body(second).name))
            result.append(ContactState(a[0], b[0], a[1], b[1], max(0.0, -float(contact.dist))))
        return tuple(result)

    def articulation_joint_state(self, articulation_id: str, joint_id: str) -> ArticulationJointState:
        """Return a passive workspace joint's generalized state."""
        try:
            qpos, qvel = self.workspace_joint_addrs[(articulation_id, joint_id)]
        except KeyError:
            raise KeyError(f"Unknown workspace joint: {articulation_id}:{joint_id}") from None
        return ArticulationJointState(float(self.data.qpos[qpos]), float(self.data.qvel[qvel]))

    def set_entity_pose(self, entity_id: str, pose: PoseState) -> None:
        """Set one free workspace body or normalized object pose and clear velocity."""
        body_id = self.workspace_body_ids.get(entity_id)
        if body_id is None:
            body_id = self.workspace_object_ids.get(entity_id)
        if body_id is None:
            raise KeyError(f"Unknown workspace body or object: {entity_id}")
        joint_id = int(self.model.body_jntadr[body_id])
        if joint_id < 0 or int(self.model.jnt_type[joint_id]) != int(mujoco.mjtJoint.mjJNT_FREE):
            raise ValueError(f"Workspace entity '{entity_id}' is not free")
        qpos = int(self.model.jnt_qposadr[joint_id])
        qvel = int(self.model.jnt_dofadr[joint_id])
        self.data.qpos[qpos:qpos + 3] = pose.position
        self.data.qpos[qpos + 3:qpos + 7] = pose.quaternion
        self.data.qvel[qvel:qvel + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def set_articulation_joint_positions(self, articulation_id: str, positions_rad: Mapping[str, float]) -> None:
        """Set passive workspace joint positions and clear velocities."""
        for joint_id, position in positions_rad.items():
            try:
                qpos, qvel = self.workspace_joint_addrs[(articulation_id, joint_id)]
            except KeyError:
                raise KeyError(f"Unknown workspace joint: {articulation_id}:{joint_id}") from None
            self.data.qpos[qpos] = float(position)
            self.data.qvel[qvel] = 0.0
        mujoco.mj_forward(self.model, self.data)

    # === Lifecycle Methods ===

    def step(self, steps: int = 1) -> None:
        """Advance MuJoCo while applying the selected torque-control mode."""
        if steps < 1:
            return
        for _ in range(steps):
            self._apply_torque_control()
            mujoco.mj_step(self.model, self.data)
            self._advance_clock()
        # Present a completed control interval instead of every physics substep.
        self._delay_viewer(self._viewer_controller.sync(), steps=steps)

    def reset(self) -> None:
        """Reset native simulation state while preserving stored commands."""
        mujoco.mj_resetData(self.model, self.data)
        self._apply_workspace_initial_positions()
        mujoco.mj_forward(self.model, self.data)
        self._reset_clock()
        self._reset_control_outputs()
        for joint_id, ctrl_addr in self._actuator_ctrl_addr.items():
            self.model.actuator_gainprm[ctrl_addr, 0] = 1.0
            self.model.actuator_biasprm[ctrl_addr] = 0.0
            self.model.actuator_ctrllimited[ctrl_addr] = True
            if self._control_mode.get(joint_id) == "torque":
                self.data.ctrl[ctrl_addr] = float(self._last_torques.get(joint_id, 0.0))
            else:
                self.data.ctrl[ctrl_addr] = 0.0
        self._viewer_controller.sync()

    def close(self) -> None:
        """Release the viewer and native MuJoCo model state."""
        self._viewer_controller.close()
        for renderer in self._camera_renderers.values():
            renderer.close()
        self._camera_renderers.clear()
        self._camera_ids.clear()
        self.workspace_object_ids.clear()
        self.model = None
        self.data = None
