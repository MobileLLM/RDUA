"""SAPIEN PhysX CUDA runtime with NumPy observations at control boundaries."""

from __future__ import annotations

from itertools import combinations
from pathlib import Path
from typing import Any, Mapping

import numpy as np

from ..base import (
    ArticulationJointState, BodyState, ContactState, JointState, PoseState,
    RobotDescriptionArtifact, SceneDescriptionArtifact, SimulationConfig,
)
from ...core import CompositeRobot
from .runtime import SapienRuntime


def _make_control_kernel(wp: Any) -> Any:
    """Compile device-side explicit PD control matching the CPU SAPIEN controller."""
    @wp.kernel
    def control(qpos: wp.array2d(dtype=wp.float32), qvel: wp.array2d(dtype=wp.float32),
                qf: wp.array2d(dtype=wp.float32), commands: wp.array2d(dtype=wp.float32),
                indices: wp.array(dtype=wp.int32), articulation: int):
        i = wp.tid()
        j = indices[i]
        effort = commands[i, 1]
        if commands[i, 0] == 0.0:
            effort = commands[i, 2] * (commands[i, 1] - qpos[articulation, j]) - commands[i, 3] * qvel[articulation, j]
        qf[articulation, j] = wp.clamp(effort, -commands[i, 4], commands[i, 4])
    return control


class SapienGpuRuntime(SapienRuntime):
    """Run physics/PD on CUDA; synchronize state only for public observations."""

    def __init__(self, robot: CompositeRobot, artifact: RobotDescriptionArtifact | SceneDescriptionArtifact,
                 config: SimulationConfig) -> None:
        """Build the scene before initializing PhysX CUDA buffers and reset state."""
        try:
            import warp as wp
        except ImportError as exc:
            raise RuntimeError("CUDA SAPIEN requires the 'cuda' extra: uv sync --extra cuda") from exc
        self._wp = wp
        wp.init()
        try:
            self._device = wp.get_device(config.simulation_device)
        except Exception as exc:
            raise RuntimeError(f"CUDA device unavailable: {config.simulation_device}") from exc
        if not self._device.is_cuda:
            raise ValueError("PhysX GPU requires a CUDA device")
        self._gpu_ready = False
        self._pending_joint_positions = {}
        self._buffers = {}
        self._host = {}
        self._contact_query = None
        self._contact_labels = []
        self._contact_cache = None
        self._has_stepped = False
        super().__init__(robot, artifact, config)
        try:
            self._initialize_gpu()
        except Exception:
            self.close()
            raise

    def _create_physics_system(self, sapien: Any) -> Any:
        """Enable PhysX GPU before any actors are built, using the chosen device."""
        sapien.physx.enable_gpu()
        self._physics = sapien.physx.PhysxGpuSystem(device=self.config.simulation_device)
        self._physics.gpu_set_cuda_stream(self._wp.get_stream(self._device).cuda_stream)
        return self._physics

    def _load_robot(self) -> Any:
        """Place the robot before insertion into the GPU scene."""
        import sapien
        root_pose = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        if self.scene_artifact is not None:
            root_pose = self.scene_artifact.robot_root_pose
        robot = self._load_urdf(sapien, self._urdf_path, scale=1.0,
                                fixed_root=bool(self.scene_artifact and self.scene_artifact.fixed_robot_root),
                                root_pose=root_pose, name=self.robot.name)
        if isinstance(robot, tuple):
            raise ValueError("Robot URDF must contain one articulation")
        return robot

    def _load_urdf(self, sapien: Any, urdf_path: Path, *, scale: float, fixed_root: bool,
                   root_pose: Any, name: str, package_dir: Path | None = None) -> Any:
        """Set initial builder poses before PhysX registers actors on CUDA."""
        loader = self.scene.create_urdf_loader()
        loader.fix_root_link, loader.scale = fixed_root, scale
        articulations, actors, cameras = loader.parse(
            str(urdf_path), package_dir=None if package_dir is None else str(package_dir),
        )
        if cameras:
            raise ValueError("CUDA SAPIEN requires cameras declared in robot/workspace configuration, not embedded URDF sensors")
        if len(articulations) == 1 and not actors:
            builder = articulations[0]
            builder.set_initial_pose(sapien.Pose(*root_pose))
            result = builder.build()
            result.set_name(name)
            return result
        if articulations or not actors:
            raise ValueError(f"Expected one articulation or a rigid actor group in '{urdf_path}'")
        result = []
        for index, builder in enumerate(actors):
            builder.set_initial_pose(sapien.Pose(*root_pose) * builder.initial_pose)
            actor = (builder.build_kinematic(name=f"{name}/{index}") if fixed_root
                     else builder.build(name=f"{name}/{index}"))
            result.append(actor)
        return tuple(result)

    def _apply_workspace_joint_positions(self, articulation_id: str, item: Any, articulation: Any) -> None:
        """Defer initial joint writes until PhysX has initialized its CUDA buffers."""
        from ...core.workspace import ArticulatedAsset
        from ..base.naming import workspace_articulation
        active = {joint.name: index for index, joint in enumerate(articulation.get_active_joints())}
        qpos = np.zeros(articulation.dof, dtype=np.float32)
        for joint, value in item.initial_joint_positions.items():
            name = workspace_articulation(articulation_id, joint) if isinstance(item.source, ArticulatedAsset) else joint
            if name not in active:
                raise ValueError(f"Workspace articulation '{articulation_id}' has unknown initial joint '{joint}'")
            qpos[active[name]] = value
        self._pending_joint_positions[articulation] = qpos

    def _capture_workspace_reset_state(self) -> None:
        """CUDA reset snapshots are captured after all device buffers exist."""

    def _view(self, buffer: Any) -> Any:
        """Borrow a PhysX CUDA allocation without a host copy or taking ownership."""
        return self._wp.array(ptr=buffer.ptr, shape=tuple(buffer.shape), strides=tuple(buffer.strides),
                              dtype=self._wp.float32, device=self._device, copy=False)

    def _initialize_gpu(self) -> None:
        """Save pre-warmup poses, bind device buffers, then restore exact initial state."""
        p, wp = self._physics, self._wp
        articulations = {link.articulation for link in p.articulation_link_components}
        initial_articulations = [(a, self._pending_joint_positions.get(a, np.zeros(a.dof)),
                                 a.get_root_pose()) for a in articulations]
        initial_bodies = [(b, b.entity.pose) for b in p.rigid_dynamic_components]
        p.gpu_init()
        for name, field in (("qpos", "articulation_qpos"), ("qvel", "articulation_qvel"),
                            ("qf", "articulation_qf"), ("links", "articulation_link_data"),
                            ("rigid", "rigid_dynamic_data")):
            self._buffers[name] = self._view(getattr(p, "cuda_" + field))
        self._gpu_ready = True
        self._fetch_state()
        for a, qpos, pose in initial_articulations:
            i = a.gpu_index
            self._host["qpos"][i, :len(qpos)] = qpos
            self._host["qvel"][i] = 0
            self._host["links"][i, 0, :7] = (*pose.p, *pose.q)
            self._host["links"][i, :, 7:] = 0
        for b, pose in initial_bodies:
            self._host["rigid"][b.gpu_index] = (*pose.p, *pose.q, 0, 0, 0, 0, 0, 0)
        self._host["qf"][:] = 0
        self._initial_gpu_state = {name: value.copy() for name, value in self._host.items()}
        self._apply_state()
        with wp.ScopedDevice(self._device):
            self._control_indices = wp.array(list(self._actuator_ctrl_addr.values()), dtype=wp.int32)
            self._commands = wp.zeros((len(self._actuator_ctrl_addr), 5), dtype=wp.float32)
        self._control_kernel = _make_control_kernel(wp)
        self._build_contact_query()

    def _fetch_state(self) -> None:
        """Download generalized state and synchronize entity poses for cameras."""
        p = self._physics
        p.gpu_fetch_articulation_qpos()
        p.gpu_fetch_articulation_qvel()
        p.gpu_fetch_articulation_link_velocity()
        p.sync_poses_gpu_to_cpu()
        self._wp.synchronize_device(self._device)
        self._host = {name: buffer.numpy() for name, buffer in self._buffers.items()}
        self._contact_cache = None

    def _apply_state(self) -> None:
        """Commit a reset or teleport, then refresh kinematics and observations."""
        p = self._physics
        with self._wp.ScopedDevice(self._device):
            for name, value in self._host.items():
                self._buffers[name].assign(value)
            p.gpu_apply_rigid_dynamic_data()
            p.gpu_apply_articulation_root_pose()
            p.gpu_apply_articulation_root_velocity()
            p.gpu_apply_articulation_qpos()
            p.gpu_apply_articulation_qvel()
            p.gpu_apply_articulation_qf()
            p.gpu_update_articulation_kinematics()
            self._fetch_state()
        self._has_stepped = False
        self._update_parented_lights()

    def _build_contact_query(self) -> None:
        """Prebuild pair-impulse queries; PhysX GPU does not expose contact depth."""
        import sapien
        owners = {actor: (name, None) for name, actor in self.workspace_bodies.items()}
        owners.update({actor: (name, None) for name, actors in self.workspace_objects.items() for actor in actors})
        owners.update({link.entity: key for key, link in self.workspace_links.items()})
        p = self._physics
        bodies = [*p.rigid_static_components, *p.rigid_dynamic_components, *p.articulation_link_components]
        pairs = []
        for a, b in combinations(bodies, 2):
            if isinstance(a, sapien.physx.PhysxRigidStaticComponent) and isinstance(b, sapien.physx.PhysxRigidStaticComponent):
                continue
            pairs.append((a, b))
            self._contact_labels.append((owners.get(a.entity, ("robot", a.entity.name)),
                                         owners.get(b.entity, ("robot", b.entity.name))))
        if pairs:
            self._contact_query = p.gpu_create_contact_pair_impulse_query(pairs)

    def step(self, steps: int = 1) -> None:
        """Compute clamped PD effort on CUDA at each substep without host downloads."""
        if steps < 1:
            return
        commands = []
        for joint in self._actuator_ctrl_addr:
            meta = self.get_joint_meta(joint)
            torque = self._control_mode[joint] == "torque"
            commands.append((float(torque), self._last_torques[joint] if torque else self._last_targets[joint],
                             float(meta.get("kp", self.config.torque_kp)),
                             float(meta.get("kd", self.config.torque_kd)), float(meta.get("max_effort", 12.0))))
        wp, p = self._wp, self._physics
        with wp.ScopedDevice(self._device):
            self._commands.assign(np.asarray(commands, dtype=np.float32).reshape(-1, 5))
            for _ in range(steps):
                p.gpu_fetch_articulation_qpos()
                p.gpu_fetch_articulation_qvel()
                if commands:
                    wp.launch(self._control_kernel, dim=len(commands), inputs=[
                        self._buffers["qpos"], self._buffers["qvel"], self._buffers["qf"],
                        self._commands, self._control_indices, self.articulation.gpu_index,
                    ])
                p.gpu_apply_articulation_qf()
                p.step()
            self._fetch_state()
        self._time += steps * self._timestep
        self._has_stepped = True
        self._update_parented_lights()
        self._delay_viewer(self._sync_interactive_viewer_if_due(), steps=steps)

    def reset(self) -> None:
        """Restore all rigid and articulation states without invoking CPU-only APIs."""
        self._host = {name: value.copy() for name, value in self._initial_gpu_state.items()}
        self._reset_control_outputs()
        self._reset_clock()
        self._next_interactive_render_time = 0.0
        self._apply_state()

    def set_joint_pose(self, targets_rad: Mapping[str, float]) -> None:
        """Set the robot pose in device buffers and refresh mounted camera poses."""
        i = self.articulation.gpu_index
        for joint, value in targets_rad.items():
            if joint not in self._joint_qpos_addr:
                raise KeyError(f"Unknown joint id: {joint}")
            self._host["qpos"][i, self._joint_qpos_addr[joint]] = value
        self._host["qvel"][i] = 0
        self._apply_state()

    def get_joint_state(self, joint_id: str) -> JointState:
        """Read a joint from the snapshot fetched at the last control boundary."""
        if joint_id not in self._joint_qpos_addr:
            raise KeyError(f"Unknown joint id: {joint_id}")
        i, j = self.articulation.gpu_index, self._joint_qpos_addr[joint_id]
        return JointState(float(self._host["qpos"][i, j]), float(self._host["qvel"][i, j]),
                          float(self._host["qf"][i, j]), str(self.get_joint_meta(joint_id)["coordinate_type"]))

    def articulation_joint_state(self, articulation_id: str, joint_id: str) -> ArticulationJointState:
        """Read a workspace articulation joint from the CUDA state snapshot."""
        a = self.workspace_articulations[articulation_id]
        j = self.workspace_joint_indices[(articulation_id, joint_id)]
        return ArticulationJointState(float(self._host["qpos"][a.gpu_index, j]),
                                      float(self._host["qvel"][a.gpu_index, j]))

    def set_articulation_joint_positions(self, articulation_id: str, positions_rad: Mapping[str, float]) -> None:
        """Set passive joint positions and clear their velocities on CUDA."""
        a = self.workspace_articulations[articulation_id]
        for joint, value in positions_rad.items():
            j = self.workspace_joint_indices[(articulation_id, joint)]
            self._host["qpos"][a.gpu_index, j] = value
        self._host["qvel"][a.gpu_index] = 0
        self._apply_state()

    def entity_pose(self, entity_id: str, *, link_id: str | None = None) -> PoseState:
        """Read articulation root poses from synchronized entities, not CPU PhysX."""
        if self._gpu_ready and link_id is None and entity_id in self.workspace_articulations:
            pose = self.workspace_articulations[entity_id].get_root().entity.pose
            return PoseState(tuple(float(x) for x in pose.p), tuple(float(x) for x in pose.q))
        return super().entity_pose(entity_id, link_id=link_id)

    def _dynamic_component(self, entity_id: str) -> Any:
        """Resolve the dynamic component behind a workspace body or object."""
        import sapien
        actor = self.workspace_bodies.get(entity_id)
        if actor is None:
            actor = self.workspace_objects[entity_id][0]
        return actor.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)

    def body_state(self, entity_id: str) -> BodyState:
        """Read body velocity from CUDA instead of unsupported native CPU getters."""
        component = self._dynamic_component(entity_id)
        if component is None:
            return BodyState(self.entity_pose(entity_id), (0.0,) * 3, (0.0,) * 3, True)
        row = self._host["rigid"][component.gpu_index]
        return BodyState(self.entity_pose(entity_id), tuple(float(x) for x in row[7:10]),
                         tuple(float(x) for x in row[10:13]), False)

    def set_entity_pose(self, entity_id: str, pose: PoseState) -> None:
        """Teleport an articulation root or dynamic object using CUDA buffers."""
        a = self.workspace_articulations.get(entity_id)
        if a is not None:
            self._host["links"][a.gpu_index, 0] = (*pose.position, *pose.quaternion, 0, 0, 0, 0, 0, 0)
            self._host["qvel"][a.gpu_index] = 0
        else:
            component = self._dynamic_component(entity_id)
            if component is None:
                raise ValueError(f"Workspace entity '{entity_id}' is not dynamic")
            self._host["rigid"][component.gpu_index] = (*pose.position, *pose.quaternion, 0, 0, 0, 0, 0, 0)
        self._apply_state()

    def contacts(self) -> tuple[ContactState, ...]:
        """Return pairs with nonzero net contact impulse; penetration is unavailable."""
        if not self._has_stepped or self._contact_query is None:
            return ()
        if self._contact_cache is None:
            with self._wp.ScopedDevice(self._device):
                self._physics.gpu_query_contact_pair_impulses(self._contact_query)
                self._wp.synchronize_device(self._device)
                impulses = self._view(self._contact_query.cuda_impulses).numpy()
            self._contact_cache = tuple(
                ContactState(a[0], b[0], a[1], b[1], None)
                for (a, b), impulse in zip(self._contact_labels, impulses)
                if np.any(impulse != 0)
            )
        return self._contact_cache

    def close(self) -> None:
        """Release borrowed CUDA views before destroying the owning PhysX system."""
        self._contact_query = None
        self._buffers.clear()
        self._host.clear()
        self._gpu_ready = False
        self._pending_joint_positions.clear()
        self._initial_gpu_state = {}
        self._commands = self._control_indices = None
        self._contact_labels.clear()
        super().close()
        self._physics = None
