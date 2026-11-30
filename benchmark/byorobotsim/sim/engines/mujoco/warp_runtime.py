"""CUDA physics with MuJoCo Warp and a host mirror for the public runtime API."""

from __future__ import annotations

from typing import Any, Mapping

import numpy as np

from ..base import PoseState, RobotDescriptionArtifact, SceneDescriptionArtifact, SimulationConfig
from ...core import CompositeRobot
from .runtime import MujocoRuntime


def _make_overflow_kernel(wp: Any) -> Any:
    """Latch any intermediate substep overflow until the control interval ends."""
    @wp.kernel
    def check(nacon: wp.array(dtype=wp.int32), nefc: wp.array(dtype=wp.int32),
              flag: wp.array(dtype=wp.int32), max_contacts: int, max_constraints: int):
        i = wp.tid()
        if nacon[i] > max_contacts or nefc[i] > max_constraints:
            flag[i] = 1
    return check


class MujocoWarpRuntime(MujocoRuntime):
    """Keep physics on CUDA and download observations once per control interval."""

    def __init__(self, robot: CompositeRobot, artifact: RobotDescriptionArtifact | SceneDescriptionArtifact,
                 config: SimulationConfig) -> None:
        """Validate CUDA dependencies before allocating the native model."""
        try:
            import warp as wp
            import mujoco_warp as mjw
        except ImportError as exc:
            raise RuntimeError("CUDA MuJoCo requires the 'cuda' extra: uv sync --extra cuda") from exc
        self._wp, self._mjw = wp, mjw
        wp.init()
        try:
            self._device = wp.get_device(config.simulation_device)
        except Exception as exc:
            raise RuntimeError(f"CUDA device unavailable: {config.simulation_device}") from exc
        if not self._device.is_cuda:
            raise ValueError("MuJoCo Warp requires a CUDA device")
        self._gpu_model = self._gpu_data = None
        self._step_graph = None
        self._overflow = None
        self._overflowed = False
        self._check_overflow = _make_overflow_kernel(wp)
        self._state_dirty = True
        super().__init__(robot, artifact, config)
        try:
            self._apply_torque_control()
            with wp.ScopedDevice(self._device):
                self._gpu_model = mjw.put_model(self.model)
                self._overflow = wp.zeros(1, dtype=wp.int32)
        except Exception:
            self.close()
            raise

    def _upload_state(self) -> None:
        """Rebuild GPU data after reset or an explicit host-side state edit."""
        self._step_graph = None
        self._gpu_data = self._mjw.put_data(
            self.model, self.data, nworld=1,
            nconmax=self.config.cuda_max_contacts, njmax=self.config.cuda_max_constraints,
        )
        self._state_dirty = False

    def _upload_controls(self) -> None:
        """Upload commands and PD coefficients once, not on every physics substep."""
        self._apply_torque_control()
        for name in ("actuator_gainprm", "actuator_biasprm", "actuator_biastype", "actuator_ctrllimited"):
            target = getattr(self._gpu_model, name)
            source = getattr(self.model, name)
            if name in {"actuator_gainprm", "actuator_biasprm"}:
                source = source[np.newaxis, ...]
            target.assign(source)
        self._gpu_data.ctrl.assign(self.data.ctrl[np.newaxis, :])

    def step(self, steps: int = 1) -> None:
        """Replay a CUDA graph, then refresh the CPU observation/rendering mirror."""
        if steps < 1:
            return
        if self._overflowed:
            raise RuntimeError("Reset the MuJoCo Warp runtime after a buffer overflow")
        wp, mjw = self._wp, self._mjw
        with wp.ScopedDevice(self._device):
            if self._state_dirty:
                self._upload_state()
            self._upload_controls()
            self._overflow.zero_()
            if self._step_graph is None:
                # Capture does not advance state. Warp compiles kernels on first capture.
                with wp.ScopedCapture() as capture:
                    mjw.step(self._gpu_model, self._gpu_data)
                    wp.launch(self._check_overflow, dim=1, inputs=[
                        self._gpu_data.nacon, self._gpu_data.nefc, self._overflow,
                        self._gpu_data.naconmax, self._gpu_data.njmax,
                    ])
                self._step_graph = capture.graph
            for _ in range(steps):
                wp.capture_launch(self._step_graph)
            wp.synchronize_device(self._device)
            if int(self._overflow.numpy()[0]):
                self._overflowed = True
                raise RuntimeError("MuJoCo Warp buffer overflow; increase cuda_max_contacts/cuda_max_constraints")
            mjw.get_data_into(self.data, self.model, self._gpu_data)
        # The public clock stays double precision even though Warp state is float32.
        self._time += steps * self._timestep
        self._delay_viewer(self._viewer_controller.sync(), steps=steps)

    def reset(self) -> None:
        """Reset host state and invalidate the GPU state and its captured graph."""
        super().reset()
        self._overflowed = False
        self._state_dirty = True

    def set_joint_pose(self, targets_rad: Mapping[str, float]) -> None:
        """Apply a pose on the host and upload it before the next CUDA step."""
        super().set_joint_pose(targets_rad)
        self._state_dirty = True

    def set_entity_pose(self, entity_id: str, pose: PoseState) -> None:
        """Teleport an object in both the observation mirror and next GPU state."""
        super().set_entity_pose(entity_id, pose)
        self._state_dirty = True

    def set_articulation_joint_positions(self, articulation_id: str, positions_rad: Mapping[str, float]) -> None:
        """Set workspace joints and invalidate the GPU state before stepping."""
        super().set_articulation_joint_positions(articulation_id, positions_rad)
        self._state_dirty = True

    def close(self) -> None:
        """Release captured graphs before their referenced device allocations."""
        self._step_graph = None
        self._gpu_data = self._gpu_model = self._overflow = None
        super().close()
