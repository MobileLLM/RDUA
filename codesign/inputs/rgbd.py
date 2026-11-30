"""Render task scenarios privately and export only calibrated sensor captures."""

from __future__ import annotations

from dataclasses import replace
import json
from random import Random
from typing import TYPE_CHECKING, Any

import numpy as np

from ..protocol.rgbd import camera_observation

if TYPE_CHECKING:
    from ..task_suite import TaskSuite


IMAGE_SIZE = 512


def enable_depth(workspace: Any) -> Any:
    """Enable every authored workspace depth camera at the experiment image size."""
    return replace(workspace, rendering=replace(workspace.rendering, cameras=tuple(
        replace(camera, depth=True, resolution=(IMAGE_SIZE, IMAGE_SIZE))
        for camera in workspace.rendering.cameras
    )))


class DepthCameraTask:
    """Host-only mixin that enables depth before the task scene is serialized."""

    def _create_runtime(self, sim_config: Any) -> Any:
        """Apply the sensor configuration without modifying benchmark source files."""
        self.workspace = enable_depth(self.workspace)
        return super()._create_runtime(sim_config)


def capture_scenario(suite: TaskSuite, source: Any, seed: int) -> dict[str, dict[str, Any]]:
    """Render a seeded robot-free task preview with the native simulation camera API."""
    from byorobotsim.envs.task._preview import compose_task_preview
    from byorobotsim.sim import SimulationConfig
    from byorobotsim.sim.core.document_validation import load_validated_document
    from byorobotsim.sim.core.robot import CompositeRobot, InertialSpec, PhysicalLink
    from byorobotsim.sim.core.workspace_library import resolve_workspace
    from byorobotsim.sim.engines.mujoco import MujocoEngine

    from ..task_suite import INPUT_ROOT

    workspace, _ = resolve_workspace(
        INPUT_ROOT / "workspace", suite._suite["workspace_type"],
        workspace_layout=suite.config.layout, workspace_style=suite.config.style, rng=Random(seed),
    )
    task = load_validated_document(source, schema_name="task.schema.yaml")
    workspace = enable_depth(compose_task_preview(workspace, task, source, seed=seed))
    # The engine requires an articulation. This body has mass but no visible or
    # collision geometry; no candidate robot is needed or inserted into the view.
    link = PhysicalLink("capture", "capture", "capture",
                        InertialSpec(1., (0., 0., 0.), (1., 0., 0., 1., 0., 1.)), (), ())
    robot = CompositeRobot("capture", None, 0.084, (link,), (), {}, "capture", {})
    engine = MujocoEngine()
    try:
        engine.serialize_robot(robot)
        engine.serialize_scene(workspace)
        runtime = engine.create_runtime(SimulationConfig(headless=True, graphics=True))
        return {camera: camera_observation(runtime.capture_camera(camera)) for camera in suite.cameras}
    finally:
        engine.close()


def prepare(suite: TaskSuite) -> None:
    """Export language goals, mount identifiers and RGB-D captures without scene documents."""
    from PIL import Image
    from byorobotsim.sim.core.document_validation import load_validated_document

    if not suite.cameras:
        raise ValueError("--input-type rgbd requires at least one authored workspace camera")
    root = suite.sandbox.public / "inputs"
    root.mkdir()
    manifest = {
        "input_type": "rgbd", "image_size": IMAGE_SIZE,
        "cameras": list(suite.cameras), "main_camera": suite.main_camera,
        "mount_ids": list(suite.mount_ids), "tasks": [],
        "conventions": {
            "depth": "axial metres; zero is invalid",
            "optical_axes": "x right, y down, z forward; integer pixel centres",
            "camera_to_world": "4x4 transform from optical coordinates to world metres",
        },
    }
    for source in suite._task_paths:
        document = load_validated_document(source, schema_name="task.schema.yaml")
        task = {"task_id": source.stem, "instruction": document["language"]["canonical"], "captures": []}
        for seed in suite.config.trial_seeds:
            for camera, frame in capture_scenario(suite, source, seed).items():
                relative = f"tasks/{source.stem}/seed_{seed}/{camera}"
                destination = root / relative
                destination.mkdir(parents=True)
                Image.fromarray(frame["rgb"]).save(destination / "rgb.png")
                np.save(destination / "depth.npy", frame["depth_m"], allow_pickle=False)
                calibration = {key: value.tolist() if isinstance(value, np.ndarray) else value
                               for key, value in frame.items() if key not in {"rgb", "depth_m", "valid_depth"}}
                (destination / "calibration.json").write_text(
                    json.dumps(calibration, allow_nan=False, indent=2) + "\n", encoding="utf-8",
                )
                depth, valid = frame["depth_m"], frame["valid_depth"]
                preview = np.zeros(depth.shape, dtype=np.uint8)
                if valid.any():
                    low, high = float(depth[valid].min()), float(depth[valid].max())
                    preview[valid] = 255 - np.clip((depth[valid] - low) / max(high - low, 1e-6) * 254, 0, 254).astype(np.uint8)
                Image.fromarray(preview).save(destination / "depth_preview.png")
                task["captures"].append({"seed": seed, "camera": camera, "directory": relative})
        manifest["tasks"].append(task)
    (root / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
