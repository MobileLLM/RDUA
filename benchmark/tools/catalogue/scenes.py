"""Compile authored scenes, render MuJoCo previews, and embed native Viser views."""

from __future__ import annotations

import hashlib
import json
import os
import sys
from contextlib import ExitStack
from pathlib import Path
from typing import Any

# Select an offscreen backend before importing any MuJoCo-dependent modules.
_configured_gl = os.environ.get("MUJOCO_GL", "").strip().rstrip("\\").strip().lower()
_valid_gl_backends = {"glfw"}
_default_gl = "glfw"
if sys.platform == "darwin":
    _valid_gl_backends.add("cgl")
    _default_gl = "cgl"
elif sys.platform.startswith("linux"):
    _valid_gl_backends.update(("egl", "osmesa", "glx"))
    if not os.environ.get("DISPLAY"):
        _default_gl = "egl"
elif sys.platform == "win32":
    _valid_gl_backends.add("wgl")
os.environ["MUJOCO_GL"] = _configured_gl if _configured_gl in _valid_gl_backends else _default_gl

from .catalog import ROOT, TASK_ROOT, WORKSPACE_ROOT, preview_location, yaml_sources
from .robot_designs import design_directory


CACHE_ROOT = ROOT / "runs/catalogue"


def source_stamp(entry: dict, layout: str, style: str, task: dict | None, width: int,
                 *, design: dict | None = None) -> str:
    """Invalidate cached renders when package assets, scene code, or dimensions change."""
    paths = [Path(__file__), Path(__file__).with_name("catalog.py")]
    paths.extend((ROOT / "byorobotsim/sim").rglob("*.py"))
    packages = [WORKSPACE_ROOT / entry["id"]]
    if task:
        packages.extend(TASK_ROOT / suite["id"] for suite in entry["suites"])
    if design:
        paths.append(Path(__file__).with_name("robot_designs.py"))
        paths.extend(yaml_sources(design_directory(design)))
        paths.extend((ROOT / "byorobotsim/schemas").glob("*.yaml"))
        packages.append(ROOT / "byorobotsim/tool_profiles")
    else:
        paths.append(ROOT / "examples/viewer/view_scene.py")
        paths.extend(TASK_ROOT.glob("*.py"))
    for package in packages:
        paths.extend(path for path in package.rglob("*") if path.is_file()
                     and not {"preview", "__pycache__", "references"}.intersection(path.relative_to(package).parts)
                     and path.suffix not in {".md", ".pyc"})
    digest = hashlib.sha256(f"{layout}/{style}/{task and task['id']}/{width}".encode())
    for path in sorted(set(paths)):
        stat = path.stat()
        digest.update(f"{path.resolve()}:{stat.st_mtime_ns}:{stat.st_size}".encode())
    return digest.hexdigest()[:20]


def artifact_directory(entry: dict, layout: str, style: str, task: dict | None, design: dict | None) -> Path:
    """Give each workspace, task, and robot design its own render cache."""
    directory = CACHE_ROOT / entry["id"] / layout / style
    if design:
        source = hashlib.sha256(str(design_directory(design).resolve()).encode()).hexdigest()[:12]
        return directory / design.get("kind", "robots") / design["suite"] / design["id"] / source
    return directory / (f"{task['suite']}--{task['id']}" if task else "workspace")


def build_robot_scene(workspace: Any, design: dict) -> tuple[Any, Any, list[dict[str, Any]]]:
    """Compile mounted robots and describe their yaw-adjusted support frames."""
    from byorobotsim.sim.core import CompositeRobot, RobotSpec, load_embodiment, load_robot_mounts
    from byorobotsim.sim.core.document_validation import load_validated_document
    from byorobotsim.sim.core.mount_initialization import solve_mount_pose
    from byorobotsim.sim.core.spatial import quat_from_axis_angle, quat_mul
    from byorobotsim.sim.engines.base import SimulationConfig
    from byorobotsim.sim.engines.mujoco.engine import MujocoEngine
    from byorobotsim.sim.gym.composition import compose_robots
    from byorobotsim.sim.gym.task import _initial_pose

    directory = design_directory(design)
    manifest = load_validated_document(directory / "mount.yaml", schema_name="robot.mount.schema.yaml")
    robots, mounts, poses = {}, {}, {}
    specs = {}
    mount_info = []

    for instance, config in manifest["robots"].items():
        hardware_id = config["robot"]
        imported = design.get("kind") in {"franka", "adaptive-franka", "ur5"}
        if imported:
            if hardware_id != "robot":
                raise ValueError(f"Unknown imported robot hardware key {hardware_id!r}; expected 'robot'")
            stem = "robot"
        else:
            stem = "robot_1" if hardware_id == "robot" else hardware_id
            if not stem.startswith("robot_") or not stem.removeprefix("robot_").isdigit():
                raise ValueError(f"Unknown robot hardware key {hardware_id!r}; expected a numbered robot file")
        if stem not in specs:
            path = directory / f"{stem}.yaml"
            specs[stem] = load_embodiment(path) if imported else RobotSpec.from_yaml(path)
        spec = specs[stem]
        robot = spec.robot if imported else CompositeRobot.from_spec(spec)
        robots[instance] = robot
        mounts[instance] = load_robot_mounts(robot, workspace, config["mounts"])
        poses[instance] = _initial_pose(robot, spec.initial_pose_rad, config.get("initial_pose_rad", {}))
        for (binding_id, declaration), binding in zip(config["mounts"].items(), mounts[instance]):
            position, rotation = workspace.frame_world_pose(binding.workspace_frame)
            # Apply the validated yaw in support-local coordinates, as the mount solver does.
            rotation = quat_mul(rotation, quat_from_axis_angle((0, 0, 1), binding.twist_rad))
            mount_info.append({"id": binding_id, "robot": instance, "mount": declaration["mount"],
                               "role": binding.role, "robot_frame": declaration.get("robot_frame"),
                               "robot_face": declaration.get("robot_face"), "mount_yaw": binding.twist_rad,
                               "position": list(position), "wxyz": list(rotation)})

    robot, bindings, pose, _ = compose_robots(robots, workspace, mounts, poses)
    pose = solve_mount_pose(robot, workspace, bindings, pose)
    engine = MujocoEngine()
    try:
        engine.serialize_robot(robot)
        engine.serialize_scene(workspace, mounts=bindings)
        runtime = engine.create_runtime(SimulationConfig(headless=True))
        runtime.set_joint_pose(pose.positions_rad)
        return runtime.model, runtime.data, mount_info
    finally:
        engine.close()


class SceneBuilder:
    """Own Viser serialization and keep native rendering on one worker thread."""

    def __init__(self, width: int = 960) -> None:
        """Store the camera preview width and defer expensive imports until requested."""
        self.width = width
        self.server: Any = None

    def cached(self, entry: dict, layout: str, style: str, task: dict | None = None,
               *, include_viewer: bool = True, design: dict | None = None) -> dict[str, Any] | None:
        """Read current artifacts without importing native modules or entering the render queue."""
        directory = artifact_directory(entry, layout, style, task, design)
        try:
            result = json.loads((directory / "manifest.json").read_text())
            if result["stamp"] != source_stamp(entry, layout, style, task, self.width, design=design):
                return None
            if not all((ROOT / camera["path"]).is_file() for camera in result["cameras"]):
                return None
            if include_viewer and not (result.get("viewer") and (directory / "scene.html").is_file()):
                return None
            return result
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def build(self, entry: dict, layout: str, style: str, task: dict | None = None,
              *, force: bool = False, include_viewer: bool = True, design: dict | None = None) -> dict[str, Any]:
        """Export the selected scene and render camera previews for workspace and task views."""
        cached = None if force else self.cached(entry, layout, style, task, include_viewer=False, design=design)
        directory = artifact_directory(entry, layout, style, task, design)
        scene_path = directory / "scene.html"
        if cached and (not include_viewer or (cached.get("viewer") and scene_path.is_file())):
            return cached

        import mujoco
        from byorobotsim.sim.core.workspace_library import resolve_workspace
        from byorobotsim.sim.engines.base.naming import scene_camera

        stamp = source_stamp(entry, layout, style, task, self.width, design=design)
        directory.mkdir(parents=True, exist_ok=True)
        manifest_path = directory / "manifest.json"

        workspace, _ = resolve_workspace(WORKSPACE_ROOT, entry["workspace_type"],
                                         workspace_layout=layout, workspace_style=style)
        if task:
            from byorobotsim.envs.task._preview import compose_task_preview
            from byorobotsim.sim.core.document_validation import load_validated_document

            task_path = TASK_ROOT / task["suite"] / task["source"]
            document = load_validated_document(task_path, schema_name="task.schema.yaml")
            workspace = compose_task_preview(workspace, document, task_path)
        cameras = workspace.rendering.cameras
        robot_mounts = []
        if design:
            model, data, robot_mounts = build_robot_scene(workspace, design)
        else:
            from examples.viewer.view_scene import build_scene

            dimensions = [(self.width, max(1, round(self.width * camera.resolution[1] / camera.resolution[0])))
                          for camera in cameras]
            max_height = max((height for _, height in dimensions), default=self.width)
            model, data = build_scene(workspace, self.width, max_height)
        camera_info = cached["cameras"] if cached else []
        if cached is None and design is None:
            from PIL import Image

            options = mujoco.MjvOption()
            options.geomgroup[3:] = 0
            # Cameras with the same dimensions can share one OpenGL context.
            with ExitStack() as contexts:
                renderers = {}
                for camera, (width, height) in zip(cameras, dimensions):
                    if (width, height) not in renderers:
                        renderers[width, height] = contexts.enter_context(mujoco.Renderer(model, height=height, width=width))
                    renderer = renderers[width, height]
                    path, url = preview_location(entry, layout, style, camera.id, task)
                    path.parent.mkdir(parents=True, exist_ok=True)
                    renderer.update_scene(data, camera=scene_camera(camera.id), scene_option=options)
                    pixels = renderer.render()
                    temporary = path.with_suffix(".tmp.png")
                    Image.fromarray(pixels).save(temporary)
                    temporary.replace(path)
                    camera_info.append({"id": camera.id, "url": f"{url}?v={stamp}", "path": str(path.relative_to(ROOT)),
                                        "resolution": list(camera.resolution), "preview_resolution": [width, height],
                                        "main": camera.id == workspace.rendering.main_camera_id})

        regions = []
        mounts = []
        for region in workspace.regions.values():
            position, rotation = workspace.frame_world_pose(region.frame)
            regions.append({"id": region.id, "position": list(position), "wxyz": list(rotation),
                            "size": list(region.size_m), "kind": region.kind, "allows": sorted(region.allows)})
        for mount in workspace.mounts.values():
            position, rotation = workspace.frame_world_pose(mount.frame)
            mounts.append({"id": mount.id, "position": list(position), "wxyz": list(rotation)})

        if include_viewer:
            import viser
            from mjviser import ViserMujocoScene

            if self.server is None:
                self.server = viser.ViserServer(host="127.0.0.1", port=0, verbose=False)
            server = self.server
            server.scene.reset()
            server.scene.set_up_direction("+z")
            server.scene.world_axes.visible = False
            server.gui.configure_theme(dark_mode=False, show_logo=False, show_share_button=False)
            visible_groups = [True, True, True, False, False, False]
            geom_alpha = model.geom_rgba[:, 3].copy()
            try:
                # mjviser's flat-color GLBs lack a blend material. Render untextured
                # translucent boxes (such as glass panes) with native Viser opacity.
                for geom_id, group in enumerate(model.geom_group):
                    if not 0 <= group < len(visible_groups) or not visible_groups[group]:
                        continue
                    if geom_alpha[geom_id] == 0 or model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_BOX:
                        continue
                    mat_id = model.geom_matid[geom_id]
                    if mat_id >= 0 and (model.mat_texid[mat_id] >= 0).any():
                        continue
                    rgba = model.mat_rgba[mat_id] if mat_id >= 0 else model.geom_rgba[geom_id]
                    opacity = float(rgba[3])
                    if opacity >= 1:
                        continue
                    if opacity > 0:
                        name = model.geom(geom_id).name or f"geom_{geom_id}"
                        rotation = viser.transforms.SO3.from_matrix(data.geom_xmat[geom_id].reshape(3, 3))
                        server.scene.add_box(f"/translucent/{name}", color=rgba[:3], opacity=opacity,
                                             dimensions=2 * model.geom_size[geom_id], position=data.geom_xpos[geom_id],
                                             wxyz=rotation.wxyz, cast_shadow=False, receive_shadow=False)
                    # Exclude the same box from mjviser's opaque mesh batch during construction.
                    model.geom_rgba[geom_id, 3] = 0
                view = ViserMujocoScene(server, model, num_envs=1)
            finally:
                model.geom_rgba[:, 3] = geom_alpha
            view.geom_groups_visible = visible_groups
            # Keep geometry in authored world coordinates so overlays and fixed cameras align.
            view.camera_tracking_enabled = False
            view.update_from_mjdata(data)
            # Use the compiled camera so parented and task-initialized poses agree with the PNGs.
            main = workspace.rendering.main_camera or (cameras[0] if cameras else None)
            if main:
                camera_id = model.camera(scene_camera(main.id)).id
                position = data.cam_xpos[camera_id]
                rotation = data.cam_xmat[camera_id].reshape(3, 3)
                server.initial_camera.position = tuple(position)
                server.initial_camera.look_at = tuple(position - rotation[:, 2] * 2.0)
                server.initial_camera.up = tuple(rotation[:, 1])
                server.initial_camera.fov = main.vertical_fov_rad
                server.initial_camera.near = main.near_m
                server.initial_camera.far = main.far_m
            else:
                center = model.stat.center
                extent = max(float(model.stat.extent), 1.0)
                server.initial_camera.position = tuple(center[axis] + extent * offset
                                                       for axis, offset in enumerate((1, -1, .7)))
                server.initial_camera.look_at = tuple(center)
                server.initial_camera.up = (0, 0, 1)
                server.initial_camera.fov = 1.0
                server.initial_camera.near = .01
                server.initial_camera.far = extent * 10
            for region in regions:
                name = f"/annotations/regions/{region['id']}"
                server.scene.add_box(name, color=(36, 164, 124), dimensions=(*region["size"][:2], max(.004, region["size"][2])),
                                     position=region["position"], wxyz=region["wxyz"], opacity=.22, cast_shadow=False)
                server.scene.add_label(f"{name}/label", region["id"], position=(0, 0, max(.025, region["size"][2] / 2)))
            for mount in mounts:
                name = f"/annotations/mounts/{mount['id']}"
                server.scene.add_frame(name, position=mount["position"], wxyz=mount["wxyz"],
                                       axes_length=.16, axes_radius=.004, origin_radius=.008)
                server.scene.add_label(f"{name}/label", mount["id"], position=(0, 0, .19))
            html = server.get_scene_serializer().as_html(dark_mode=False)
            temporary_scene = scene_path.with_suffix(".tmp.html")
            temporary_scene.write_text(html, encoding="utf-8")
            temporary_scene.replace(scene_path)

        result = {"stamp": stamp, "workspace": entry["id"], "layout": layout, "style": style,
                  "task": f"{task['suite']}/{task['id']}" if task else None,
                  "viewer": f"/scenes/{scene_path.relative_to(CACHE_ROOT)}?v={stamp}" if include_viewer else None,
                  "cameras": camera_info, "regions": regions, "mounts": mounts, "robot_mounts": robot_mounts}
        # A render-only refresh must never leave a stale embedded scene marked current.
        if not include_viewer:
            scene_path.unlink(missing_ok=True)
        temporary_manifest = manifest_path.with_suffix(".tmp.json")
        temporary_manifest.write_text(json.dumps(result, indent=2), encoding="utf-8")
        temporary_manifest.replace(manifest_path)
        return result

    def close(self) -> None:
        """Release the internal serializer server after pending work has finished."""
        if self.server is not None:
            self.server.stop()
            self.server = None
