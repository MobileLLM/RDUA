"""Render benchmark illustration assets through the production MuJoCo loaders."""

from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from PIL import Image

from byorobotsim.envs import list_available_modules
from byorobotsim.envs.task._preview import compose_task_preview
from byorobotsim.sim import CompositeRobot, RobotSpec
from byorobotsim.sim.core.document_validation import load_validated_document
from byorobotsim.sim.core.workspace_library import resolve_workspace
from byorobotsim.sim.engines.base.naming import scene_camera
from byorobotsim.sim.engines.mujoco.serializer_robot import serialize_robot
from examples.viewer.view_scene import build_scene
from tools.catalogue.catalog import ROOT, TASK_ROOT, WORKSPACE_ROOT, discover_catalogue
from tools.catalogue.robot_designs import discover_designs
from tools.catalogue.scenes import build_robot_scene


DEFAULT_OUTPUT = ROOT / "docs/figures/benchmark"
EXAMPLES = (
    ("01_door", "suite01-easy-1", "open_door", "Open the door"),
    ("06_parallel_shelves", "suite06-medium-2", "move_blue_can_to_left_level_2_shelf", "Move a can between shelves"),
    ("08_machine_tending", "suite08-hard-3", "open_bottom_drawer_load_green", "Open drawer, then load battery"),
)


def save_rgb(model: mujoco.MjModel, data: mujoco.MjData, camera_id: str, path: Path,
             width: int, height: int) -> None:
    """Render a clean authored camera without region or collision overlays."""
    path.parent.mkdir(parents=True, exist_ok=True)
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, width)
    model.vis.global_.offheight = max(model.vis.global_.offheight, height)
    options = mujoco.MjvOption()
    options.geomgroup[3:] = 0
    with mujoco.Renderer(model, width=width, height=height) as renderer:
        renderer.update_scene(data, camera=camera_id, scene_option=options)
        Image.fromarray(renderer.render()).save(path)


def render_workspace(entry: dict, layout: str, style: str, output: Path, width: int,
                     task: dict | None = None, design: dict | None = None) -> dict:
    """Render every camera using authored geometry and initial articulation states."""
    workspace, _ = resolve_workspace(WORKSPACE_ROOT, entry["workspace_type"],
                                     workspace_layout=layout, workspace_style=style)
    sources = [WORKSPACE_ROOT / entry["id"] / "layouts" / f"{layout}.yaml",
               WORKSPACE_ROOT / entry["id"] / "styles" / f"{style}.yaml"]
    if task:
        source = TASK_ROOT / task["suite"] / task["source"]
        document = load_validated_document(source, schema_name="task.schema.yaml")
        workspace = compose_task_preview(workspace, document, source)
        sources.append(source)
    cameras = workspace.rendering.cameras
    sizes = [(width, round(width * c.resolution[1] / c.resolution[0])) for c in cameras]
    if design:
        model, data, _ = build_robot_scene(workspace, design)
        sources.extend(sorted(Path(design["directory"]).glob("*.yaml")))
    else:
        model, data = build_scene(workspace, width, max(height for _, height in sizes))
    paths = []
    for camera, (camera_width, camera_height) in zip(cameras, sizes):
        stem = f"{entry['id']}_{layout}_{style}"
        if task:
            stem += f"_{task['suite']}_{task['id']}"
        if design:
            stem += "_mounted_robot"
        path = output / "assets" / f"{stem}_{camera.id}.png"
        save_rgb(model, data, scene_camera(camera.id), path, camera_width, camera_height)
        paths.append({"camera": camera.id, "main": camera.id == workspace.rendering.main_camera_id,
                      "image": str(path.relative_to(output)), "size": [camera_width, camera_height]})
    print(f"Rendered {entry['id']}/{layout}/{task['id'] if task else 'workspace'}: {len(paths)} cameras", flush=True)
    return {"workspace": entry["id"], "layout": layout, "style": style,
            "task": task and f"{task['suite']}/{task['id']}", "cameras": paths,
            "sources": [str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path) for path in sources]}


def render_module(document: dict, identifier: str, output: Path, *, isolate_tool: bool = False) -> dict:
    """Render exact resolved module meshes on a transparent background using segmentation."""
    spec = RobotSpec.from_spec(identifier, document)
    robot = CompositeRobot.from_spec(spec)
    tree = ET.fromstring(serialize_robot(robot).xml)
    world = tree.find("worldbody")
    world.remove(world.find("geom[@name='ground']"))
    tree.find("visual/global").set("offwidth", "1000")
    tree.find("visual/global").set("offheight", "800")
    tree.find("visual/headlight").set("ambient", ".55 .55 .55")
    for body in world.iter("body"):
        for joint in list(body.findall("freejoint")):
            body.remove(joint)
    model = mujoco.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"))
    data = mujoco.MjData(model)
    for name, value in spec.initial_pose_rad.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    for control in robot.gripper_controls.values():
        for name, value in control.open_targets.items():
            data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_forward(model, data)
    selected = []
    vertices = []
    for index in range(model.ngeom):
        name = model.geom(index).name or ""
        visible = model.geom_rgba[index, 3] > 0 and (not isolate_tool or name.startswith("end_effector"))
        model.geom_group[index] = 0 if visible else 5
        if not visible:
            continue
        selected.append(index)
        mesh = model.geom_dataid[index]
        if model.geom_type[index] == mujoco.mjtGeom.mjGEOM_MESH:
            start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            points = model.mesh_vert[start:start + count]
            vertices.extend(points @ data.geom_xmat[index].reshape(3, 3).T + data.geom_xpos[index])
    bounds = np.array(vertices)
    center = (bounds.min(axis=0) + bounds.max(axis=0)) / 2
    radius = np.linalg.norm(bounds.max(axis=0) - bounds.min(axis=0)) / 2
    direction = np.array([1.0, -1.8, 1.0])
    direction /= np.linalg.norm(direction)
    position = center + direction * max(radius, .05) * 3.2
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = center
    camera.distance = np.linalg.norm(position - center)
    camera.azimuth = np.degrees(np.arctan2(direction[1], direction[0]))
    camera.elevation = -np.degrees(np.arcsin(direction[2]))
    options = mujoco.MjvOption()
    options.geomgroup[5] = 0
    with mujoco.Renderer(model, width=1000, height=800) as renderer:
        renderer.update_scene(data, camera=camera, scene_option=options)
        rgb = renderer.render().copy()
        renderer.enable_segmentation_rendering()
        segments = renderer.render()
    mask = (segments[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & np.isin(segments[:, :, 0], selected)
    if mask.sum() < 100:
        raise RuntimeError(f"No visible geometry in {identifier}")
    rgba = np.dstack((rgb, mask.astype(np.uint8) * 255))
    picture = Image.fromarray(rgba)
    picture = picture.crop(picture.getbbox())
    path = output / "assets" / f"{identifier}.png"
    picture.save(path)
    source = output / "designs" / f"{identifier}.yaml"
    import yaml
    source.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    print(f"Rendered production geometry: {identifier}", flush=True)
    return {"id": identifier, "image": str(path.relative_to(output)),
            "document": str(source.relative_to(output)), "visible_geometry_pixels": int(mask.sum())}


def main() -> None:
    """Render all workspace variants, representative tasks, modules and a saved design."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--width", type=int, default=1200)
    args = parser.parse_args()
    output = args.output.resolve()
    (output / "assets").mkdir(parents=True, exist_ok=True)
    (output / "designs").mkdir(exist_ok=True)
    catalogue = discover_catalogue()
    if catalogue["errors"]:
        raise RuntimeError(catalogue["errors"])
    manifest = {"renderer": f"MuJoCo {mujoco.__version__}", "render_mode": "authored initial state; no physics rollout",
                "workspace_count": len(catalogue["workspaces"]), "suite_count": catalogue["suite_count"],
                "task_count": catalogue["task_count"],
                "difficulty_tasks": dict(Counter(t["difficulty"] for w in catalogue["workspaces"] for t in w["tasks"])),
                "difficulty_suites": dict(Counter(s["difficulty"] for w in catalogue["workspaces"] for s in w["suites"])),
                "module_metadata": list_available_modules(), "workspaces": catalogue["workspaces"],
                "workspace_renders": [], "task_renders": [], "module_renders": [], "failures": []}
    for entry in catalogue["workspaces"]:
        for layout, styles in entry["compatible_styles"].items():
            for style in styles:
                manifest["workspace_renders"].append(render_workspace(entry, layout, style, output, args.width))
    for workspace_id, suite_id, task_id, caption in EXAMPLES:
        entry = next(w for w in catalogue["workspaces"] if w["id"] == workspace_id)
        task = next(t for t in entry["tasks"] if t["suite"] == suite_id and t["id"] == task_id)
        result = render_workspace(entry, "layout01", "style01", output, args.width, task)
        result.update(caption=caption, difficulty=task["difficulty"], instruction=task["language"]["canonical"])
        manifest["task_renders"].append(result)
    base = {"schema_version": "6.0", "grid_unit": .01, "root_module": "part", "connections": []}
    for identifier, module in (
        ("arm_3x1x1", {"id": "part", "type": "arm", "size_units": [3, 1, 1]}),
        *((f"joint_{profile}", {"id": "part", "type": "joint", "profile": profile, "rotation_face": "+z"})
          for profile in ("cybergear", "robstride03", "passive")),
    ):
        manifest["module_renders"].append(render_module(dict(base, modules=[module]), identifier, output))
    for profile in ("parallel_gripper", "polish_pad", "driller"):
        document = dict(base, modules=[{"id": "part", "type": "arm", "size_units": [1, 1, 1]},
                                      {"id": "end_effector", "type": "tool", "profile": profile, "mount_face": "-z"}],
                        connections=[{"a": "part:+z", "b": "end_effector:-z"}])
        manifest["module_renders"].append(render_module(document, f"tool_{profile}", output, isolate_tool=True))
    document = load_validated_document(ROOT / "byorobotsim/envs/robot/tool_parallel_gripper.yaml",
                                       schema_name="robot.embodiment.schema.yaml")
    manifest["module_renders"].append(render_module(document, "bundled_robot", output))
    discover_designs(catalogue)
    entry = catalogue["workspaces"][0]
    design = next(d for d in entry["robot_designs"] if d["kind"] == "robots" and d["layout"] == "layout01")
    task = next(t for t in entry["tasks"] if t["id"] == "open_door")
    manifest["saved_design"] = dict(design)
    manifest["saved_design_render"] = render_workspace(entry, "layout01", "style01", output, args.width, task, design)
    source_root = Path(design["directory"])
    saved_robot = load_validated_document(source_root / "robot_1.yaml", schema_name="robot.embodiment.schema.yaml")
    manifest["module_renders"].append(render_module(saved_robot, "saved_robot", output))
    import shutil
    for source in sorted(source_root.glob("*.yaml")):
        shutil.copy2(source, output / "designs" / source.name)
    manifest["file_sha256"] = {str(path.relative_to(output)): hashlib.sha256(path.read_bytes()).hexdigest()
                                for folder in ("assets", "designs") for path in sorted((output / folder).glob("*"))}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Finished: {len(manifest['workspace_renders'])} workspace variants, {len(manifest['module_renders'])} module views", flush=True)


if __name__ == "__main__":
    main()
