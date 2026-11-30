"""Browse task and workspace scenes in a TUI with fullscreen interactive previews.

Run without arguments to choose a scene, or use --suite/--task or --workspace
with optional --layout/--style to start with a particular scene selected.

vglrun -d egl0 uv run python benchmark/examples/viewer/view_scene.py
"""

from __future__ import annotations

import argparse
import ctypes
from ctypes.util import find_library
import json
import os
import queue
import signal
import subprocess
import sys
import tempfile
import time
import warnings
from dataclasses import dataclass
from pathlib import Path
from random import Random
from threading import Lock
from types import SimpleNamespace
from typing import Any

import yaml
from textual import work
from textual.app import App, ComposeResult
from textual.containers import Horizontal, Vertical
from textual.widgets import Button, Footer, Header, Select, Static, Switch

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from byorobotsim.sim.core.document_validation import load_validated_document
from byorobotsim.sim.core.workspace import NormalizedObjectAsset, Workspace, WorkspaceObject
from byorobotsim.sim.core.workspace_library import WorkspaceSelection, load_workspace_file, resolve_workspace
from byorobotsim.sim.engines.base.naming import scene_camera, workspace_articulation, workspace_object
from byorobotsim.envs.task._preview import compose_task_preview


TASK_ROOT = ROOT / "byorobotsim" / "envs" / "task"
WORKSPACE_ROOT = ROOT / "byorobotsim" / "envs" / "workspace"


@dataclass(frozen=True)
class WorkspaceJoint:
    """Identify one configured workspace joint and its authored initial position."""

    label: str
    native_name: str
    initial_position: float


def load_workspace(layout: Path, style: Path) -> Workspace:
    """Compose explicit YAML paths through the standard validated workspace loader."""
    document = {
        "schema_version": "1.0", "id": "mount_frame_preview",
        "layout": str(layout.resolve()), "style": str(style.resolve()),
    }
    with tempfile.TemporaryDirectory(prefix="workspace-preview-") as directory:
        path = Path(directory) / "workspace.yaml"
        path.write_text(json.dumps(document), encoding="utf-8")
        return load_workspace_file(path)


def resolve_workspace_paths(workspace_id: str, layout_id: str, style_id: str) -> tuple[Path, Path]:
    """Resolve named layout and style documents from one workspace library."""
    identifiers = {
        "workspace ID": workspace_id,
        "layout ID": layout_id,
        "style ID": style_id,
    }
    for label, identifier in identifiers.items():
        if Path(identifier).name != identifier or Path(identifier).suffix:
            raise ValueError(f"{label.capitalize()} must be a bare identifier, not a path: {identifier!r}")
    workspace_root = WORKSPACE_ROOT / workspace_id
    layout_path = workspace_root / "layouts" / f"{layout_id}.yaml"
    style_path = workspace_root / "styles" / f"{style_id}.yaml"
    for label, path in (("Workspace", workspace_root), ("Layout", layout_path), ("Style", style_path)):
        if not path.exists():
            raise ValueError(f"{label} not found: {path.relative_to(ROOT)}")
    return layout_path, style_path


def workspace_joints(workspace: Workspace) -> list[WorkspaceJoint]:
    """Return every explicitly configured joint on a workspace fixture or object."""
    joints: list[WorkspaceJoint] = []
    items = [
        (item.id, item, workspace_object if isinstance(item.source, NormalizedObjectAsset) else workspace_articulation)
        for item in workspace.fixture_articulations.values()
    ]
    items.extend((item.id, item, workspace_object) for item in workspace.all_objects.values()
                 if isinstance(item, WorkspaceObject))
    for item_id, item, native_name in items:
        joints.extend(
            WorkspaceJoint(f"{item_id}.{joint_id}", native_name(item_id, joint_id), position)
            for joint_id, position in item.initial_joint_positions.items()
        )
    return joints


def build_scene(
    workspace: Workspace, width: int, height: int, *, joint_control_kp: float = 0.0,
) -> tuple[Any, Any]:
    """Compile workspace geometry and restore authored joints with an optional control gain."""
    import mujoco

    from byorobotsim.sim.engines.mujoco import serializer_scene as serializer

    ambient = " ".join(str(value) for value in workspace.rendering.ambient)
    lines = [
        '<mujoco><compiler angle="radian" balanceinertia="true" '
        'boundmass="0.0001" boundinertia="1e-8"/>',
        f'<visual><global offwidth="{width}" offheight="{height}"/>'
        f'<headlight ambient="{ambient}" diffuse=".45 .45 .45"/></visual>',
    ]
    serializer._write_assets(lines, SimpleNamespace(meshes={}), workspace)
    lines.append("<worldbody>")
    serializer._write_layout(lines, workspace)
    serializer._write_fixtures(lines, workspace)
    serializer._write_objects(lines, workspace)
    serializer._write_unparented_rendering(lines, workspace, 1)
    joints = workspace_joints(workspace)
    lines.append("</worldbody>")
    lines.append("<actuator>")
    for joint in joints:
        lines.append(
            f'<position name="viewer/control/{joint.native_name}" '
            f'joint="{joint.native_name}" kp="{joint_control_kp}"/>'
        )
    lines.append("</actuator></mujoco>")
    model = mujoco.MjModel.from_xml_string(serializer.apply_fixture_parents("\n".join(lines), workspace))
    data = mujoco.MjData(model)
    for joint in joints:
        native = model.joint(joint.native_name)
        control = model.actuator(f"viewer/control/{joint.native_name}")
        native_id = native.id
        control_id = control.id
        data.qpos[native.qposadr[0]] = joint.initial_position
        data.ctrl[control_id] = joint.initial_position
        if model.jnt_limited[native_id]:
            model.actuator_ctrllimited[control_id] = True
            model.actuator_ctrlrange[control_id] = model.jnt_range[native_id]
        elif model.jnt_type[native_id] == mujoco.mjtJoint.mjJNT_SLIDE:
            model.actuator_ctrllimited[control_id] = True
            model.actuator_ctrlrange[control_id] = (-1.0, 1.0)
        else:
            model.actuator_ctrllimited[control_id] = True
            model.actuator_ctrlrange[control_id] = (-6.283185307179586, 6.283185307179586)
    mujoco.mj_forward(model, data)
    return model, data


@dataclass(frozen=True)
class JointControl:
    """Describe one workspace joint that the interactive viewer can adjust."""

    label: str
    qpos_address: int
    control_address: int
    lower: float | None
    upper: float | None
    increment: float


def workspace_joint_controls(model: Any, workspace: Workspace) -> list[JointControl]:
    """Return controls for every explicitly configured articulated workspace joint."""
    import mujoco

    controls: list[JointControl] = []
    for joint in workspace_joints(workspace):
        native = model.joint(joint.native_name)
        native_id = native.id
        lower: float | None = None
        upper: float | None = None
        if model.jnt_limited[native_id]:
            lower, upper = (float(value) for value in model.jnt_range[native_id])
            increment = max((upper - lower) / 100.0, 0.001)
        elif model.jnt_type[native_id] == mujoco.mjtJoint.mjJNT_SLIDE:
            increment = 0.01
        else:
            increment = 0.05
        controls.append(JointControl(
            joint.label, int(native.qposadr[0]),
            model.actuator(f"viewer/control/{joint.native_name}").id,
            lower, upper, increment,
        ))
    return controls


def annotate_mounts(
    scene: Any, workspace: Workspace, model: Any = None, data: Any = None,
    *, show_spawn_regions: bool = True,
) -> None:
    """Draw labeled RGB XYZ mount frames and optional green object spawn surfaces."""
    import mujoco
    import numpy as np
    from byorobotsim.sim.core.spatial import compose_transform, rotate_vec
    from xml.etree import ElementTree

    def frame_pose(frame: Any, offset: float = 0.0):
        """Follow live articulated links, including moving secondary mount frames."""
        position, rotation = frame.local_pose
        displacement = rotate_vec(rotation, (0, 0, offset))
        local_pose = (tuple(position[axis] + displacement[axis] for axis in range(3)), rotation)
        if model is None or data is None or frame.link_id is None:
            return compose_transform(*workspace.frame_world_pose(frame), (0, 0, offset), (1, 0, 0, 0))
        source = workspace.articulations[frame.entity_id].source
        naming = workspace_object if isinstance(source, NormalizedObjectAsset) else workspace_articulation
        if isinstance(source, NormalizedObjectAsset) and frame.link_id == ElementTree.parse(source.mujoco_path).find('./worldbody/body').get('name'):
            name = workspace_object(frame.entity_id)
        else:
            name = naming(frame.entity_id, frame.link_id)
        body = model.body(name).id
        return compose_transform(tuple(data.xpos[body]), tuple(data.xquat[body]), *local_pose)

    regions = [region for region in workspace.regions.values()
               if show_spawn_regions and region.kind == "surface" and "object_spawn" in region.allows]
    if scene.ngeom + 4 * len(workspace.mounts) + 2 * len(regions) > scene.maxgeom:
        raise ValueError("Too many mount/spawn annotations for the MuJoCo visual scene")

    def add_label(identifier: str, frame: Any, offset: float) -> None:
        """Place a label beside its frame in the annotation scene."""
        position, _ = frame_pose(frame, offset)
        label = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(label, mujoco.mjtGeom.mjGEOM_LABEL, np.zeros(3), np.asarray(position),
                           np.eye(3).ravel(), np.ones(4, dtype=np.float32))
        label.label = identifier
        scene.ngeom += 1

    for mount in workspace.mounts.values():
        position, quaternion = frame_pose(mount.frame)
        origin = np.asarray(position)
        for axis, color in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                               ((1, 0, 0, 1), (0, 1, 0, 1), (0, 0, 1, 1))):
            direction = np.asarray(rotate_vec(quaternion, axis))
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), origin,
                               np.eye(3).ravel(), np.asarray(color, dtype=np.float32))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, .006, origin, origin + .18 * direction)
            scene.ngeom += 1
        add_label(mount.id, mount.frame, .23)

    for region in regions:
        position, quaternion = frame_pose(region.frame, .0035)
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, np.asarray(quaternion))
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_BOX,
                           np.array([region.size_m[0] / 2, region.size_m[1] / 2, .0001]),
                           np.asarray(position), matrix, np.array([.03, 1, .03, .55], dtype=np.float32))
        geom.transparent = True
        scene.ngeom += 1
        add_label(region.id, region.frame, .035)


def load_task(
    suite: str, task: str, layout: str | None = None, style: str | None = None, seed: int = 0,
) -> tuple[Workspace, WorkspaceSelection, dict]:
    """Load one named task manifest from its declared task suite."""
    if Path(task).name != task or Path(task).suffix:
        raise ValueError(f"Task must be a manifest ID without an extension: {task}")
    if Path(suite).name != suite or not suite or suite in {".", ".."}:
        raise ValueError(f"Task suite must be a directory name: {suite}")
    task_path = TASK_ROOT / suite / f"{task}.yaml"
    if not task_path.is_file():
        raise ValueError(f"Task manifest not found: {suite}/{task}.yaml")
    task_path = task_path.resolve()
    document = load_validated_document(task_path, schema_name="task.schema.yaml")
    workspace, selection = resolve_workspace(
        WORKSPACE_ROOT, document["workspace_type"],
        workspace_layout=layout, workspace_style=style, rng=Random(seed),
    )
    return compose_task_preview(workspace, document, task_path, seed=seed), selection, document


@dataclass(frozen=True)
class SceneSelection:
    """Store one complete task or workspace preview configuration."""

    mode: str
    collection: str
    task: str | None
    layout: str
    style: str
    simulate: bool
    width: int
    height: int


def _read_yaml(path: Path) -> dict[str, Any] | None:
    """Read a YAML mapping, ignoring malformed files while building the catalog."""
    try:
        with path.open(encoding="utf-8") as source:
            value = yaml.safe_load(source)
    except (OSError, yaml.YAMLError):
        return None
    return value if isinstance(value, dict) else None


def _yaml_sources(directory: Path) -> list[Path]:
    """Return YAML source files in stable filename order."""
    return sorted((*directory.glob("*.yaml"), *directory.glob("*.yml")))


def _task_catalog() -> dict[str, dict[str, str]]:
    """Map each task suite to task IDs and their declared workspace types."""
    catalog: dict[str, dict[str, str]] = {}
    for suite_path in sorted(path for path in TASK_ROOT.iterdir() if path.is_dir()):
        tasks: dict[str, str] = {}
        for manifest_path in _yaml_sources(suite_path):
            manifest = _read_yaml(manifest_path)
            if (manifest is None or not isinstance(manifest.get("workspace_type"), str)
                    or "scenario" not in manifest):
                continue
            tasks[manifest_path.stem] = manifest["workspace_type"]
        if tasks:
            catalog[suite_path.name] = tasks
    return catalog


def _workspace_catalog() -> list[str]:
    """List workspace libraries that contain both layouts and styles."""
    return [
        path.name
        for path in sorted(WORKSPACE_ROOT.iterdir())
        if path.is_dir() and (path / "layouts").is_dir() and (path / "styles").is_dir()
    ]


def _workspace_path_for_type(workspace_type: str) -> Path | None:
    """Resolve a task's workspace type to its library directory."""
    direct = WORKSPACE_ROOT / workspace_type
    if direct.is_dir():
        return direct
    candidates = []
    for path in WORKSPACE_ROOT.iterdir():
        if not path.is_dir():
            continue
        for separator in ("_", "-"):
            prefix, found, suffix = path.name.partition(separator)
            if found and len(prefix) == 2 and prefix.isdigit() and suffix == workspace_type:
                candidates.append(path)
                break
    return candidates[0] if len(candidates) == 1 else None


def _layout_style_keys(layout: dict[str, Any]) -> set[str]:
    """Collect visual style keys needed to render one layout document."""
    raw_layout = layout.get("layout", {})
    entities = [
        raw_layout.get("ground", {}),
        *raw_layout.get("floor_sections", []),
        *raw_layout.get("walls", []),
        *raw_layout.get("ceiling_sections", []),
        *layout.get("fixtures", []),
        *layout.get("persistent_object_slots", []),
    ]
    if raw_layout.get("roof") is not None:
        entities.append(raw_layout["roof"])
    return {entity["style_key"] for entity in entities if isinstance(entity, dict) and "style_key" in entity}


def _layout_style_catalog(workspace_path: Path | None) -> tuple[list[str], dict[str, list[str]]]:
    """List each layout and the styles that provide all of its visual keys."""
    if workspace_path is None:
        return [], {}
    layout_documents = {
        document.get("id", path.stem): document
        for path in _yaml_sources(workspace_path / "layouts")
        if (document := _read_yaml(path)) is not None
    }
    style_documents = {
        document.get("id", path.stem): document
        for path in _yaml_sources(workspace_path / "styles")
        if (document := _read_yaml(path)) is not None
    }
    layouts = list(layout_documents)
    styles_by_layout: dict[str, list[str]] = {}
    for layout_id, layout in layout_documents.items():
        required_keys = _layout_style_keys(layout)
        styles_by_layout[layout_id] = [
            style_id
            for style_id, style in style_documents.items()
            if style.get("workspace_type") == layout.get("workspace_type")
            and required_keys.issubset(style.get("styles", {}))
        ]
    return layouts, styles_by_layout


def _source_filename(directory: Path, document_id: str) -> str:
    """Translate a layout/style document ID to its source filename stem."""
    for path in _yaml_sources(directory):
        document = _read_yaml(path)
        if document is not None and document.get("id", path.stem) == document_id:
            return path.stem
    return document_id


class SceneBrowserApp(App[None]):
    """Keep a Textual scene selector open while managing a separate MuJoCo viewer."""

    CSS = """
    Screen {
        layout: vertical;
    }

    #form {
        margin: 1 2;
        height: auto;
    }

    .field-label {
        width: 18;
        height: 3;
        color: $text-muted;
        content-align: left middle;
    }

    .selector-row {
        height: 3;
    }

    #actions {
        height: 3;
        margin: 0 2 1 2;
    }

    #status {
        margin: 1 2;
        height: 2;
        color: $text-muted;
    }
    """
    BINDINGS = [
        ("ctrl+enter", "activate", "Activate preview"),
        ("ctrl+q", "quit_browser", "Quit"),
        ("ctrl+c", "quit_browser", "Quit"),
    ]

    def __init__(
        self,
        start_mode: str,
        *,
        suite: str | None = None,
        task: str | None = None,
        workspace_id: str | None = None,
        layout: str | None = None,
        style: str | None = None,
        simulate: bool = False,
        width: int = 1200,
        height: int = 900,
    ) -> None:
        """Set initial selector values and discover available scene documents."""
        super().__init__()
        self.start_mode = start_mode
        self.initial_suite = suite
        self.initial_task = task
        self.initial_workspace_id = workspace_id
        self.initial_layout = layout
        self.initial_style = style
        self.initial_simulate = simulate
        self.width = width
        self.height = height
        self.tasks = _task_catalog()
        self.workspaces = _workspace_catalog()
        if not self.tasks and self.initial_suite is None:
            self.start_mode = "workspace"
        self.commands: queue.Queue[SceneSelection | None] = queue.Queue(maxsize=1)
        self.shutting_down = False
        self._updating = False
        self._initial_preview: SceneSelection | None = None

    def compose(self) -> ComposeResult:
        """Build cascading selectors for scene type, task, layout, and style."""
        yield Header(show_clock=False)
        with Vertical(id="form"):
            with Horizontal(classes="selector-row"):
                yield Static("Scene type", classes="field-label")
                yield Select([("Task", "task"), ("Workspace", "workspace")], id="mode")
            with Horizontal(classes="selector-row"):
                yield Static("Task suite", classes="field-label", id="collection-label")
                yield Select([], prompt="Choose a suite or workspace", id="collection")
            with Horizontal(classes="selector-row", id="task-row"):
                yield Static("Task", classes="field-label", id="task-label")
                yield Select([], prompt="Choose a task", id="task")
            with Horizontal(classes="selector-row"):
                yield Static("Layout", classes="field-label")
                yield Select([], prompt="Choose a layout", id="layout")
            with Horizontal(classes="selector-row"):
                yield Static("Style", classes="field-label")
                yield Select([], prompt="Choose a style", id="style")
        with Horizontal(id="actions"):
            yield Button("Activate selection", variant="primary", id="activate")
            yield Button("Quit", id="quit")
            yield Switch(value=self.initial_simulate, id="simulate")
            yield Static("Simulate task objects", id="simulate-label")
        yield Static("Choose a scene, layout, and style, then activate the preview.", id="status")
        yield Footer()

    def on_mount(self) -> None:
        """Populate the cascading selectors and start the viewer manager."""
        self._updating = True
        mode = self.query_one("#mode", Select)
        mode.value = self.start_mode
        self._refresh_collection(preferred=self.initial_suite if self.start_mode == "task" else self.initial_workspace_id)
        self._updating = False
        self._set_initial_preview_if_complete()
        self.run_viewer_manager()
        if self._initial_preview is not None:
            self._enqueue_preview(self._initial_preview)
        else:
            self._show_draft_status()

    def on_unmount(self) -> None:
        """Ask the manager to close its viewer if Textual exits unexpectedly."""
        if not self.shutting_down:
            self._send_shutdown()

    def on_select_changed(self, event: Select.Changed) -> None:
        """Refresh child selectors whenever a parent choice changes."""
        if self._updating:
            return
        if event.select.id == "mode":
            self._refresh_collection()
        elif event.select.id == "collection":
            self._refresh_tasks()
            self._refresh_context()
        elif event.select.id == "task":
            self._refresh_context()
        elif event.select.id == "layout":
            self._refresh_styles()
        self._show_draft_status()

    def on_switch_changed(self, event: Switch.Changed) -> None:
        """Report that the next task preview will use the selected simulation mode."""
        if not self._updating:
            self._show_draft_status()

    def on_button_pressed(self, event: Button.Pressed) -> None:
        """Activate the current scene selection or close the browser."""
        if event.button.id == "activate":
            self.action_activate()
        elif event.button.id == "quit":
            self.action_quit_browser()

    def action_activate(self) -> None:
        """Queue the complete selected configuration for viewer replacement."""
        selection = self._selected_scene()
        if selection is None:
            self._set_status("Choose a valid task or workspace, layout, and compatible style first.")
            return
        self._enqueue_preview(selection)

    def action_quit_browser(self) -> None:
        """Close the active MuJoCo process before leaving the Textual interface."""
        if self.shutting_down:
            return
        self.shutting_down = True
        self._set_status("Closing the viewer…")
        self._send_shutdown()

    def _refresh_collection(self, preferred: str | None = None) -> None:
        """Refresh the suite/workspace selector for the active scene type."""
        was_updating = self._updating
        self._updating = True
        mode = str(self.query_one("#mode", Select).value)
        self.query_one("#collection-label", Static).update("Task suite" if mode == "task" else "Workspace")
        task_mode = mode == "task"
        self.query_one("#task-row", Horizontal).display = task_mode
        self.query_one("#simulate", Switch).display = task_mode
        self.query_one("#simulate-label", Static).display = task_mode
        options = self.tasks if task_mode else {workspace: {} for workspace in self.workspaces}
        values = list(options)
        current = self._select_value("collection")
        if preferred is None and current in values:
            preferred = current
        self._set_select_options("collection", [(value, value) for value in values], preferred)
        self._refresh_tasks()
        self._refresh_context()
        self._updating = was_updating

    def _refresh_tasks(self) -> None:
        """Populate task IDs for the currently selected suite."""
        mode = str(self.query_one("#mode", Select).value)
        suite = self._select_value("collection") if mode == "task" else None
        task_ids = list(self.tasks.get(suite or "", {}))
        current = self._select_value("task")
        preferred = current if current in task_ids else None
        if preferred is None and suite == self.initial_suite:
            preferred = self.initial_task
        self._set_select_options("task", [(value, value) for value in task_ids], preferred)

    def _refresh_context(self) -> None:
        """Resolve layout and style choices from the currently selected task or workspace."""
        was_updating = self._updating
        self._updating = True
        mode = str(self.query_one("#mode", Select).value)
        collection = self._select_value("collection")
        workspace_path: Path | None = None
        if mode == "task":
            task = self._select_value("task")
            workspace_type = self.tasks.get(collection or "", {}).get(task or "")
            if workspace_type is not None:
                workspace_path = _workspace_path_for_type(workspace_type)
        elif collection is not None:
            workspace_path = WORKSPACE_ROOT / collection
        self._workspace_path = workspace_path
        layout_ids, self._styles_by_layout = _layout_style_catalog(workspace_path)
        current_layout = self._select_value("layout")
        preferred_layout = current_layout if current_layout in layout_ids else self.initial_layout
        if preferred_layout not in layout_ids and workspace_path is not None:
            preferred_layout = self._document_id_for_filename(
                workspace_path / "layouts", preferred_layout,
            )
        self._set_select_options("layout", [(value, value) for value in layout_ids], preferred_layout)
        current_style = self._select_value("style")
        preferred_style = current_style if current_style else self.initial_style
        if preferred_style and workspace_path is not None:
            preferred_style = self._document_id_for_filename(workspace_path / "styles", preferred_style)
        self._refresh_styles(preferred=preferred_style)
        self._updating = was_updating

    def _refresh_styles(self, preferred: str | None = None) -> None:
        """Show only styles that support the selected layout's visual keys."""
        was_updating = self._updating
        self._updating = True
        layout = self._select_value("layout")
        styles = self._styles_by_layout.get(layout or "", [])
        self._set_select_options("style", [(value, value) for value in styles], preferred)
        self._updating = was_updating

    def _set_initial_preview_if_complete(self) -> None:
        """Prepare an initial preview when the caller supplied a complete selector."""
        mode = self.start_mode
        collection = self._select_value("collection")
        task = self._select_value("task") if mode == "task" else None
        layout = self._select_value("layout")
        style = self._select_value("style")
        if mode == "task":
            explicit = (
                self.initial_suite is not None and self.initial_task is not None
                and collection == self.initial_suite and task == self.initial_task
            )
        else:
            explicit = self.initial_workspace_id is not None and collection == self.initial_workspace_id
        layout_matches = self._initial_source_matches("layouts", self.initial_layout, layout)
        style_matches = self._initial_source_matches("styles", self.initial_style, style)
        if explicit and layout_matches and style_matches and collection is not None and layout and style:
            self._initial_preview = self._selection(mode, collection, task, layout, style)

    def _initial_source_matches(self, source_kind: str, initial: str | None, selected: str | None) -> bool:
        """Check whether an initial filename or document ID matches a selected source."""
        if initial is None:
            return True
        if selected == initial:
            return True
        if self._workspace_path is None or selected is None:
            return False
        return _source_filename(self._workspace_path / source_kind, selected) == initial

    def _selected_scene(self) -> SceneSelection | None:
        """Return the current selectors as a complete preview configuration."""
        mode = str(self.query_one("#mode", Select).value)
        collection = self._select_value("collection")
        task = self._select_value("task") if mode == "task" else None
        layout = self._select_value("layout")
        style = self._select_value("style")
        if collection is None or layout is None or style is None:
            return None
        if mode == "task" and task is None:
            return None
        return self._selection(mode, collection, task, layout, style)

    def _selection(self, mode: str, collection: str, task: str | None, layout: str, style: str) -> SceneSelection:
        """Build an immutable selection including the current task simulation switch."""
        simulate = bool(self.query_one("#simulate", Switch).value) if mode == "task" else False
        return SceneSelection(mode, collection, task, layout, style, simulate, self.width, self.height)

    def _set_select_options(
        self,
        selector_id: str,
        options: list[tuple[str, str]],
        preferred: str | None = None,
    ) -> None:
        """Replace one selector's choices and retain a preferred valid value."""
        selector = self.query_one(f"#{selector_id}", Select)
        selector.set_options(options)
        values = [value for _, value in options]
        selector.value = preferred if preferred in values else (values[0] if values else Select.NULL)

    def _select_value(self, selector_id: str) -> str | None:
        """Return a selector's current value unless it has no selection."""
        value = self.query_one(f"#{selector_id}", Select).value
        return value if isinstance(value, str) else None

    def _show_draft_status(self) -> None:
        """Describe the selection being edited and how to activate it."""
        selection = self._selected_scene()
        if selection is None:
            self._set_status("Choose a valid task or workspace, layout, and compatible style first.")
            return
        description = self._describe(selection)
        if selection.mode == "task" and selection.simulate:
            description += " (physics simulation)"
        self._set_status(f"Selected: {description}. Press Ctrl+Enter or activate to switch the viewer.")

    def _describe(self, selection: SceneSelection) -> str:
        """Format a concise scene selection for status messages."""
        subject = f"{selection.collection}/{selection.task}" if selection.task else selection.collection
        return f"{selection.mode.title()}: {subject} · {selection.layout} · {selection.style}"

    def _set_status(self, message: str) -> None:
        """Update the visible viewer and selection status."""
        self.query_one("#status", Static).update(message)

    def _enqueue_preview(self, selection: SceneSelection) -> None:
        """Replace any pending activation request with the most recent selection."""
        while True:
            try:
                self.commands.get_nowait()
            except queue.Empty:
                break
        self.commands.put_nowait(selection)

    def _send_shutdown(self) -> None:
        """Queue a viewer-manager shutdown after discarding pending previews."""
        while True:
            try:
                self.commands.get_nowait()
            except queue.Empty:
                break
        self.commands.put_nowait(None)

    @work(thread=True, exit_on_error=False)
    def run_viewer_manager(self) -> None:
        """Run and replace child viewer processes without blocking Textual input."""
        process: subprocess.Popen[str] | None = None
        log_file: Any = None
        active_selection: SceneSelection | None = None
        while True:
            if process is not None and process.poll() is not None:
                return_code = process.returncode
                log_file.seek(0)
                output = log_file.read().strip()
                log_file.close()
                process = None
                log_file = None
                active_selection = None
                if return_code == 0:
                    message = "The viewer closed. Select a scene and activate to reopen it."
                else:
                    detail = output[-1800:] if output else "No viewer output was recorded."
                    message = f"Viewer exited with status {return_code}: {detail}"
                self.call_from_thread(self._set_status, message)
            try:
                selection = self.commands.get(timeout=0.2)
            except queue.Empty:
                continue
            if selection is None:
                if process is not None:
                    self._stop_process(process)
                    log_file.close()
                self.call_from_thread(self.exit)
                return
            if selection == active_selection and process is not None and process.poll() is None:
                self.call_from_thread(self._set_status, f"Active: {self._describe(selection)}")
                continue
            if process is not None:
                self._stop_process(process)
                log_file.close()
                process = None
                log_file = None
            self.call_from_thread(self._set_status, f"Opening {self._describe(selection)}…")
            log_file = tempfile.TemporaryFile(mode="w+t", encoding="utf-8")
            try:
                process = subprocess.Popen(
                    self._viewer_command(selection),
                    cwd=ROOT,
                    stdout=log_file,
                    stderr=subprocess.STDOUT,
                    text=True,
                )
            except OSError as error:
                log_file.close()
                log_file = None
                active_selection = None
                self.call_from_thread(self._set_status, f"Could not open the viewer: {error}")
                continue
            active_selection = selection
            time.sleep(0.3)
            if process.poll() is None:
                self.call_from_thread(self._set_status, f"Active: {self._describe(selection)}")

    def _viewer_command(self, selection: SceneSelection) -> list[str]:
        """Build a direct viewer command for the selected task or workspace."""
        if selection.mode == "task":
            command = [
                sys.executable, str(Path(__file__).resolve()), "--_viewer-mode", "task",
                "--_suite", selection.collection, "--_task", selection.task or "",
                "--_layout", selection.layout, "--_style", selection.style,
                "--_width", str(selection.width), "--_height", str(selection.height),
            ]
            if selection.simulate:
                command.append("--_simulate")
            return command
        return [
            sys.executable, str(Path(__file__).resolve()), "--_viewer-mode", "workspace",
            "--_workspace", selection.collection,
            "--_layout", selection.layout, "--_style", selection.style,
            "--_width", str(selection.width), "--_height", str(selection.height),
        ]

    def _document_id_for_filename(self, directory: Path, filename: str | None) -> str | None:
        """Translate an initial workspace CLI filename selector to its YAML ID."""
        if filename is None:
            return None
        path = directory / f"{filename}.yaml"
        if not path.is_file():
            path = directory / f"{filename}.yml"
        document = _read_yaml(path) if path.is_file() else None
        return document.get("id", filename) if document is not None else filename

    def _stop_process(self, process: subprocess.Popen[str]) -> None:
        """Ask a viewer process to exit cleanly, then force-stop it if necessary."""
        if process.poll() is not None:
            return
        try:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=6)
        except (OSError, subprocess.TimeoutExpired):
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def run_browser(
    start_mode: str,
    *,
    suite: str | None = None,
    task: str | None = None,
    workspace_id: str | None = None,
    layout: str | None = None,
    style: str | None = None,
    simulate: bool = False,
    width: int = 1200,
    height: int = 900,
) -> None:
    """Open the TUI selector with an optional initial task or workspace."""
    SceneBrowserApp(
        start_mode,
        suite=suite,
        task=task,
        workspace_id=workspace_id,
        layout=layout,
        style=style,
        simulate=simulate,
        width=width,
        height=height,
    ).run()


def request_fullscreen() -> None:
    """Send MuJoCo's fullscreen shortcut to this process's viewer on X11."""
    if sys.platform != "linux" or not os.environ.get("DISPLAY"):
        warnings.warn("Automatic fullscreen currently requires an X11 display.", stacklevel=2)
        return

    class KeyEvent(ctypes.Structure):
        """Represent the X11 key event consumed by GLFW."""

        _fields_ = [
            ("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
            ("display", ctypes.c_void_p), ("window", ctypes.c_ulong), ("root", ctypes.c_ulong),
            ("subwindow", ctypes.c_ulong), ("time", ctypes.c_ulong),
            ("x", ctypes.c_int), ("y", ctypes.c_int), ("x_root", ctypes.c_int), ("y_root", ctypes.c_int),
            ("state", ctypes.c_uint), ("keycode", ctypes.c_uint), ("same_screen", ctypes.c_int),
        ]

    class Event(ctypes.Union):
        """Reserve the full native XEvent size for a synthetic key event."""

        _fields_ = [("key", KeyEvent), ("padding", ctypes.c_long * 24)]

    try:
        x11 = ctypes.CDLL(find_library("X11") or "libX11.so.6")
    except OSError as error:
        warnings.warn(f"Could not request fullscreen: {error}", stacklevel=2)
        return
    window_type = ctypes.c_ulong
    window_pointer = ctypes.POINTER(window_type)
    byte_pointer = ctypes.POINTER(ctypes.c_ubyte)
    signatures = {
        "XOpenDisplay": ([ctypes.c_char_p], ctypes.c_void_p),
        "XDefaultRootWindow": ([ctypes.c_void_p], window_type),
        "XInternAtom": ([ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int], window_type),
        "XQueryTree": ([ctypes.c_void_p, window_type, window_pointer, window_pointer,
                        ctypes.POINTER(window_pointer), ctypes.POINTER(ctypes.c_uint)], ctypes.c_int),
        "XGetWindowProperty": ([ctypes.c_void_p, window_type, window_type, ctypes.c_long,
                                ctypes.c_long, ctypes.c_int, window_type, window_pointer,
                                ctypes.POINTER(ctypes.c_int), window_pointer, window_pointer,
                                ctypes.POINTER(byte_pointer)], ctypes.c_int),
        "XKeysymToKeycode": ([ctypes.c_void_p, window_type], ctypes.c_ubyte),
        "XSendEvent": ([ctypes.c_void_p, window_type, ctypes.c_int, ctypes.c_long,
                        ctypes.POINTER(Event)], ctypes.c_int),
        "XFlush": ([ctypes.c_void_p], ctypes.c_int),
        "XFree": ([ctypes.c_void_p], ctypes.c_int),
        "XCloseDisplay": ([ctypes.c_void_p], ctypes.c_int),
    }
    for name, (arguments, result) in signatures.items():
        function = getattr(x11, name)
        function.argtypes = arguments
        function.restype = result
    display = x11.XOpenDisplay(None)
    if not display:
        warnings.warn("Could not open the X11 display for fullscreen.", stacklevel=2)
        return
    try:
        root = x11.XDefaultRootWindow(display)
        pid_atom = x11.XInternAtom(display, b"_NET_WM_PID", 0)

        def find_viewer(window: int) -> int | None:
            """Find a window owned by this preview rather than another open viewer."""
            actual_type, count, remaining = window_type(), window_type(), window_type()
            actual_format = ctypes.c_int()
            data = byte_pointer()
            status = x11.XGetWindowProperty(
                display, window, pid_atom, 0, 1, 0, 0, ctypes.byref(actual_type),
                ctypes.byref(actual_format), ctypes.byref(count), ctypes.byref(remaining), ctypes.byref(data),
            )
            if data:
                try:
                    if status == 0 and actual_format.value == 32 and count.value == 1:
                        if ctypes.cast(data, window_pointer)[0] == os.getpid():
                            return window
                finally:
                    x11.XFree(data)
            tree_root, parent = window_type(), window_type()
            children, child_count = window_pointer(), ctypes.c_uint()
            if not x11.XQueryTree(display, window, ctypes.byref(tree_root), ctypes.byref(parent),
                                  ctypes.byref(children), ctypes.byref(child_count)):
                return None
            try:
                for index in range(child_count.value):
                    match = find_viewer(children[index])
                    if match is not None:
                        return match
            finally:
                if children:
                    x11.XFree(children)
            return None

        deadline = time.monotonic() + 2.0
        window = find_viewer(root)
        while window is None and time.monotonic() < deadline:
            time.sleep(0.05)
            window = find_viewer(root)
        if window is None:
            warnings.warn("Could not find this process's viewer for fullscreen.", stacklevel=2)
            return
        # MuJoCo binds F5 to its native Fullscreen option. Let its GUI thread
        # change the monitor, keeping the UI toggle and window state consistent.
        event = Event()
        event.key.display = display
        event.key.window = window
        event.key.root = root
        event.key.same_screen = 1
        event.key.keycode = x11.XKeysymToKeycode(display, 0xFFC2)  # XK_F5
        for event_type, mask in ((2, 1), (3, 2)):
            event.key.type = event_type
            x11.XSendEvent(display, window, 0, mask, ctypes.byref(event))
        x11.XFlush(display)
    finally:
        x11.XCloseDisplay(display)


def run_preview(selection: SceneSelection) -> None:
    """Open the selected scene fullscreen with camera and workspace-joint controls."""
    import mujoco
    import mujoco.viewer

    from byorobotsim.sim.engines.mujoco.viewer import MujocoViewer

    if selection.mode == "task":
        workspace, _, _ = load_task(
            selection.collection, selection.task or "", selection.layout, selection.style,
        )
    else:
        workspace_path = WORKSPACE_ROOT / selection.collection
        layout = _source_filename(workspace_path / "layouts", selection.layout)
        style = _source_filename(workspace_path / "styles", selection.style)
        layout_path, style_path = resolve_workspace_paths(selection.collection, layout, style)
        workspace = load_workspace(layout_path, style_path)
    if workspace.rendering.main_camera_id is None:
        raise ValueError("The layout must declare main_camera_id and its camera")
    model, data = build_scene(
        workspace, selection.width, selection.height,
        joint_control_kp=20.0 if selection.simulate else 0.0,
    )
    camera_id = model.camera(scene_camera(workspace.rendering.main_camera_id)).id
    options = mujoco.MjvOption()
    options.geomgroup[3:] = 0
    joint_controls = workspace_joint_controls(model, workspace)
    control_lock = Lock()
    selected_joint = 0
    pending_adjustment = 0
    previous_frame_time = time.monotonic()

    def key_callback(keycode: int) -> None:
        """Queue a workspace-joint selection or adjustment from the viewer thread."""
        nonlocal pending_adjustment, selected_joint
        try:
            key = chr(keycode)
        except ValueError:
            return
        with control_lock:
            if not joint_controls:
                return
            if key == ",":
                selected_joint = (selected_joint - 1) % len(joint_controls)
                print(f"Selected joint: {joint_controls[selected_joint].label}")
            elif key == ".":
                selected_joint = (selected_joint + 1) % len(joint_controls)
                print(f"Selected joint: {joint_controls[selected_joint].label}")
            elif key == "[":
                pending_adjustment -= 1
            elif key == "]":
                pending_adjustment += 1

    MujocoViewer._configure_glfw_platform()
    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        request_fullscreen()
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = camera_id
            viewer.opt.geomgroup[:] = options.geomgroup
            annotate_mounts(viewer.user_scn, workspace, model, data, show_spawn_regions=selection.mode == "workspace")
        print("Use the viewer camera selector to switch to Free camera; close the window to exit.")
        if joint_controls:
            print(
                f"Joint controls: ,/. select a joint; [/] decrease/increase it. "
                f"Selected joint: {joint_controls[0].label}"
            )
        else:
            print("This workspace has no explicitly configured articulated joints.")
        if selection.simulate:
            print("Physics simulation is active.")
        while viewer.is_running():
            with viewer.lock():
                with control_lock:
                    adjustment = pending_adjustment
                    pending_adjustment = 0
                    control = joint_controls[selected_joint] if joint_controls else None
                if control is not None and adjustment:
                    position = data.ctrl[control.control_address] + adjustment * control.increment
                    if control.lower is not None and control.upper is not None:
                        position = min(control.upper, max(control.lower, position))
                    data.ctrl[control.control_address] = position
                    print(f"{control.label}: {position:.4f}")
                if selection.simulate:
                    current_frame_time = time.monotonic()
                    elapsed = min(current_frame_time - previous_frame_time, 0.1)
                    previous_frame_time = current_frame_time
                    target_time = data.time + elapsed
                    while data.time < target_time:
                        mujoco.mj_step(model, data)
                else:
                    for control in joint_controls:
                        position = data.ctrl[control.control_address]
                        if control.lower is not None and control.upper is not None:
                            position = min(control.upper, max(control.lower, position))
                            data.ctrl[control.control_address] = position
                        data.qpos[control.qpos_address] = position
                    mujoco.mj_forward(model, data)
                viewer.user_scn.ngeom = 0
                annotate_mounts(viewer.user_scn, workspace, model, data, show_spawn_regions=selection.mode == "workspace")
            viewer.sync()
            time.sleep(1 / 60)


def main() -> None:
    """Always start the interactive TUI, or serve its private preview subprocess."""
    parser = argparse.ArgumentParser(description=__doc__)
    initial = parser.add_mutually_exclusive_group()
    initial.add_argument("--suite", help="initial task suite under envs/task")
    initial.add_argument("--workspace", help="initial workspace library under envs/workspace")
    parser.add_argument("--task", help="initial task manifest ID (requires --suite)")
    parser.add_argument("--layout", help="initial layout filename stem or document ID")
    parser.add_argument("--style", help="initial style filename stem or document ID")
    parser.add_argument("--simulate", action="store_true", help="advance physics in task previews")
    parser.add_argument("--width", type=int, default=1200)
    parser.add_argument("--height", type=int, default=900)
    # Preview children use this same file without recursively launching the TUI.
    parser.add_argument("--_viewer-mode", choices=("task", "workspace"), help=argparse.SUPPRESS)
    for name in ("suite", "task", "workspace", "layout", "style"):
        parser.add_argument(f"--_{name}", help=argparse.SUPPRESS)
    parser.add_argument("--_simulate", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--_width", type=int, default=1200, help=argparse.SUPPRESS)
    parser.add_argument("--_height", type=int, default=900, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if min(args.width, args.height, args._width, args._height) <= 0:
        parser.error("--width and --height must be positive")
    if args._viewer_mode:
        collection = args._suite if args._viewer_mode == "task" else args._workspace
        if not collection or not args._layout or not args._style:
            parser.error("preview children require a collection, layout, and style")
        if args._viewer_mode == "task" and not args._task:
            parser.error("task preview children require a task ID")
        try:
            run_preview(SceneSelection(
                args._viewer_mode, collection, args._task, args._layout, args._style,
                args._simulate and args._viewer_mode == "task", args._width, args._height,
            ))
        except KeyboardInterrupt:
            pass
        return
    if args.task and not args.suite:
        parser.error("--task requires --suite")
    if args.simulate and args.workspace:
        parser.error("--simulate applies to task previews")
    run_browser(
        "workspace" if args.workspace else "task",
        suite=args.suite, task=args.task, workspace_id=args.workspace,
        layout=args.layout, style=args.style, simulate=args.simulate,
        width=args.width, height=args.height,
    )


if __name__ == "__main__":
    main()
