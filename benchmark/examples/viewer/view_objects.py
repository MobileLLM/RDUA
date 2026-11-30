#!/usr/bin/env python3
"""Interactively inspect normalized object assets with MuJoCo or SAPIEN.

Start with ``--engine mujoco`` or ``--engine sapien``. While a viewer is open,
use the terminal browser to filter and select another object
without restarting the demo. Run with ``--list`` to inspect all identifiers.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import queue
import shlex
import sys
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable
from xml.etree import ElementTree

from textual import work
from textual.app import App, ComposeResult
from textual.widgets import DataTable, Footer, Header, Input, Static


@dataclass(frozen=True)
class ObjectAsset:
    """Describe one self-contained normalized object asset."""

    asset_id: str
    source_id: str
    kind: str
    directory: Path
    urdf_path: Path
    mjcf_path: Path


@dataclass(frozen=True)
class ObjectBounds:
    """Store the axis-aligned visual bounds of one normalized object."""

    minimum: tuple[float, float, float]
    maximum: tuple[float, float, float]

    @property
    def center(self) -> tuple[float, float, float]:
        """Return the center of the bounds."""
        return tuple((low + high) / 2.0 for low, high in zip(self.minimum, self.maximum))

    @property
    def radius(self) -> float:
        """Return the radius of a sphere that encloses the bounds."""
        return math.sqrt(sum((high - low) ** 2 for low, high in zip(self.minimum, self.maximum))) / 2.0


def parse_arguments() -> argparse.Namespace:
    """Parse viewer configuration and an optional initial object selector."""
    project_root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", choices=("mujoco", "sapien"), required=True, help="Simulation engine used to view the object.")
    parser.add_argument("--object", dest="selector", help="Initial asset ID, such as partnet/kitchen_pot/01.")
    parser.add_argument("--objects-root", type=Path, default=project_root / "assets" / "objects" / "normalized", help="Normalized-asset directory.")
    parser.add_argument("--list", action="store_true", help="List matching assets and exit.")
    parser.add_argument("--filter", default="", help="Only list or select IDs containing this case-insensitive text.")
    return parser.parse_args()


def load_assets(objects_root: Path) -> list[ObjectAsset]:
    """Discover normalized assets that have both generated engine model files."""
    assets: list[ObjectAsset] = []
    for metadata_path in sorted(objects_root.rglob("asset.json")):
        directory = metadata_path.parent
        urdf_path = directory / "model.urdf"
        mjcf_path = directory / "model.xml"
        if not urdf_path.is_file() or not mjcf_path.is_file():
            continue
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as error:
            print(f"Skipping invalid metadata {metadata_path}: {error}", file=sys.stderr)
            continue
        asset_id = metadata.get("id")
        if not isinstance(asset_id, str) or not asset_id:
            print(f"Skipping metadata without an object ID: {metadata_path}", file=sys.stderr)
            continue
        assets.append(ObjectAsset(
            asset_id=asset_id,
            source_id=str(metadata.get("source_id", "unknown")),
            kind=str(metadata.get("kind", "unknown")),
            directory=directory,
            urdf_path=urdf_path,
            mjcf_path=mjcf_path,
        ))
    return sorted(assets, key=lambda asset: asset.asset_id)


def filter_assets(assets: Iterable[ObjectAsset], query: str) -> list[ObjectAsset]:
    """Return assets whose normalized or original IDs contain a query string."""
    normalized_query = query.strip().lower()
    if not normalized_query:
        return list(assets)
    return [asset for asset in assets if normalized_query in asset.asset_id.lower() or normalized_query in asset.source_id.lower()]


def print_assets(assets: list[ObjectAsset]) -> None:
    """Print a compact, numbered catalog suitable for terminal selection."""
    if not assets:
        print("No matching normalized objects found.")
        return
    for index, asset in enumerate(assets, start=1):
        print(f"{index:4d}  {asset.asset_id:<42} {asset.kind:<13} <- {asset.source_id}")


def select_asset(assets: list[ObjectAsset], selector: str | None) -> ObjectAsset:
    """Resolve an exact ID, a catalog number, or a unique partial object selector."""
    if not assets:
        raise RuntimeError("No normalized assets were found. Run normalize_assets.py first.")
    if not selector:
        return assets[0]
    candidate = selector.strip()
    if candidate.isdigit():
        index = int(candidate) - 1
        if 0 <= index < len(assets):
            return assets[index]
    exact = [asset for asset in assets if asset.asset_id == candidate]
    if len(exact) == 1:
        return exact[0]
    partial = filter_assets(assets, candidate)
    if len(partial) == 1:
        return partial[0]
    if not partial:
        raise ValueError(f"No object matches {selector!r}.")
    print(f"{selector!r} is ambiguous; choose one of:")
    print_assets(partial[:30])
    raise ValueError("Use a full asset ID or catalog number.")


def print_help() -> None:
    """Describe terminal commands available while a viewer window is active."""
    print("Textual UI: / or Ctrl-F search; Tab focuses results; arrows navigate; Enter loads; Esc clears; Ctrl-R reloads; Q quits.")
    print("Piped terminals: help | list [text] | use <id-or-number> | next | previous | reload | where | quit")


def read_terminal_commands(commands: queue.Queue[str], stop_event: threading.Event, assets: list[ObjectAsset]) -> None:
    """Read line-based commands when Textual cannot control the terminal."""

    try:
        import readline

        def complete(text: str, state: int) -> str | None:
            """Offer commands or asset IDs when readline requests a completion candidate."""
            buffer = readline.get_line_buffer().lstrip()
            command_names = ("help", "list", "use", "next", "previous", "reload", "where", "quit")
            candidates = [asset.asset_id for asset in assets] if buffer.startswith(("use ", "open ", "o ")) else list(command_names)
            matches = [candidate for candidate in candidates if candidate.startswith(text)]
            return matches[state] if state < len(matches) else None

        readline.set_completer(complete)
        readline.parse_and_bind("tab: complete")
    except ImportError:
        pass
    while not stop_event.is_set():
        try:
            command = input("object> ").strip()
        except EOFError:
            commands.put("quit")
            return
        except KeyboardInterrupt:
            commands.put("quit")
            return
        if command:
            commands.put(command)


def process_command(command: str, assets: list[ObjectAsset], current: ObjectAsset) -> tuple[ObjectAsset, bool, bool]:
    """Apply one terminal command and return the next asset, reload, and quit flags."""
    try:
        parts = shlex.split(command)
    except ValueError as error:
        print(f"Invalid command: {error}")
        return current, False, False
    if not parts:
        return current, False, False
    action = parts[0].lower()
    argument = " ".join(parts[1:])
    if action in {"help", "h", "?"}:
        print_help()
        return current, False, False
    if action in {"quit", "q", "exit"}:
        return current, False, True
    if action in {"where", "pwd"}:
        print(f"Viewing {current.asset_id} from {current.directory}")
        return current, False, False
    if action in {"list", "ls"}:
        print_assets(filter_assets(assets, argument))
        return current, False, False
    if action in {"reload", "r"}:
        return current, True, False
    if action in {"next", "n", "previous", "prev", "p"}:
        index = assets.index(current)
        step = -1 if action in {"previous", "prev", "p"} else 1
        return assets[(index + step) % len(assets)], True, False
    if action in {"use", "open", "o"}:
        if not argument:
            print("Usage: use <asset-id-or-number>")
            return current, False, False
        try:
            selected = select_asset(assets, argument)
        except ValueError as error:
            print(error)
            return current, False, False
        return selected, selected != current, False
    print(f"Unknown command: {parts[0]!r}")
    print_help()
    return current, False, False


def drain_commands(commands: queue.Queue[str], assets: list[ObjectAsset], current: ObjectAsset) -> tuple[ObjectAsset, bool, bool]:
    """Process all queued terminal commands without delaying the render loop."""
    next_asset = current
    reload_requested = False
    quit_requested = False
    while True:
        try:
            command = commands.get_nowait()
        except queue.Empty:
            return next_asset, reload_requested, quit_requested
        next_asset, reload_requested, quit_requested = process_command(command, assets, next_asset)
        if quit_requested:
            return next_asset, reload_requested, True


def _parse_floats(value: str | None, default: tuple[float, float, float]) -> tuple[float, float, float]:
    """Parse a three-component XML value, falling back to a supplied default."""
    if value is None:
        return default
    parts = value.split()
    if len(parts) != 3:
        return default
    return tuple(float(part) for part in parts)


def _rotate_rpy(point: tuple[float, float, float], rpy: tuple[float, float, float]) -> tuple[float, float, float]:
    """Apply URDF's fixed-axis roll, pitch, and yaw rotation to one point."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = point
    return (
        (cy * cp) * x + (cy * sp * sr - sy * cr) * y + (cy * sp * cr + sy * sr) * z,
        (sy * cp) * x + (sy * sp * sr + cy * cr) * y + (sy * sp * cr - cy * sr) * z,
        -sp * x + cp * sr * y + cp * cr * z,
    )


def _obj_material(mesh_path: Path) -> tuple[Path | None, tuple[float, float, float] | None]:
    """Find the diffuse texture and color declared by an OBJ mesh's MTL file."""
    try:
        lines = mesh_path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None, None
    material_file = next((line.split(maxsplit=1)[1] for line in lines if line.startswith("mtllib ")), None)
    if material_file is None:
        return None, None
    material_path = mesh_path.parent / material_file
    try:
        lines = material_path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None, None
    texture_path = None
    color = None
    for line in lines:
        if line.startswith("map_Kd "):
            texture_path = material_path.parent / line.split(maxsplit=1)[1]
        elif line.startswith("Kd "):
            color = _parse_floats(line.split(maxsplit=1)[1], (1.0, 1.0, 1.0))
    return texture_path if texture_path is not None and texture_path.is_file() else None, color


def _mujoco_visual_mjcf(asset: ObjectAsset) -> str:
    """Build MJCF that preserves visual OBJ materials omitted by the normalizer."""
    root = ElementTree.parse(asset.mjcf_path).getroot()
    asset_node = root.find("asset")
    if asset_node is None:
        asset_node = ElementTree.SubElement(root, "asset")
    meshes = {node.get("name"): node for node in asset_node.findall("mesh")}
    texture_index = 0
    for geom in root.findall(".//geom"):
        if geom.get("contype") != "0" or geom.get("conaffinity") != "0" or geom.get("material"):
            continue
        mesh = meshes.get(geom.get("mesh"))
        mesh_file = None if mesh is None else mesh.get("file")
        if mesh_file is None:
            continue
        texture_path, color = _obj_material(asset.directory / mesh_file)
        if texture_path is None and color is None:
            continue
        material_name = f"demo_visual_material_{texture_index}"
        material_attributes = {"name": material_name, "rgba": "1 1 1 1"}
        if texture_path is not None:
            texture_name = f"demo_visual_texture_{texture_index}"
            texture_file = texture_path.relative_to(asset.directory).as_posix()
            ElementTree.SubElement(asset_node, "texture", name=texture_name, type="2d", file=texture_file)
            material_attributes["texture"] = texture_name
        elif color is not None:
            material_attributes["rgba"] = f"{color[0]} {color[1]} {color[2]} 1"
        ElementTree.SubElement(asset_node, "material", **material_attributes)
        geom.set("material", material_name)
        texture_index += 1
    return ElementTree.tostring(root, encoding="unicode")


def load_mujoco_model(mujoco: Any, asset: ObjectAsset) -> Any:
    """Load an asset while retaining diffuse information from its visual OBJ meshes."""
    xml = _mujoco_visual_mjcf(asset)
    temporary_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", suffix=".xml", prefix=".demo_objects_", dir=asset.directory, encoding="utf-8", delete=False,
        ) as temporary_file:
            temporary_file.write(xml)
            temporary_path = Path(temporary_file.name)
        return mujoco.MjModel.from_xml_path(str(temporary_path))
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)


def object_bounds(asset: ObjectAsset) -> ObjectBounds:
    """Calculate bounds from visual OBJ vertices so every SAPIEN view fits its object."""
    root = ElementTree.parse(asset.urdf_path).getroot()
    points: list[tuple[float, float, float]] = []
    for visual in root.findall(".//visual"):
        mesh = visual.find("geometry/mesh")
        if mesh is None or mesh.get("filename") is None:
            continue
        scale = _parse_floats(mesh.get("scale"), (1.0, 1.0, 1.0))
        origin = visual.find("origin")
        translation = _parse_floats(None if origin is None else origin.get("xyz"), (0.0, 0.0, 0.0))
        rpy = _parse_floats(None if origin is None else origin.get("rpy"), (0.0, 0.0, 0.0))
        try:
            lines = (asset.directory / mesh.get("filename")).read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError:
            continue
        for line in lines:
            if not line.startswith("v "):
                continue
            vertex = _parse_floats(line[2:], (0.0, 0.0, 0.0))
            scaled = tuple(position * factor for position, factor in zip(vertex, scale))
            points.append(tuple(position + offset for position, offset in zip(_rotate_rpy(scaled, rpy), translation)))
    if not points:
        return ObjectBounds((-0.1, -0.1, -0.1), (0.1, 0.1, 0.1))
    return ObjectBounds(tuple(min(point[index] for point in points) for index in range(3)), tuple(max(point[index] for point in points) for index in range(3)))


def configure_mujoco_camera(viewer: Any, model: Any) -> None:
    """Frame the current MuJoCo object with a useful initial perspective."""
    with viewer.lock():
        viewer.cam.lookat[:] = model.stat.center
        viewer.cam.distance = max(float(model.stat.extent) * 2.5, 0.35)
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -25.0
        viewer.opt.geomgroup[:] = 0
        viewer.opt.geomgroup[1] = 1


def configure_mujoco_lighting(model: Any) -> None:
    """Brighten MuJoCo's camera-mounted light so textured meshes remain visible."""
    model.vis.headlight.active = 1
    model.vis.headlight.ambient[:] = (0.45, 0.45, 0.45)
    model.vis.headlight.diffuse[:] = (1.0, 1.0, 1.0)
    model.vis.headlight.specular[:] = (0.20, 0.20, 0.20)


class MujocoObjectViewer:
    """Render a MuJoCo object in a compact GLFW window with familiar mouse controls."""

    _WINDOW_WIDTH = int(1200 * 0.60)
    _WINDOW_HEIGHT = int(900 * 0.60)

    def __init__(self, mujoco: Any, model: Any, data: Any) -> None:
        """Create a 60%-scale MuJoCo window and initialize its rendering resources."""
        try:
            import glfw
        except ImportError as error:
            raise RuntimeError("MuJoCo viewing requires the glfw dependency.") from error
        self.glfw = glfw
        self.mujoco = mujoco
        self.model = model
        self.data = data
        self.window: Any | None = None
        self.left_button = False
        self.middle_button = False
        self.right_button = False
        self.last_cursor = (0.0, 0.0)
        if not glfw.init():
            raise RuntimeError("GLFW could not initialize a window for MuJoCo.")
        self.window = glfw.create_window(self._WINDOW_WIDTH, self._WINDOW_HEIGHT, "MuJoCo Object Viewer", None, None)
        if self.window is None:
            glfw.terminate()
            raise RuntimeError("GLFW could not create the MuJoCo viewer window.")
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)
        self.cam = mujoco.MjvCamera()
        self.opt = mujoco.MjvOption()
        mujoco.mjv_defaultCamera(self.cam)
        mujoco.mjv_defaultOption(self.opt)
        self.scene = mujoco.MjvScene(model, maxgeom=10_000)
        self.context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
        glfw.set_mouse_button_callback(self.window, self._on_mouse_button)
        glfw.set_cursor_pos_callback(self.window, self._on_mouse_move)
        glfw.set_scroll_callback(self.window, self._on_scroll)

    def lock(self) -> contextlib.AbstractContextManager[None]:
        """Match MuJoCo's passive-viewer locking interface in this single-threaded renderer."""
        return contextlib.nullcontext()

    def is_running(self) -> bool:
        """Return whether the user has kept the compact viewer window open."""
        return self.window is not None and not self.glfw.window_should_close(self.window)

    def sync(self) -> None:
        """Draw the current simulation state and process GLFW input events."""
        if self.window is None:
            return
        framebuffer_width, framebuffer_height = self.glfw.get_framebuffer_size(self.window)
        viewport = self.mujoco.MjrRect(0, 0, framebuffer_width, framebuffer_height)
        self.mujoco.mjv_updateScene(
            self.model, self.data, self.opt, None, self.cam, self.mujoco.mjtCatBit.mjCAT_ALL, self.scene,
        )
        self.mujoco.mjr_render(viewport, self.scene, self.context)
        self.glfw.swap_buffers(self.window)
        self.glfw.poll_events()

    def close(self) -> None:
        """Release MuJoCo graphics resources and close the compact GLFW window."""
        if self.window is None:
            return
        self.glfw.make_context_current(self.window)
        self.context.free()
        self.glfw.destroy_window(self.window)
        self.window = None
        self.glfw.terminate()

    def _on_mouse_button(self, window: Any, button: int, action: int, modifiers: int) -> None:
        """Record pressed mouse buttons so motion can rotate, pan, or zoom the camera."""
        del action, modifiers
        self.left_button = self.glfw.get_mouse_button(window, self.glfw.MOUSE_BUTTON_LEFT) == self.glfw.PRESS
        self.middle_button = self.glfw.get_mouse_button(window, self.glfw.MOUSE_BUTTON_MIDDLE) == self.glfw.PRESS
        self.right_button = self.glfw.get_mouse_button(window, self.glfw.MOUSE_BUTTON_RIGHT) == self.glfw.PRESS
        self.last_cursor = self.glfw.get_cursor_pos(window)

    def _on_mouse_move(self, window: Any, x_position: float, y_position: float) -> None:
        """Map mouse drags to MuJoCo camera controls while accounting for window height."""
        if not (self.left_button or self.middle_button or self.right_button):
            return
        _, window_height = self.glfw.get_window_size(window)
        if not window_height:
            return
        previous_x, previous_y = self.last_cursor
        self.last_cursor = (x_position, y_position)
        shift_pressed = (
            self.glfw.get_key(window, self.glfw.KEY_LEFT_SHIFT) == self.glfw.PRESS
            or self.glfw.get_key(window, self.glfw.KEY_RIGHT_SHIFT) == self.glfw.PRESS
        )
        if self.right_button:
            action = self.mujoco.mjtMouse.mjMOUSE_MOVE_H if shift_pressed else self.mujoco.mjtMouse.mjMOUSE_MOVE_V
        elif self.left_button:
            action = self.mujoco.mjtMouse.mjMOUSE_ROTATE_H if shift_pressed else self.mujoco.mjtMouse.mjMOUSE_ROTATE_V
        else:
            action = self.mujoco.mjtMouse.mjMOUSE_ZOOM
        self.mujoco.mjv_moveCamera(self.model, action, (x_position - previous_x) / window_height, (y_position - previous_y) / window_height, self.scene, self.cam)

    def _on_scroll(self, window: Any, horizontal_offset: float, vertical_offset: float) -> None:
        """Zoom the camera in response to mouse-wheel input."""
        del window, horizontal_offset
        self.mujoco.mjv_moveCamera(self.model, self.mujoco.mjtMouse.mjMOUSE_ZOOM, 0.0, -0.05 * vertical_offset, self.scene, self.cam)


def create_mujoco_viewer(asset: ObjectAsset) -> tuple[Any, Any, Any]:
    """Load an MJCF asset, disable gravity, and open a compact MuJoCo viewer."""
    try:
        import mujoco
    except ImportError as error:
        raise RuntimeError("MuJoCo support requires the project's mujoco dependency.") from error
    model = load_mujoco_model(mujoco, asset)
    model.opt.gravity[:] = (0.0, 0.0, 0.0)
    configure_mujoco_lighting(model)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    viewer = MujocoObjectViewer(mujoco, model, data)
    configure_mujoco_camera(viewer, model)
    return model, data, viewer


def run_mujoco(assets: list[ObjectAsset], initial: ObjectAsset, commands: queue.Queue[str]) -> None:
    """Run the MuJoCo viewer, rebuilding it when the terminal selects an object."""
    import mujoco

    current = initial
    while True:
        model, data, viewer = create_mujoco_viewer(current)
        next_asset = current
        reload_requested = False
        quit_requested = False
        try:
            while viewer.is_running():
                next_asset, reload_requested, quit_requested = drain_commands(commands, assets, current)
                if quit_requested or reload_requested:
                    break
                mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(0.002)
        finally:
            viewer.close()
        if quit_requested or (not reload_requested and next_asset == current):
            return
        current = next_asset


def configure_sapien_scene(sapien: Any, scene: Any, bounds: ObjectBounds) -> None:
    """Add a ground plane and studio lighting beneath the current object."""
    ground_material = sapien.render.RenderMaterial()
    ground_material.set_base_color((0.88, 0.91, 0.94, 1.0))
    ground_material.set_roughness(0.72)
    ground_material.set_metallic(0.0)
    scene.add_ground(bounds.minimum[2] - 0.002, render=True, render_material=ground_material, render_half_size=[6.0, 6.0])
    scene.set_ambient_light([0.38, 0.38, 0.40])
    scene.add_directional_light([0.5, -0.4, -1.0], [1.15, 1.10, 1.02], shadow=True)
    scene.add_directional_light([-0.6, 0.5, -0.4], [0.42, 0.50, 0.65], shadow=False)


def set_sapien_camera_look_at(viewer: Any, position: tuple[float, float, float], target: tuple[float, float, float]) -> None:
    """Position the SAPIEN camera and rotate its forward axis directly at a target."""
    forward_x = target[0] - position[0]
    forward_y = target[1] - position[1]
    forward_z = target[2] - position[2]
    horizontal_distance = math.hypot(forward_x, forward_y)
    viewer.set_camera_xyz(*position)
    viewer.set_camera_rpy(
        r=0.0,
        p=math.atan2(forward_z, horizontal_distance),
        y=-math.atan2(forward_y, forward_x),
    )


def configure_sapien_windowing() -> None:
    """Use XWayland when it is available to avoid unsupported Wayland window operations."""
    if not os.environ.get("WAYLAND_DISPLAY") or not os.environ.get("DISPLAY"):
        return
    try:
        import glfw
    except ImportError:
        return
    glfw.init_hint(glfw.PLATFORM, glfw.PLATFORM_X11)


def create_sapien_viewer(asset: ObjectAsset) -> tuple[Any, Any]:
    """Load a URDF asset into a fresh graphical SAPIEN scene and viewer."""
    configure_sapien_windowing()
    try:
        import sapien
    except ImportError as error:
        raise RuntimeError("SAPIEN support requires the project's sapien dependency.") from error
    physics = sapien.physx.PhysxCpuSystem()
    physics.config.gravity = (0.0, 0.0, 0.0)
    scene = sapien.Scene([physics, sapien.render.RenderSystem()])
    scene.set_timestep(1.0 / 240.0)
    bounds = object_bounds(asset)
    configure_sapien_scene(sapien, scene, bounds)
    loader = scene.create_urdf_loader()
    loader.fix_root_link = False
    loaded_objects = loader.load_multiple(str(asset.urdf_path))
    if not loaded_objects:
        raise RuntimeError(f"SAPIEN could not load any object from {asset.urdf_path}")
    viewer = scene.create_viewer()
    target = bounds.center
    distance = max(bounds.radius * 3.0, 0.25)
    direction_length = math.sqrt(1.0 + 1.0 + 0.6 ** 2)
    position = tuple(target[index] + distance * offset / direction_length for index, offset in enumerate((1.0, -1.0, 0.6)))
    set_sapien_camera_look_at(viewer, position, target)
    return scene, viewer


def run_sapien(assets: list[ObjectAsset], initial: ObjectAsset, commands: queue.Queue[str]) -> None:
    """Run the SAPIEN viewer, recreating its scene when the selected asset changes."""
    current = initial
    while True:
        scene, viewer = create_sapien_viewer(current)
        next_asset = current
        reload_requested = False
        quit_requested = False
        try:
            while not viewer.closed:
                next_asset, reload_requested, quit_requested = drain_commands(commands, assets, current)
                if quit_requested or reload_requested:
                    break
                scene.step()
                scene.update_render()
                viewer.render()
        finally:
            viewer.close()
        if quit_requested or (not reload_requested and next_asset == current):
            return
        current = next_asset


class ObjectBrowserApp(App[None]):
    """Provide a searchable Textual catalog alongside the graphical object viewer."""

    CSS = """
    Screen {
        layout: vertical;
    }

    #search {
        margin: 1 2 0 2;
    }

    #assets {
        height: 1fr;
        margin: 1 2;
    }

    #status {
        margin: 0 2 1 2;
        color: $text-muted;
    }
    """
    BINDINGS = [
        ("ctrl+f", "focus_search", "Search"),
        ("escape", "clear_search", "Clear search"),
        ("ctrl+r", "reload_viewer", "Reload"),
        ("ctrl+q", "quit_viewer", "Quit"),
        ("ctrl+c", "quit_viewer", "Quit"),
    ]

    def __init__(self, assets: list[ObjectAsset], initial: ObjectAsset, engine: str) -> None:
        """Initialize the catalog state and viewer configuration for one browser session."""
        super().__init__()
        self.assets = assets
        self.assets_by_id = {asset.asset_id: asset for asset in assets}
        self.active_asset = initial
        self.highlighted_asset_id = initial.asset_id
        self.engine = engine
        self.commands: queue.Queue[str] = queue.Queue()
        self.error_message: str | None = None
        self.quitting = False

    def compose(self) -> ComposeResult:
        """Build the searchable object catalog and its contextual controls."""
        yield Header(show_clock=False)
        yield Input(placeholder="Filter by object ID or source ID…", id="search")
        yield DataTable(id="assets", cursor_type="row", zebra_stripes=True)
        yield Static(id="status")
        yield Footer()

    def on_mount(self) -> None:
        """Populate the catalog, focus search, and start the graphical viewer in a worker."""
        table = self.query_one("#assets", DataTable)
        table.add_columns("Object", "Type", "Source")
        self._refresh_table(self.active_asset.asset_id)
        self.query_one("#search", Input).focus()
        self.run_viewer()

    def on_unmount(self) -> None:
        """Tell a still-running viewer to close when Textual leaves application mode."""
        self.commands.put("quit")

    @work(thread=True, exit_on_error=False)
    def run_viewer(self) -> None:
        """Run the selected engine without blocking Textual's input and rendering loop."""
        try:
            if self.engine == "mujoco":
                run_mujoco(self.assets, self.active_asset, self.commands)
            else:
                run_sapien(self.assets, self.active_asset, self.commands)
        except RuntimeError as error:
            self.error_message = str(error)
        finally:
            self.call_from_thread(self.exit)

    def on_input_changed(self, event: Input.Changed) -> None:
        """Filter the table live while retaining the current row whenever it still matches."""
        self._refresh_table(self.highlighted_asset_id)

    def on_input_submitted(self, event: Input.Submitted) -> None:
        """Load the highlighted prediction when the user presses Enter in search."""
        self._open_highlighted_asset()

    def on_data_table_row_highlighted(self, event: DataTable.RowHighlighted) -> None:
        """Remember the cursor row so filtering and reloads preserve the user's place."""
        self.highlighted_asset_id = str(event.row_key.value)
        self._update_status()

    def on_data_table_row_selected(self, event: DataTable.RowSelected) -> None:
        """Load the row selected with Enter or a mouse click."""
        self.highlighted_asset_id = str(event.row_key.value)
        self._open_highlighted_asset()

    def action_focus_search(self) -> None:
        """Move keyboard focus to the filter without discarding the current query."""
        self.query_one("#search", Input).focus()

    def action_clear_search(self) -> None:
        """Clear the filter and keep the selected object highlighted in the full catalog."""
        search = self.query_one("#search", Input)
        if search.value:
            search.value = ""
        self._refresh_table(self.highlighted_asset_id)
        self.query_one("#assets", DataTable).focus()

    def action_reload_viewer(self) -> None:
        """Request reconstruction of the current object in the graphical viewer."""
        self.commands.put("reload")
        self._update_status("Reloading the viewer…")

    def action_quit_viewer(self) -> None:
        """Close the viewer and exit Textual once its worker has finished."""
        if self.quitting:
            return
        self.quitting = True
        self.commands.put("quit")
        self._update_status("Closing the viewer…")

    def _matching_assets(self) -> list[ObjectAsset]:
        """Return catalog entries matching the current live filter."""
        return filter_assets(self.assets, self.query_one("#search", Input).value)

    def _refresh_table(self, preferred_asset_id: str | None = None) -> None:
        """Rebuild filtered rows and restore the preferred asset's cursor position."""
        matches = self._matching_assets()
        table = self.query_one("#assets", DataTable)
        visible_ids = {asset.asset_id for asset in matches}
        selected_id = preferred_asset_id if preferred_asset_id in visible_ids else None
        if selected_id is None and self.active_asset.asset_id in visible_ids:
            selected_id = self.active_asset.asset_id
        if selected_id is None and matches:
            selected_id = matches[0].asset_id
        table.clear()
        for asset in matches:
            table.add_row(asset.asset_id, asset.kind, asset.source_id, key=asset.asset_id)
        if selected_id is not None:
            self.highlighted_asset_id = selected_id
            table.move_cursor(row=next(index for index, asset in enumerate(matches) if asset.asset_id == selected_id), column=0, animate=False)
        self._update_status()

    def _open_highlighted_asset(self) -> None:
        """Queue the highlighted catalog item for loading and leave its cursor in place."""
        selected = self.assets_by_id.get(self.highlighted_asset_id)
        if selected is None:
            return
        self.active_asset = selected
        self.commands.put(f"use {shlex.quote(selected.asset_id)}")
        self._refresh_table(selected.asset_id)
        self._update_status(f"Loading {selected.asset_id}…")

    def _update_status(self, message: str | None = None) -> None:
        """Display the active item, cursor item, and number of live search results."""
        matches = self._matching_assets()
        status = message or f"Viewing: {self.active_asset.asset_id}  •  Highlighted: {self.highlighted_asset_id}  •  {len(matches)} results"
        self.query_one("#status", Static).update(status)


def main() -> int:
    """Load the catalog, start terminal control, and run the selected engine viewer."""
    args = parse_arguments()
    assets = filter_assets(load_assets(args.objects_root.resolve()), args.filter)
    if args.list:
        print_assets(assets)
        return 0
    try:
        initial = select_asset(assets, args.selector)
    except (RuntimeError, ValueError) as error:
        print(error, file=sys.stderr)
        return 2
    if sys.stdin.isatty() and sys.stdout.isatty() and os.environ.get("TERM", "") != "dumb":
        browser = ObjectBrowserApp(assets, initial, args.engine)
        browser.run()
        if browser.error_message is not None:
            print(browser.error_message, file=sys.stderr)
            return 1
        return 0
    commands: queue.Queue[str] = queue.Queue()
    stop_event = threading.Event()
    print(f"Loaded {len(assets)} object assets. Initial object: {initial.asset_id}")
    print_help()
    reader = threading.Thread(target=read_terminal_commands, args=(commands, stop_event, assets), daemon=True)
    reader.start()
    try:
        if args.engine == "mujoco":
            run_mujoco(assets, initial, commands)
        else:
            run_sapien(assets, initial, commands)
    except RuntimeError as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        stop_event.set()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
