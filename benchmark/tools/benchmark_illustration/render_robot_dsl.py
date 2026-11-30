"""Render a paper-sized robot and DSL illustration through Viser."""

from __future__ import annotations

import math
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import trimesh
import viser

from byorobotsim.sim import CompositeRobot, JointPose, RobotSpec
from byorobotsim.sim.core.spatial import compose_transform


ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / "docs/figures/benchmark/modular_robot_dsl.png"
ROBOT = {
    "schema_version": "6.0",
    "grid_unit": 0.01,
    "root_module": "base",
    "modules": [
        {"id": "base", "type": "arm", "size_units": [1, 1, 1]},
        {"id": "j1", "type": "joint", "profile": "cybergear", "rotation_face": "+z"},
        {"id": "link1", "type": "arm", "size_units": [4, 1, 1]},
        {"id": "j2", "type": "joint", "profile": "cybergear", "rotation_face": "+y"},
        {"id": "link2", "type": "arm", "size_units": [4, 1, 1]},
        {"id": "gripper", "type": "tool", "profile": "parallel_gripper", "mount_face": "-x"},
    ],
    "connections": [
        {"a": "base:+z", "b": "j1:-z"},
        {"a": "j1:+z", "b": "link1:-z"},
        {"a": "link1:+x", "b": "j2:-x"},
        {"a": "j2:+y", "b": "link2:-y"},
        {"a": "link2:+x", "b": "gripper:-x"},
    ],
    "initial_pose_rad": {"j1": 0.0, "j2": 0.0},
}
MOUNT = {
    "schema_version": "1.0",
    "robots": {
        "arm": {
            "robot": "robot",
            "mounts": {
                "base": {"role": "primary", "robot_face": "base:-z", "mount": "m1"}
            },
        }
    },
}


def add_robot(server: viser.ViserServer) -> None:
    """Add production robot geometry and world-frame axis annotations."""
    robot = CompositeRobot.from_spec(RobotSpec.from_spec("two_joint_arm", ROBOT))
    transforms = robot.forward_kinematics(JointPose(robot.joint_pose_zero().positions_rad))
    for link in robot.links:
        for geometry in link.visuals:
            if geometry.shape == "mesh" and geometry.mesh is not None:
                mesh = robot.meshes[geometry.mesh]
            elif geometry.shape == "box":
                mesh = trimesh.creation.box(extents=np.asarray(geometry.size) * 2)
            elif geometry.shape == "cylinder":
                mesh = trimesh.creation.cylinder(radius=geometry.size[0], height=geometry.size[1] * 2)
            elif geometry.shape == "sphere":
                mesh = trimesh.creation.icosphere(radius=geometry.size[0], subdivisions=2)
            else:
                raise ValueError(f"Unsupported visual shape: {geometry.shape}")
            position, quaternion = compose_transform(*transforms[link.id], *geometry.transform)
            server.scene.add_mesh_simple(
                f"/robot/{geometry.id}", np.asarray(mesh.vertices), np.asarray(mesh.faces),
                color=tuple(round(channel * 255) for channel in geometry.rgba[:3]),
                position=position, wxyz=quaternion,
            )
    server.scene.add_frame("/world_frame", show_axes=True, axes_length=0.18, axes_radius=0.006,
                           origin_radius=0.012, position=(0.0, 0.0, 0.0))
    server.scene.add_label("/world_label", "World frame", position=(-0.13, -0.08, -0.06),
                           font_size_mode="scene", font_scene_height=0.035)
    axis_colors = ((230, 80, 66), (43, 174, 96), (49, 129, 236))
    axis_names = {"x": "x_W", "y": "y_W", "z": "z_W"}
    joints = {joint.id: joint for joint in robot.joints if joint.type == "revolute"}
    for joint_id in ("j1", "j2"):
        joint = joints[joint_id]
        joint_position, joint_quaternion = compose_transform(*transforms[joint.parent_link], *joint.origin)
        world_axis = viser.transforms.SO3(np.asarray(joint_quaternion)).as_matrix() @ np.asarray(joint.axis)
        world_axis /= np.linalg.norm(world_axis)
        axis_index = int(np.argmax(np.abs(world_axis)))
        color = axis_colors[axis_index]
        tip = np.asarray(joint_position) + world_axis * 0.19
        base = tip - world_axis * 0.034
        start = np.asarray(joint_position) - world_axis * 0.12
        shaft = trimesh.creation.cylinder(radius=0.004, segment=[start, base], sections=18)
        head = trimesh.creation.cone(radius=0.012, height=0.034, sections=24)
        rotation = trimesh.geometry.align_vectors([0.0, 0.0, 1.0], world_axis)
        rotation[:3, 3] = base
        head.apply_transform(rotation)
        arrow = trimesh.util.concatenate((shaft, head))
        server.scene.add_mesh_simple(f"/axes/{joint_id}", arrow.vertices, arrow.faces, color=color)
        direction = "xyz"[axis_index]
        sign = "+" if world_axis[axis_index] >= 0 else "-"
        label_position = tip + world_axis * 0.025
        server.scene.add_label(f"/labels/{joint_id}", f"{joint_id}: {sign}{axis_names[direction]}",
                               position=label_position, font_size_mode="scene", font_scene_height=0.032)


def capture_robot() -> Image.Image:
    """Capture the assembled robot using Viser's WebGL renderer."""
    browser = next((Path(candidate) for candidate in (
        shutil.which("chromium"), shutil.which("google-chrome"), "/opt/chrome-for-testing/chrome")
        if candidate and Path(candidate).is_file()), None)
    if browser is None:
        raise RuntimeError("Chromium is required to capture the Viser scene")
    server = viser.ViserServer(host="127.0.0.1", port=0, verbose=False)
    process = None
    try:
        server.scene.set_up_direction("+z")
        server.scene.world_axes.visible = False
        server.scene.configure_environment_map(None)
        server.scene.configure_default_lights(enabled=True, cast_shadow=False)
        server.scene.add_light_ambient("/lights/fill", intensity=0.8)
        server.gui.configure_theme(dark_mode=False, show_logo=False, show_share_button=False)
        add_robot(server)
        with tempfile.TemporaryDirectory(prefix="viser-robot-dsl-") as temporary:
            process = subprocess.Popen(
                [str(browser), "--headless=new", "--no-sandbox", "--disable-dev-shm-usage",
                 "--enable-unsafe-swiftshader", "--use-gl=angle", "--use-angle=swiftshader",
                 f"--user-data-dir={temporary}", "--window-size=1100,900",
                 f"http://127.0.0.1:{server.get_port()}"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            deadline = time.monotonic() + 40
            while not server.get_clients():
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Chromium did not connect to the Viser scene")
                time.sleep(0.1)
            client = next(iter(server.get_clients().values()))
            time.sleep(2)
            direction = np.asarray((0.8, -1.6, 1.25), dtype=float)
            direction /= np.linalg.norm(direction)
            forward = -direction
            right = np.cross(forward, (0.0, 0.0, 1.0))
            right /= np.linalg.norm(right)
            up = np.cross(right, forward)
            rotation = np.column_stack((right, -up, forward))
            center = np.asarray((0.42, 0.0, 0.15))
            pixels = client.get_render(
                height=800, width=1100, position=tuple(center + direction * 1.55),
                wxyz=viser.transforms.SO3.from_matrix(rotation).wxyz,
                fov=math.radians(36), transport_format="png", timeout=40,
            )
            render = Image.fromarray(pixels).convert("RGBA")
            background = Image.new("RGBA", render.size, "white")
            background.alpha_composite(render)
            return background.convert("RGB")
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=15)
        server.stop()


def main() -> None:
    """Compose and save a compact single-column paper figure."""
    output = OUTPUT
    output.parent.mkdir(parents=True, exist_ok=True)
    canvas = Image.new("RGB", (1200, 1740), "#ffffff")
    draw = ImageDraw.Draw(canvas)
    font_path = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    bold_path = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
    code_path = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
    title = ImageFont.truetype(bold_path, 39)
    heading = ImageFont.truetype(bold_path, 27)
    body = ImageFont.truetype(font_path, 21)
    code = ImageFont.truetype(code_path, 16)
    draw.text((55, 35), "Modular robot and mount DSL", font=title, fill="#172b3a")
    draw.text((58, 88), "Two-joint arm at zero joint displacement", font=body, fill="#536977")
    draw.rounded_rectangle((42, 135, 1158, 790), radius=8, fill="#ffffff", outline="#d5dfe5", width=2)
    scene = capture_robot()
    scene.thumbnail((1080, 630), Image.Resampling.LANCZOS)
    canvas.paste(scene, (60 + (1080 - scene.width) // 2, 150 + (630 - scene.height) // 2))
    draw.text((58, 746), "Axes: red x, green y, blue z. Joint axes shown in world coordinates.",
              font=body, fill="#536977")

    panels = ((42, 815, 1158, 1435, "Robot DSL", "#3267b0"),
              (42, 1460, 1158, 1700, "Mount DSL", "#147c78"))
    for left, top, right, bottom, label, accent in panels:
        draw.rounded_rectangle((left, top, right, bottom), radius=8, fill="#ffffff", outline="#d5dfe5", width=2)
        draw.rounded_rectangle((left, top, left + 10, bottom), radius=6, fill=accent)
        draw.text((left + 28, top + 15), label, font=heading, fill=accent)

    robot_lines = [
        "root_module: base",
        "modules:",
        "- {id: base, type: arm, size_units: [1, 1, 1]}",
        "- {id: j1, type: joint, profile: cybergear, rotation_face: +z}",
        "- {id: link1, type: arm, size_units: [4, 1, 1]}",
        "- {id: j2, type: joint, profile: cybergear, rotation_face: +y}",
        "- {id: link2, type: arm, size_units: [4, 1, 1]}",
        "- {id: tool, type: tool, profile: parallel_gripper, mount_face: -x}",
        "connections:",
        "- {a: base:+z, b: j1:-z}",
        "- {a: j1:+z, b: link1:-z}",
        "- {a: link1:+x, b: j2:-x}",
        "- {a: j2:+y, b: link2:-y}",
        "- {a: link2:+x, b: tool:-x}",
        "initial_pose_rad: {j1: 0, j2: 0}",
    ]
    for index, line in enumerate(robot_lines):
        draw.text((75, 870 + index * 35), line, font=code, fill="#263b48")
    mount_lines = [
        "robots:",
        "  arm:",
        "    robot: robot",
        "    mounts:",
        "      base:",
        "        role: primary",
        "        robot_face: base:-z",
        "        mount: m1",
    ]
    for index, line in enumerate(mount_lines):
        draw.text((75, 1510 + index * 23), line, font=code, fill="#263b48")
    draw.text((600, 1650), "Primary binding seats the robot base on workspace mount m1.",
              font=ImageFont.truetype(font_path, 16), fill="#536977")
    canvas.save(output, dpi=(300, 300))
    print(output)


if __name__ == "__main__":
    main()
