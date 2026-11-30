"""Compose editable, publication-oriented figures from real benchmark renders."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams.update({"font.family": "DejaVu Sans", "svg.fonttype": "none", "pdf.fonttype": 42})

import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
from PIL import Image

from tools.catalogue.catalog import ROOT


INK = "#172B3A"
MUTED = "#556A77"
LINE = "#D5DFE5"
TEAL = "#147C78"
BLUE = "#3267B0"
GOLD = "#A76A13"
RED = "#AA5155"
PAPER = "#F3F6F8"
TITLES = ["Door", "Assembly line", "Counter wiping", "Wall drilling", "Bar counter",
          "Parallel shelves", "Laboratory", "Machine tending", "Server rack", "Two chambers"]


class Canvas:
    """Draw in screen-like coordinates while retaining vector text and arrows."""

    def __init__(self, width: int, height: int) -> None:
        """Create an exact-size white drawing surface with a top-left origin."""
        self.width, self.height = width, height
        self.figure = plt.figure(figsize=(width / 100, height / 100), dpi=100, facecolor="white")
        self.axes = self.figure.add_axes((0, 0, 1, 1))
        self.axes.set(xlim=(0, width), ylim=(height, 0), aspect="equal")
        self.axes.axis("off")

    def text(self, x: float, y: float, value: str, size: float = 28, color: str = INK,
             weight: str = "normal", **kwargs) -> None:
        """Add editable text whose font size is expressed in drawing pixels."""
        self.axes.text(x, y, value, fontsize=size * .72, color=color, weight=weight,
                       va="top", linespacing=1.45, zorder=5, **kwargs)

    def box(self, x: float, y: float, width: float, height: float, fill: str = PAPER,
            edge: str = "none", radius: float = 0, **kwargs) -> None:
        """Draw a rectangle or a gently rounded panel behind content."""
        patch = FancyBboxPatch((x, y), width, height, boxstyle=f"round,pad=0,rounding_size={radius}",
                               facecolor=fill, edgecolor=edge, linewidth=1.1, zorder=0, **kwargs)
        self.axes.add_patch(patch)

    def rule(self, x: float, y: float, width: float, color: str = LINE) -> None:
        """Separate figure regions with a fine horizontal rule."""
        self.axes.plot((x, x + width), (y, y), color=color, linewidth=1, zorder=1)

    def image(self, path: Path, x: float, y: float, width: float, height: float,
              background: str | None = None) -> None:
        """Fit a render without cropping geometry, recoloring or changing its aspect."""
        with Image.open(path) as source:
            picture = source.copy()
        if background:
            self.box(x, y, width, height, background)
        scale = min(width / picture.width, height / picture.height)
        draw_width, draw_height = picture.width * scale, picture.height * scale
        left, top = x + (width - draw_width) / 2, y + (height - draw_height) / 2
        self.axes.imshow(picture, extent=(left, left + draw_width, top + draw_height, top),
                         interpolation="lanczos", zorder=2)

    def arrow(self, points: list[tuple[float, float]], color: str = MUTED,
              dashed: bool = False) -> None:
        """Draw orthogonal workflow arrows with an unambiguous arrowhead."""
        for first, second in zip(points[:-2], points[1:-1]):
            self.axes.plot((first[0], second[0]), (first[1], second[1]), color=color,
                           linewidth=2, linestyle=(0, (4, 3)) if dashed else "-", zorder=3)
        patch = FancyArrowPatch(points[-2], points[-1], arrowstyle="-|>", mutation_scale=17,
                                color=color, linewidth=2, linestyle="--" if dashed else "-", zorder=3)
        self.axes.add_patch(patch)

    def section(self, letter: str, title: str, x: float, y: float, color: str = TEAL) -> None:
        """Label one of the four explanatory panels consistently."""
        self.box(x, y, 46, 46, color, radius=8)
        self.text(x + 23, y + 5, letter, 33, "white", "bold", ha="center")
        self.text(x + 62, y + 1, title, 38, weight="bold")

    def export(self, output: Path, name: str, *, dpi: int = 200) -> None:
        """Write a high-resolution PNG, editable SVG and vector-text PDF."""
        for extension in ("png", "svg", "pdf"):
            self.figure.savefig(output / f"{name}.{extension}", dpi=dpi, facecolor="white")
        plt.close(self.figure)
        print(f"Exported {name}: PNG, SVG, PDF", flush=True)


def primary(scene: dict, output: Path) -> Path:
    """Select the authored main camera, falling back to the first authored view."""
    camera = next((c for c in scene["cameras"] if c["main"]), scene["cameras"][0])
    return output / camera["image"]


def overview(manifest: dict, output: Path) -> None:
    """Explain benchmark coverage, real design primitives and the co-design workflow."""
    c = Canvas(2800, 1740)
    c.text(55, 40, "BYORobotSim", 65, weight="bold")
    c.text(720, 58, "A benchmark for robot embodiment and control co-design.", 34, MUTED)
    c.text(58, 135, "10 workspaces", 32, TEAL, "bold")
    c.text(375, 135, "30 layout variants", 32, TEAL, "bold")
    c.text(770, 135, f"{manifest['suite_count']} task suites", 32, TEAL, "bold")
    c.text(1115, 135, f"{manifest['task_count']} tasks", 32, TEAL, "bold")
    c.text(2745, 143, "All scene and hardware images rendered from benchmark assets", 24, MUTED, ha="right")
    c.rule(55, 203, 2690)

    c.section("A", "Workspace diversity", 55, 238)
    c.text(55, 301, "Every workspace has three layouts; the gallery shows layout01 / style01.", 26, MUTED)
    workspace_scenes = {(s["workspace"], s["layout"]): s for s in manifest["workspace_renders"]}
    for index, entry in enumerate(manifest["workspaces"]):
        x, y = 55 + (index % 5) * 305, 356 + (index // 5) * 270
        c.image(primary(workspace_scenes[entry["id"], "layout01"], output), x, y, 280, 192, "#101619")
        c.text(x, y + 205, f"{index + 1:02d}  {TITLES[index]}", 25, weight="bold")
        c.text(x, y + 242, f"3 layouts  ·  {len(entry['tasks'])} tasks", 23, MUTED)

    c.section("B", "Robot module library", 1640, 238, BLUE)
    c.text(1640, 301, "Connect rigid links, choose joint profiles, attach a terminal tool.", 26, MUTED)
    modules = {m["id"]: output / m["image"] for m in manifest["module_renders"]}
    top = [
        ("arm_3x1x1", "Link (arm)", "100 mm cell pitch"),
        ("joint_cybergear", "cybergear", "100 mm · 4 / 12 N·m"),
        ("joint_robstride03", "robstride03", "130 mm · 20 / 60 N·m"),
    ]
    for index, (identifier, title, detail) in enumerate(top):
        x = 1640 + index * 370
        c.box(x, 354, 340, 238, "#F3F6F8", radius=10)
        c.image(modules[identifier], x + 20, 366, 300, 133)
        c.text(x + 170, 511, title, 28, weight="bold", ha="center")
        c.text(x + 170, 551, detail, 22, MUTED, ha="center")
    tools = [
        ("tool_parallel_gripper", "Parallel gripper", "70 mm opening"),
        ("tool_polish_pad", "Polishing pad", "Ø100 mm contact pad"),
        ("tool_driller", "Driller", "Ø20 mm rod · 140 mm reach"),
    ]
    for index, (identifier, title, detail) in enumerate(tools):
        x = 1640 + index * 370
        c.box(x, 616, 340, 244, "#F3F6F8", radius=10)
        c.image(modules[identifier], x + 20, 628, 300, 139)
        c.text(x + 170, 780, title, 28, weight="bold", ha="center")
        c.text(x + 170, 820, detail, 22, MUTED, ha="center")
    c.text(1640, 885, "Also: passive joint. Torque labels: rated / maximum. Images shown at different scales.", 22, MUTED)

    c.rule(55, 940, 2690)
    c.section("C", "Environment-specific tasks", 55, 980)
    c.text(55, 1042, "Three difficulty categories with language, objects, initial states and success conditions.", 26, MUTED)
    for index, scene in enumerate(manifest["task_renders"]):
        x = 55 + index * 511
        difficulty = scene["difficulty"]
        accent = {"easy": TEAL, "medium": GOLD, "hard": RED}[difficulty]
        count = manifest["difficulty_tasks"][difficulty]
        suites = manifest["difficulty_suites"][difficulty]
        c.box(x, 1099, 485, 47, {"easy": "#EAF5F1", "medium": "#FBF2E4", "hard": "#FAECEC"}[difficulty], radius=6)
        c.text(x + 17, 1107, f"{difficulty.capitalize()}  ·  {count} tasks / {suites} suites", 27, accent, "bold")
        c.image(primary(scene, output), x, 1161, 485, 258, "#101619")
        c.text(x, 1438, scene["caption"], 28, weight="bold")
        c.text(x, 1481, ["Door articulation", "Object transfer", "Ordered articulation + placement"][index], 24, MUTED)
    c.box(55, 1548, 1508, 78, "#F1F5F6", radius=8)
    c.text(78, 1565, "Task views show the authored reset state, including scenario objects and open/closed joints.", 25, MUTED)

    c.section("D", "Embodiment–control co-design", 1640, 980, BLUE)
    c.text(1640, 1042, "A shared robot and mount design is evaluated across the selected suite.", 26, MUTED)
    c.box(1640, 1100, 1030, 155, "#EDF3FA", edge="#C8D8EC", radius=10)
    c.text(1663, 1115, "1  Embodiment optimization", 31, BLUE, "bold")
    c.text(1663, 1164, "robot_1.yaml … robot_N.yaml  +  mount.yaml", 26, weight="bold")
    c.text(1663, 1204, "Topology · link sizes · joints · tool · mount choice", 25, MUTED)
    c.image(modules["saved_robot"], 2400, 1108, 245, 143)
    c.arrow([(2155, 1255), (2155, 1292)], BLUE)
    c.box(1640, 1294, 1030, 115, "#EDF5F4", edge="#C8DFDA", radius=10)
    c.text(1663, 1310, "2  Control optimization", 31, TEAL, "bold")
    c.text(1663, 1357, "Task controller: observations → motion / tool actions", 26, MUTED)
    c.arrow([(2155, 1409), (2155, 1446)], TEAL)
    c.box(1640, 1448, 1030, 178, "#F4F6F8", edge=LINE, radius=10)
    c.image(primary(manifest["saved_design_render"], output), 1655, 1464, 260, 146, "#101619")
    c.text(1938, 1464, "3  Simulate & evaluate", 31, weight="bold")
    c.text(1938, 1514, "Success · task reward · effort · module cost", 25, MUTED)
    c.text(1938, 1558, "Measured feedback guides the next revision.", 24, MUTED)
    c.arrow([(2670, 1535), (2715, 1535), (2715, 1177), (2671, 1177)], BLUE)
    c.text(2744, 1430, "revise design", 23, BLUE, rotation=90)
    c.text(55, 1684, "Real MuJoCo renders throughout  •  Complete 30-layout atlas and module specifications supplied separately", 25, MUTED)
    c.text(2745, 1684, "Library snapshot · 09 Nov 2026", 24, MUTED, ha="right")
    c.export(output, "benchmark_overview")


def layout_atlas(manifest: dict, output: Path) -> None:
    """Show all ten workspaces and every compatible layout in a three-column atlas."""
    c = Canvas(2600, 4450)
    c.text(55, 35, "The complete workspace library", 62, weight="bold")
    c.text(55, 125, "10 workspaces × 3 authored layouts · style01 · unaltered production geometry and camera poses", 29, MUTED)
    positions = (330, 1080, 1830)
    for column, x in enumerate(positions):
        c.text(x + 355, 200, f"Layout {column + 1:02d}", 37, TEAL, "bold", ha="center")
    scenes = {(s["workspace"], s["layout"]): s for s in manifest["workspace_renders"]}
    for index, entry in enumerate(manifest["workspaces"]):
        top = 275 + index * 407
        c.text(55, top + 50, f"{index + 1:02d}", 45, TEAL, "bold")
        title = TITLES[index].replace(" ", "\n")
        c.text(55, top + 114, title, 32, weight="bold")
        c.text(55, top + 245, f"{len(entry['suites'])} suite(s)\n{len(entry['tasks'])} tasks", 25, MUTED)
        for column, x in enumerate(positions):
            scene = scenes[entry["id"], f"layout{column + 1:02d}"]
            c.image(primary(scene, output), x, top, 710, 355, "#101619")
            camera = next((cam for cam in scene["cameras"] if cam["main"]), scene["cameras"][0])
            c.text(x, top + 365, f"{entry['id']} / L{column + 1:02d} / {camera['camera']}", 21, MUTED)
        c.rule(55, top + 397, 2490)
    c.text(55, 4385, "Each image is an authored MuJoCo camera at the workspace initial state. No robot or task-only object is added to these views.", 25, MUTED)
    c.export(output, "workspace_layout_atlas", dpi=150)


def module_sheet(manifest: dict, output: Path) -> None:
    """Expose all actual module/tool profiles and an existing benchmark robot design."""
    c = Canvas(2600, 2230)
    c.text(55, 35, "Real modules, tools and robot design", 61, weight="bold")
    c.text(55, 126, "Resolved through RobotSpec → CompositeRobot → production MuJoCo serialization. Models shown at different scales.", 28, MUTED)
    modules = {m["id"]: output / m["image"] for m in manifest["module_renders"]}
    first = [
        ("arm_3x1x1", "Rigid link (arm)", "100 mm cell pitch; integer cell counts", "Shown: size_units [3, 1, 1]"),
        ("joint_cybergear", "cybergear", "100 × 100 × 100 mm · 0.413 kg", "4 N·m rated / 12 N·m maximum"),
        ("joint_robstride03", "robstride03", "130 × 130 × 130 mm · 1.000 kg", "20 N·m rated / 60 N·m maximum"),
        ("joint_passive", "Passive joint", "100 × 100 × 100 mm · 0.080 kg", "Unactuated revolute joint"),
    ]
    for index, (identifier, title, detail, second) in enumerate(first):
        x = 55 + index * 635
        c.box(x, 220, 600, 416, PAPER, radius=12)
        c.image(modules[identifier], x + 30, 244, 540, 220)
        c.text(x + 25, 486, title, 34, weight="bold")
        c.text(x + 25, 542, detail, 25, MUTED)
        c.text(x + 25, 583, second, 25, MUTED)
    c.text(55, 686, "Terminal end effectors", 39, BLUE, "bold")
    tool_details = [
        ("tool_parallel_gripper", "Parallel gripper", ["Two prismatic jaws; one logical action", "0–35 mm per jaw · 70 mm total opening", "Piper mesh assets with original inertias"]),
        ("tool_polish_pad", "Polishing pad", ["Ø100 mm pad · 114 mm total reach", "Fixed tool; no additional action dimension", "Foam appearance; rigid contact proxy"]),
        ("tool_driller", "Driller", ["Ø20 mm rod · 51 mm exposed length", "140 mm total reach from mounting face", "Fixed tool; no powered cutting simulation"]),
    ]
    for index, (identifier, title, details) in enumerate(tool_details):
        x = 55 + index * 850
        c.box(x, 755, 810, 615, PAPER, radius=12)
        c.image(modules[identifier], x + 35, 775, 740, 310)
        c.text(x + 30, 1110, title, 36, weight="bold")
        for row, detail in enumerate(details):
            c.text(x + 30, 1172 + row * 42, detail, 26, MUTED)
    c.text(55, 1414, "Each tool includes a real wrist camera: 640 × 480 RGB · 75° vertical FOV · 5 mm–5 m clipping.", 29, TEAL)
    c.rule(55, 1482, 2490)
    c.text(55, 1524, "A saved benchmark design", 40, weight="bold")
    c.image(modules["saved_robot"], 55, 1598, 790, 430)
    c.text(55, 2052, "Door suite · layout01 / style01 · 3 revolute joints", 28, MUTED)
    c.text(55, 2100, "A real delivered robot; rendered in its authored initial pose.", 26, MUTED)
    c.box(910, 1535, 765, 570, "#F4F6F8", radius=12)
    c.text(940, 1560, "robot_1.yaml (selected fields)", 29, BLUE, "bold")
    c.text(940, 1620,
           "modules:\n"
           "- {id: j1, type: joint,\n"
           "   profile: robstride03, rotation_face: +z}\n"
           "- {id: l1, type: arm,\n"
           "   size_units: [7, 1, 1]}\n"
           "- {id: hand, type: tool,\n"
           "   profile: parallel_gripper,\n"
           "   mount_face: -x, mount_twist_deg: 90}\n"
           "connections:\n"
           "- {a: j1:+z, b: l1:-z}", 24, family="DejaVu Sans Mono")
    c.box(1720, 1535, 825, 570, "#F4F6F8", radius=12)
    c.text(1750, 1560, "mount.yaml (complete)", 29, BLUE, "bold")
    c.text(1750, 1620,
           "schema_version: '1.0'\n"
           "robots:\n"
           "  arm:\n"
           "    robot: robot\n"
           "    mounts:\n"
           "      base:\n"
           "        role: primary\n"
           "        robot_face: base:-z\n"
           "        mount: m1", 25, family="DejaVu Sans Mono")
    c.text(55, 2180, "Full schema-valid module examples, the saved robot YAML, mount YAML and source-to-image mapping are included alongside this figure.", 26, MUTED)
    c.export(output, "module_and_tool_designs")


def main() -> None:
    """Generate the overview and two companion sheets from the render manifest."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "docs/figures/benchmark")
    args = parser.parse_args()
    output = args.output.resolve()
    manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
    overview(manifest, output)
    layout_atlas(manifest, output)
    module_sheet(manifest, output)


if __name__ == "__main__":
    main()
