"""Selected task suite, public workspace export, and shared simulation setup."""

from __future__ import annotations

import base64
from collections.abc import Mapping
from dataclasses import asdict
from importlib import import_module
import json
from pathlib import Path
import shutil
from typing import Any
import xml.etree.ElementTree as ET

from byorobotsim.controller import BaseController
from byorobotsim.embodiment_data import embodiment_root
from byorobotsim.mujoco_assets import externalize_meshes
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
from byorobotsim.sim.core.document_validation import load_validated_document, validate_document
from byorobotsim.sim.core.workspace_library import _require_style_supports_layout
from byorobotsim.tool_data import list_available_tool_profiles

from .config import CONTROL_TIMESTEP, RunConfig
from .protocol.wire import json_measurements
from .sandbox import Sandbox
from .services.hardware import HardwarePolicy


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
BENCHMARK_ROOT = REPOSITORY_ROOT / "benchmark/byorobotsim"
PACKAGE_ROOT = BENCHMARK_ROOT / "byorobotsim"
INPUT_ROOT = PACKAGE_ROOT / "envs"
ASSET_SUFFIXES = {
    ".json", ".xml", ".urdf", ".obj", ".mtl", ".stl", ".dae", ".ply",
    ".glb", ".gltf", ".bin", ".png", ".jpg", ".jpeg", ".webp", ".bmp",
    ".tga", ".hdr", ".exr", ".tif", ".tiff",
}


_PHYSICAL_INFO = {
    "time_sec", "simulation_device", "joint_ids", "joint_coordinate_types", "action_ids",
    "robot_ids", "joint_ids_by_robot", "action_ids_by_robot", "physics_steps_per_action",
    "success", "failure",
}


def _source(path: Path, root: Path = BENCHMARK_ROOT) -> Path:
    """Require an existing benchmark input without following an exported symlink."""
    if path.is_symlink():
        raise ValueError(f"Cannot export a symlink: {path}")
    if not path.resolve(strict=True).is_relative_to(root.resolve()):
        raise ValueError(f"Input is outside the selected source directory: {path}")
    return path


def _copy_tree(
    source: Path, destination: Path, suffixes: set[str], *, root: Path = BENCHMARK_ROOT,
) -> None:
    """Copy an allowlisted SDK or asset tree, excluding code caches and hidden files."""
    def ignore(directory: str, names: list[str]) -> list[str]:
        """Filter files by purpose and reject symlinks before copying their contents."""
        excluded = []
        for name in names:
            path = Path(directory) / name
            if name.startswith(".") or name in {"__pycache__", "preview", "solutions"}:
                excluded.append(name)
            elif _source(path, root).is_file() and path.suffix.lower() not in suffixes:
                excluded.append(name)
        return excluded

    shutil.copytree(_source(source, root), destination, ignore=ignore)


def _selected_yaml(directory: Path, identifier: str, schema: str) -> tuple[Path, Mapping[str, Any]]:
    """Load the requested YAML source directly and check its declared identifier."""
    matches = [directory / f"{identifier}{suffix}" for suffix in (".yaml", ".yml")
               if (directory / f"{identifier}{suffix}").exists()]
    if len(matches) != 1:
        raise ValueError(f"Expected one {directory.name} source for '{identifier}' in {directory}")
    path = _source(matches[0])
    document = load_validated_document(path, schema_name=schema)
    if document["id"] != identifier:
        raise ValueError(f"Source ID must match '{identifier}': {path}")
    return path, document


def _asset_directories(document: Any, source: Path) -> set[Path]:
    """Find directly declared asset roots, including assets shared by sibling suites."""
    directories: set[Path] = set()
    if isinstance(document, dict):
        for key, value in document.items():
            if key == "path" and isinstance(value, str):
                if Path(value).is_absolute():
                    raise ValueError(f"Asset paths must be relative: {source}: {value}")
                path = _source(source.parent / value).resolve()
                relative = path.relative_to(INPUT_ROOT.resolve())
                # Keep the original task/workspace package layout so ../ references survive.
                if (len(relative.parts) < 3 or relative.parts[0] not in {"task", "workspace"}
                        or relative.parts[2] not in {"assets", "textures"}):
                    raise ValueError(f"Expected a benchmark asset or texture path: {source}: {value}")
                directories.add(INPUT_ROOT.joinpath(*relative.parts[:3]))
            else:
                directories.update(_asset_directories(value, source))
    elif isinstance(document, list):
        for value in document:
            directories.update(_asset_directories(value, source))
    return directories


class _MetadataController(BaseController):
    """Extract only the generic controller context without submitted Python hooks."""

    requires_privileged_obs = True
    planning_backend = "mujoco"

    def control(self, obs: Any) -> Any:
        """Prevent the metadata adapter from being executed as a task controller."""
        raise NotImplementedError


class _SensorController(BaseController):
    """Build action and robot joint metadata without invoking scene planning exports."""

    def control(self, obs: Any) -> Any:
        """Keep the metadata adapter out of task execution."""
        raise NotImplementedError


class TaskSuite:
    """Load a validated assignment and export its public files during construction.

    The same instance supplies metadata and environments to trials and final evaluation.
    Construction requires a fresh output path and may fail validation or filesystem export.
    """

    def __init__(self, config: RunConfig, sandbox: Sandbox) -> None:
        self.config = config
        self.sandbox = sandbox
        self._load_selection()
        self.hardware = HardwarePolicy(config.robot_kind, self.eef_tool)
        config.output.mkdir(parents=True, mode=0o700)
        with (config.output / "config.json").open("x", encoding="utf-8") as stream:
            stream.write(json.dumps(asdict(config), default=str, indent=2, allow_nan=False) + "\n")
        config.result_dir.mkdir(mode=0o700)
        sandbox.prepare()
        (sandbox.work / "design").mkdir()
        self._copy_inputs()
        self._copy_runtime()
        self._write_instructions()

    def _load_selection(self) -> None:
        """Validate all selected documents and resolve their assets before creating output."""
        config, sandbox = self.config, self.sandbox
        if sandbox.root != config.sandbox_dir:
            raise ValueError("Sandbox root must match the configured run directory")
        for identifier in (config.suite, config.layout, config.style):
            if identifier in {".", ".."} or Path(identifier).name != identifier:
                raise ValueError(f"Selection must be a single identifier: {identifier}")
        if config.output.resolve().is_relative_to(BENCHMARK_ROOT.resolve()):
            raise ValueError("--output must be outside the benchmark source directory")

        suite_root = INPUT_ROOT / "task" / config.suite
        suite_source = _source(suite_root / "suite.json")
        suite = json.loads(suite_source.read_text(encoding="utf-8"))
        validate_document(suite, schema_name="task.suite.schema.yaml", source=suite_source)
        expected = f"suite{suite['workspace'].split('_', 1)[0]}-{suite['difficulty']}-{suite['number']}"
        if (suite["id"] != config.suite or expected != config.suite
                or suite["workspace"].split("_", 1)[1] != suite["workspace_type"]):
            raise ValueError(f"Suite identity and workspace must match its folder: {suite_source}")
        if suite["eef_tool"] not in list_available_tool_profiles():
            raise ValueError(f"Required eef_tool profile is not installed: {suite['eef_tool']}")

        workspace_root = INPUT_ROOT / "workspace" / suite["workspace"]
        layout, layout_document = _selected_yaml(
            workspace_root / "layouts", config.layout, "workspace.layout.schema.yaml",
        )
        style, style_document = _selected_yaml(
            workspace_root / "styles", config.style, "workspace.style.schema.yaml",
        )
        if any(document["workspace_type"] != suite["workspace_type"]
               for document in (layout_document, style_document)):
            raise ValueError("Selected layout/style must use the suite's workspace type")
        _require_style_supports_layout((style, style_document), (layout, layout_document))

        tasks = sorted((*suite_root.glob("*.yaml"), *suite_root.glob("*.yml")))
        if not tasks:
            raise ValueError(f"Selected suite contains no task YAML files: {suite_root}")
        documents = [(layout, layout_document), (style, style_document)]
        task_ids: set[str] = set()
        for task in tasks:
            document = load_validated_document(_source(task), schema_name="task.schema.yaml")
            if (document["id"] != task.stem or document["id"] in task_ids
                    or document["workspace_type"] != suite["workspace_type"]):
                raise ValueError(f"Task identity and workspace must match its suite: {task}")
            task_ids.add(document["id"])
            documents.append((task, document))
        assets: set[Path] = set()
        for source, document in documents:
            assets.update(_asset_directories(document, source))
        for root in (suite_root, workspace_root):
            for name in ("assets", "textures"):
                if (root / name).exists():
                    assets.add(root / name)

        arm = embodiment_root() / "arms" / ("ur5-wsg" if config.robot_kind == "ur5" else "franka-panda")
        if config.robot_kind != "modular":
            filenames = (("config.yml", "ur5_wsg_gripper.urdf", "ur5.srdf") if config.robot_kind == "ur5"
                         else ("config.yml", "panda.urdf", "panda.srdf"))
            for filename in filenames:
                _source(arm / filename, arm)
        self.tasks = tuple(sorted(task_ids))
        self.eef_tool = suite["eef_tool"]
        self.cameras = tuple(item["id"] for item in layout_document.get("cameras", []))
        self.main_camera = layout_document.get("main_camera_id") or next(iter(self.cameras), None)
        self.mount_ids = tuple(item["id"] for item in layout_document.get("mounts", []))
        self._suite_source, self._suite = suite_source, suite
        self._layout, self._style = layout, style
        self._task_paths, self._assets, self._arm = tasks, assets, arm

    def _copy_inputs(self) -> None:
        """Prepare mode-specific scene inputs and the common hardware interface."""
        from .inputs import prepare_inputs

        prepare_inputs(self)
        public = self.sandbox.public
        _copy_tree(PACKAGE_ROOT / "tool_profiles" / self.eef_tool,
                   public / "tool_profiles" / self.eef_tool, ASSET_SUFFIXES)
        if self.config.robot_kind != "modular":
            name = "ur5-wsg" if self.config.robot_kind == "ur5" else "franka-panda"
            _copy_tree(self._arm, public / f"embodiments/arms/{name}",
                       ASSET_SUFFIXES | {".yaml", ".yml", ".srdf"}, root=self._arm)

    def _copy_runtime(self) -> None:
        """Install the public controller SDK, isolated clients, worker, and assignment skill."""
        public = self.sandbox.public
        sdk = public / "sdk/byorobotsim"
        (sdk / "sim/core").mkdir(parents=True)
        for filename in ("__init__.py", "sim/__init__.py", "sim/core/__init__.py"):
            (sdk / filename).write_text('"""Public controller and document validation SDK."""\n', encoding="utf-8")
        if self.config.controller_api == "base":
            from .base_runtime import copy_controller_sdk

            copy_controller_sdk(PACKAGE_ROOT, sdk)
        else:
            _copy_tree(PACKAGE_ROOT / "controller", sdk / "controller", {".py"})
        shutil.copy2(_source(PACKAGE_ROOT / "mujoco_assets.py"), sdk / "mujoco_assets.py")
        _copy_tree(PACKAGE_ROOT / "schemas", sdk / "schemas", {".yaml", ".yml"})
        shutil.copy2(_source(PACKAGE_ROOT / "sim/core/document_validation.py"), sdk / "sim/core")
        shutil.copy2(_source(PACKAGE_ROOT / "sim/core/physics_defaults.json"), public / "physics_defaults.json")
        for source_name, target_name in (("wire.py", "codesign_protocol.py"), ("simulator.py", "simulator.py"),
                                         ("context.py", "planning_context.py"), ("rgbd.py", "rgbd.py")):
            shutil.copy2(REPOSITORY_ROOT / "codesign/coding/protocol" / source_name, public / target_name)
        worker = "base_worker.py" if self.config.controller_api == "base" else "worker.py"
        shutil.copy2(REPOSITORY_ROOT / "codesign/coding/evaluation" / worker, public / "controller_worker.py")
        skill_name = f"deploy-{self.config.robot_kind}"
        skill = public / ".agents/skills" / skill_name
        skill.mkdir(parents=True)
        if self.config.controller_api == "base":
            from .base_runtime import write_skill

            write_skill(skill / "SKILL.md", self.config, REPOSITORY_ROOT)
        elif self.config.input_type == "rgbd":
            source = REPOSITORY_ROOT / "docs/coding/rgbd-skill.md"
            (skill / "SKILL.md").write_text(
                source.read_text(encoding="utf-8").replace("name: deploy-rgbd", f"name: {skill_name}"),
                encoding="utf-8",
            )
        else:
            shutil.copy2(REPOSITORY_ROOT / "codesign/coding/.skills" / skill_name / "SKILL.md", skill / "SKILL.md")

    def _write_instructions(self) -> None:
        """Describe the fixed design assignment and current runtime availability in both languages."""
        config, sandbox = self.config, self.sandbox
        if config.input_type == "rgbd":
            self._write_rgbd_instructions()
            return
        suite, tasks = self._suite, self._task_paths
        layout, style = self._layout, self._style
        public_root = Path("/opt/codesign")
        suite_path = public_root / "inputs/task" / config.suite / "suite.json"
        layout_path = public_root / "inputs" / layout.relative_to(INPUT_ROOT)
        style_path = public_root / "inputs" / style.relative_to(INPUT_ROOT)
        task_lines = "\n".join(f"- `{path.stem}`: `{public_root / 'inputs' / path.relative_to(INPUT_ROOT)}`"
                               for path in tasks)
        settings = (
            f"Suite: `{config.suite}`; workspace: `{suite['workspace']}`; "
            f"layout/style: `{config.layout}` / `{config.style}`.\n"
            f"Hardware policy: `{config.robot_kind}`; required eef_tool: `{suite['eef_tool']}`.\n"
            f"Trial seeds: {', '.join(map(str, config.trial_seeds))}; "
            f"trial resets across all tasks: {config.max_trials}.\n"
            f"Episode horizon: {config.episode_seconds:g} simulated seconds; "
            f"design budget: {config.wall_seconds} wall seconds.\n"
            f"Final seeds: {', '.join(map(str, config.score_seeds))}; "
            f"controller request timeout: {config.controller_timeout} seconds.\n"
        )
        for language, filename in (("en", "AGENTS.md"), ("zh", "AGENTS-zh.md")):
            if language == "en":
                instructions = (
                    "# Robot design assignment\n\n"
                    "Use $deploy-modular at `/opt/codesign/.agents/skills/deploy-modular/SKILL.md`.\n\n"
                    "All selected tasks share the same hardware and mount. Every tool module must use "
                    "the required eef_tool; multiple instances may share this profile.\n\n"
                    "Deliver `/work/design/mount.yaml`, contiguous `robot_1.yaml` through `robot_n.yaml`, "
                    "and `controllers/<task_id>.py` for every task below. For one modular file, use mount "
                    "hardware key `robot`; with multiple files use filename stems `robot_1`, `robot_2`, and so on.\n\n"
                )
                runtime = (
                    "The launcher checks isolation, starts services, and runs one supervised design session. "
                    "After the session, the host freezes expected artifacts and scores every task/final seed "
                    "with fresh offline workers, then writes videos and reports under result/. "
                    "Only submitted hardware, mount and each task's standalone controller are retained. "
                    "Use `from simulator import Simulator`; reset/step/render/close run through the host service. "
                    "Intermediate steps return observations and physical diagnostics; completed episodes "
                    "also return cumulative reward, success/failure, final evaluator metrics, and stop reason. "
                    "Stop stepping when reply['done'] is true and inspect reply['result']. "
                    "close() returns the cached result, or finalizes an unfinished episode. "
                    "Every accepted reset request consumes a trial, including invalid candidates; trial seeds cycle.\n"
                )
            else:
                instructions = (
                    "# 机器人设计任务\n\n"
                    "使用 `/opt/codesign/.agents/skills/deploy-modular/SKILL.md` 中的机器人设计技能。\n\n"
                    "所有选定任务共享硬件和安装配置。每个工具模块必须使用指定的 eef_tool，"
                    "多个实例可以共享该 profile。\n\n"
                    "在 `/work/design/` 下交付 `mount.yaml`、连续编号的 `robot_1.yaml` 至 `robot_n.yaml`，"
                    "以及每个任务的 `controllers/<task_id>.py`。只有一个模块化文件时，mount.yaml 使用硬件 key `robot`；"
                    "多个文件时使用与文件名一致的 key，例如 `robot_1`、`robot_2`。\n\n"
                )
                runtime = (
                    "启动器先检查隔离，再启动服务和一个受监督的设计会话。会话结束后，宿主冻结规定文件，"
                    "使用独立离线 worker 对所有任务和最终种子评分，并在 result/ 中保存视频和报告。"
                    "只保留提交的硬件、安装配置及每个任务的独立控制器。"
                    "使用 `from simulator import Simulator`，通过宿主执行 reset/step/render/close。"
                    "中间步骤返回观测和物理诊断；回合结束后还返回累计奖励、成功/失败、最终评估指标及停止原因。"
                    "reply['done'] 为真时停止动作并读取 reply['result']。close() 返回缓存结果，或结束尚未完成的回合。"
                    "每个接受的 reset 请求（包括无效候选）都会消耗一次尝试，尝试种子按列表循环。\n"
                )
            if config.robot_kind == "ur5":
                if language == "en":
                    instructions = (
                        "# UR5 deployment assignment\n\n"
                        "Use $deploy-ur5 at `/opt/codesign/.agents/skills/deploy-ur5/SKILL.md`.\n\n"
                        "All selected tasks share one to eight instances of the installed UR5 with WSG tool, "
                        "using one robot.yaml with the required replacement tool. Each instance uses hardware "
                        "key robot and its own primary base mount, optional mount_yaw in radians about the "
                        "surface normal, and reset pose in mount.yaml. Preserve arm hardware and physics.\n\n"
                        "Deliver `/work/design/robot.yaml`, `/work/design/mount.yaml`, and "
                        "`controllers/<task_id>.py` for every task below. Do not report module cost.\n\n"
                    )
                else:
                    instructions = (
                        "# UR5 部署任务\n\n"
                        "使用 `/opt/codesign/.agents/skills/deploy-ur5/SKILL.md`。\n\n"
                        "所有任务共享一至八个已安装 UR5 实例，使用同一份带指定替换工具的 robot.yaml。"
                        "每个实例使用硬件 key robot，并在 mount.yaml 中分别指定 base 主安装点、"
                        "可选的绕表面法线旋转角 mount_yaw（弧度）及复位姿态。保留机械臂硬件和物理参数。\n\n"
                        "交付 `/work/design/robot.yaml`、`/work/design/mount.yaml` 和每个任务的 "
                        "`controllers/<task_id>.py`。不报告模块成本。\n\n"
                    )
            elif config.robot_kind != "modular":
                if language == "en":
                    instructions = (
                        "# Franka deployment assignment\n\n"
                        "Use $deploy-franka at `/opt/codesign/.agents/skills/deploy-franka/SKILL.md`.\n\n"
                        "All selected tasks share one to eight instances of the installed Franka Panda, "
                        "using one robot.yaml with the required replacement tool. Each instance uses hardware "
                        "key robot and its own primary base mount, optional mount_yaw in radians about the "
                        "surface normal, and reset pose in mount.yaml. Preserve arm hardware and physics.\n\n"
                        "Deliver `/work/design/robot.yaml`, `/work/design/mount.yaml`, and "
                        "`controllers/<task_id>.py` for every task below. Do not report module cost.\n\n"
                    )
                else:
                    instructions = (
                        "# Franka 部署任务\n\n"
                        "使用 `/opt/codesign/.agents/skills/deploy-franka/SKILL.md`。\n\n"
                        "所有任务共享一至八个已安装 Franka Panda 实例，使用同一份带指定替换工具的 robot.yaml。"
                        "每个实例使用硬件 key robot，并在 mount.yaml 中分别指定 base 主安装点、"
                        "可选的绕表面法线旋转角 mount_yaw（弧度）及复位姿态。保留机械臂硬件和物理参数。\n\n"
                        "交付 `/work/design/robot.yaml`、`/work/design/mount.yaml` 和每个任务的 "
                        "`controllers/<task_id>.py`。不报告模块成本。\n\n"
                    )
            if config.robot_kind == "adaptive-franka":
                if language == "en":
                    instructions = (
                        "# Adaptive Franka deployment assignment\n\n"
                        "Use $deploy-adaptive-franka at "
                        "`/opt/codesign/.agents/skills/deploy-adaptive-franka/SKILL.md`.\n\n"
                        "All tasks share one robot.yaml with the installed Franka Panda, its required tool, "
                        "and an optional base_structure made only of rigid arm modules. Use freeform support "
                        "geometry when repositioning the base improves reachability or clearance. Without a "
                        "support, mount directly through robot_frame: base. With a support, attach the Franka "
                        "base to an unused structure face and mount through unused root-module frames named "
                        "base_structure/<root_module>:<face>. Use one to eight identical instances. Each instance "
                        "may set mount_yaw and a reset pose. Preserve Franka hardware and physics.\n\n"
                        "Deliver `/work/design/robot.yaml`, `/work/design/mount.yaml`, and "
                        "`controllers/<task_id>.py` for every task. Module cost covers only support blocks "
                        "and is zero without a support.\n\n"
                    )
                else:
                    instructions = (
                        "# Adaptive Franka 部署任务\n\n"
                        "使用 `/opt/codesign/.agents/skills/deploy-adaptive-franka/SKILL.md`。\n\n"
                        "所有任务共享一份 robot.yaml，包含已安装 Franka Panda、指定工具，以及可选的 "
                        "base_structure。当调整基座位置有助于可达性或避障时，可自由设计刚性 arm 模块支架。"
                        "不使用支架时，通过 robot_frame: base 直接安装。使用支架时，通过未占用面连接 Franka 的 base，"
                        "并通过 base_structure/<root_module>:<face> 根模块未占用面安装到工作空间。"
                        "允许一至八个相同实例。"
                        "每个实例可设置 mount_yaw 和复位姿态。保留 Franka 硬件和物理参数。\n\n"
                        "交付 `/work/design/robot.yaml`、`/work/design/mount.yaml` 和每个任务的 "
                        "`controllers/<task_id>.py`。模块成本仅计算支架模块，无支架时为零。\n\n"
                    )
            inputs = f"\n`{suite_path}`\n`{layout_path}`\n`{style_path}`\n\n{task_lines}\n\n"
            (sandbox.work / filename).write_text(
                instructions + settings + inputs + runtime, encoding="utf-8",
            )
        if config.controller_api == "base":
            from .base_runtime import append_instructions

            append_instructions(sandbox.work)

    def _write_rgbd_instructions(self) -> None:
        """Describe the sensor-only assignment without referencing private scene files."""
        config = self.config
        skill = f"deploy-{config.robot_kind}"
        hardware = "contiguous robot_1.yaml through robot_n.yaml" if config.robot_kind == "modular" else "robot.yaml"
        instructions = (
            "# RGB-D robot design assignment\n\n"
            f"Use ${skill} at `/opt/codesign/.agents/skills/{skill}/SKILL.md`.\n\n"
            f"Input type: rgbd. Hardware policy: {config.robot_kind}; required eef_tool: {self.eef_tool}.\n"
            "Read `/opt/codesign/inputs/manifest.json` for natural-language goals, task IDs, "
            "permitted mount IDs and calibrated initial RGB-D views. Mount IDs are attachment "
            "selectors only; infer scene geometry from pixels and metric depth.\n\n"
            f"Deliver `/work/design/mount.yaml`, {hardware}, and standalone "
            "`/work/design/controllers/<task_id>.py` for every listed task. "
            "Hardware, mounts and reset poses are shared across tasks. For one modular file, mount entries "
            "use hardware key `robot`; with multiple modular files, use filename keys `robot_1`, `robot_2`, etc. "
            "Imported Franka/UR5 hardware uses the single key `robot`.\n\n"
            f"Trial seeds: {', '.join(map(str, config.trial_seeds))}; reset budget: {config.max_trials}.\n"
            f"Episode horizon: {config.episode_seconds:g} simulated seconds; "
            f"design budget: {config.wall_seconds} wall seconds.\n"
            f"Controller request timeout: {config.controller_timeout} seconds.\n\n"
            "Use `Simulator.reset`, `step`, `observe` and `render_rgbd` for calibrated sensor "
            "observations and robot proprioception. Scene DSL, MJCF, privileged task state, "
            "contact identities and detailed evaluator metrics are unavailable. "
            "Terminal feedback includes aggregate reward, success/failure and accounting. "
            "Final controllers run offline on fresh scoring seeds with the same sensor contract.\n"
        )
        for filename in ("AGENTS.md", "AGENTS-zh.md"):
            (self.sandbox.work / filename).write_text(instructions, encoding="utf-8")
        if config.controller_api == "base":
            from .base_runtime import append_instructions

            append_instructions(self.sandbox.work)

    def make_environment(
        self, task: str, hardware: Any, mount: Path, seed: int, *, visual: bool = False,
    ) -> Any:
        """Construct the selected ground-truth task using fixed workspace and episode settings."""
        config = self.config
        if task not in self.tasks:
            raise ValueError(f"Task is outside the selected suite: {task}")
        package = import_module("byorobotsim.envs.task." + config.suite.replace("-", "_"))
        matches = [kind for kind in package.TASK_TYPES if kind.TASK_ID == task]
        if len(matches) != 1:
            raise ValueError("Selected task is not uniquely registered")
        kind = matches[0]
        rgbd = config.input_type == "rgbd"
        if rgbd:
            from .inputs.rgbd import DepthCameraTask

            kind = type(f"RGBD{kind.__name__}", (DepthCameraTask, kind), {})
        return kind(
            robot_path=hardware, mount_path=mount, workspace_layout=config.layout,
            workspace_style=config.style, workspace_seed=seed, engine="mujoco",
            sim_config=SimulationConfig(headless=True, graphics=True),
            gym_config=RobotGymnasiumConfig(
                control_timestep=CONTROL_TIMESTEP, max_episode_time_sec=config.episode_seconds,
                allow_privileged_obs=not rgbd, enable_visual=visual or rgbd,
            ),
        )

    def controller_context(self, env: Any, seed: int) -> dict[str, Any]:
        """Embed referenced geometry bytes and replace host filenames with portable asset names."""
        if self.config.input_type == "rgbd":
            context = _SensorController.from_environment(env).context
            context.update(input_type="rgbd", episode_seed=seed,
                           cameras=list(self.cameras), main_camera=self.main_camera)
            if self.config.controller_api == "base":
                context["controller_api"] = "base"
            return context
        context = _MetadataController.from_environment(env).context
        context.update(episode_seed=seed, cameras=list(self.cameras), main_camera=self.main_camera)
        if self.config.controller_api == "base":
            context["controller_api"] = "base"
        planning = context["planning"]
        tree = ET.fromstring(planning["scene_xml"])
        binary_meshes = externalize_meshes(tree)
        compiler = tree.find("compiler")
        directories = {} if compiler is None else dict(compiler.attrib)
        if compiler is not None:
            for name in ("meshdir", "texturedir", "assetdir"):
                compiler.attrib.pop(name, None)
        assets = {name: base64.b64encode(data).decode("ascii") for name, data in binary_meshes.items()}
        names: dict[Path, str] = {}
        for element in tree.iter():
            filename = element.get("file")
            if filename is None:
                continue
            if filename in binary_meshes:
                continue
            path = Path(filename)
            if not path.is_absolute():
                kind = "texturedir" if element.tag == "texture" else "meshdir"
                path = Path(directories.get(kind, directories.get("assetdir", "."))) / path
            path = path.resolve(strict=True)
            if path not in names:
                name = f"asset_{len(names):04d}{path.suffix}"
                names[path] = name
                assets[name] = base64.b64encode(path.read_bytes()).decode("ascii")
            element.set("file", names[path])
        planning["scene_xml"] = ET.tostring(tree, encoding="unicode")
        planning["asset_files"] = assets
        return context

    def agent_observation(self, env: Any, observation: Mapping[str, Any]) -> dict[str, Any]:
        """Allow only robot proprioception and calibrated images across the RGB-D boundary."""
        if self.config.input_type != "rgbd":
            return observation
        from .protocol.rgbd import camera_observation

        return {
            **{key: observation[key] for key in ("joint_position", "joint_velocity", "joint_effort")},
            "rgbd": {camera: camera_observation(env.runtime.capture_camera(camera)) for camera in self.cameras},
        }

    def metrics(self, info: Mapping[str, Any]) -> dict[str, Any]:
        """Keep evaluator metrics while excluding physical bookkeeping and fixed-arm cost."""
        excluded = _PHYSICAL_INFO | ({"module_cost"} if self.config.robot_kind in {"franka", "ur5"} else set())
        return json_measurements({key: value for key, value in info.items() if key not in excluded})
