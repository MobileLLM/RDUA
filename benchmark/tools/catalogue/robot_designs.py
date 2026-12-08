"""Read saved robot design results and locate their demos and scene inputs."""

from __future__ import annotations

import json
from pathlib import Path
import re
from typing import Any
from urllib.parse import quote

from .catalog import TASK_ROOT, display_title, read_yaml


VARIANT_ID = re.compile(r"L([0-9]{2,})S([0-9]{2,})")
SAMPLE_ID = re.compile(r"[0-9]{3,}")
TRIAL_ID = re.compile(r"[0-9]{3,}")
RUN_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.+-]*")
DEFAULT_ROBOT_DIR = Path(__file__).resolve().parents[3] / ".log"
DESIGN_KINDS = ("robots", "franka", "adaptive-franka", "ur5")
METADATA_FIELDS = (
    "input_type", "ground_truth_eef_tools", "robot_count", "process_started_at", "process_finished_at",
    "total_design_duration", "trial_count", "model",
    "total_input_tokens", "total_cached_input_tokens", "total_output_tokens",
    "total_reasoning_output_tokens", "total_tokens", "token_usage_source",
    "token_usage_scope", "token_usage_notes",
    "total_cost_usd", "token_cost_notes",
)


def design_logs(robot_dir: Path = DEFAULT_ROBOT_DIR) -> list[Path]:
    """Find published run results and legacy numbered design logs under the selected root."""
    logs = [path for path in robot_dir.glob("**/result/results.log")
            if RUN_ID.fullmatch(path.parent.parent.name) and VARIANT_ID.fullmatch(path.parents[2].name)]
    logs.extend(path for kind in DESIGN_KINDS for path in robot_dir.glob(f"**/{kind}/*/*/results.log")
                if SAMPLE_ID.fullmatch(path.parent.name) and VARIANT_ID.fullmatch(path.parent.parent.name))
    return sorted(path for path in logs if path.resolve().is_relative_to(robot_dir.resolve()))


def design_directory(design: dict[str, Any]) -> Path:
    """Locate the artifact directory for a discovered design."""
    if "directory" in design:
        return Path(design["directory"])
    return TASK_ROOT / design["suite"] / design.get("kind", "robots") / design["variant"] / design["id"]


def trial_directories(run_directory: Path) -> list[Path]:
    """Find recorded trial folders in either supported run artifact layout."""
    roots = (run_directory / "sandbox/private/trials", run_directory / "private/trials")
    directories: dict[str, Path] = {}
    for root in roots:
        if not root.is_dir():
            continue
        for directory in sorted(root.iterdir()):
            if (directory.is_dir() and TRIAL_ID.fullmatch(directory.name)
                    and (directory / "mount.yaml").is_file()
                    and any(directory.glob("robot*.yaml"))):
                directories.setdefault(directory.name, directory)
    return [directories[key] for key in sorted(directories)]


def scene_candidates(run_directory: Path) -> list[dict[str, str]]:
    """List the final robot and trials that have enough files to build a scene."""
    candidates = [{"id": "final", "title": "Final candidate"}]
    candidates.extend({"id": directory.name, "title": f"Trial {directory.name}"}
                      for directory in trial_directories(run_directory))
    return candidates


def candidate_directory(design: dict[str, Any], candidate_id: str) -> Path:
    """Resolve a selected candidate only from the design's discovered scene options."""
    candidate_ids = {candidate["id"] for candidate in design.get("candidates", [{"id": "final"}])}
    if candidate_id not in candidate_ids:
        raise ValueError("Unknown robot candidate")
    if candidate_id == "final":
        return design_directory(design)
    directory = design_directory(design)
    run_directory = directory.parent if directory.name in {"result", "final"} else directory
    trial = next((path for path in trial_directories(run_directory) if path.name == candidate_id), None)
    if trial is None:
        raise ValueError("Robot candidate is no longer available")
    return trial


def candidate_sources(run_directory: Path) -> list[Path]:
    """Return trial files used to refresh catalogue discovery while a run is active."""
    roots = (run_directory / "sandbox/private/trials", run_directory / "private/trials")
    return sorted(path for root in roots if root.is_dir()
                  for trial in root.iterdir() if trial.is_dir()
                  for path in (*trial.glob("mount.yaml"), *trial.glob("robot*.yaml")) if path.is_file())


def demo_path(suite: str, variant: str, sample: str, filename: str, *, kind: str = "robots",
              robot_dir: Path = DEFAULT_ROBOT_DIR) -> Path | None:
    """Resolve only MP4 files inside a saved result's demo directory."""
    if (kind not in DESIGN_KINDS or suite in {"", ".", ".."}
            or Path(suite).name != suite or not VARIANT_ID.fullmatch(variant) or not RUN_ID.fullmatch(sample)
            or Path(filename).name != filename or Path(filename).suffix != ".mp4"):
        return None
    candidates = [robot_dir / suite / variant / sample / "result" / "demo"]
    if SAMPLE_ID.fullmatch(sample):
        candidates.append(robot_dir / suite / kind / variant / sample / "demo")
    for candidate in candidates:
        directory = candidate.resolve()
        path = (directory / filename).resolve()
        if (directory.is_relative_to(robot_dir.resolve()) and path.parent == directory
                and path.suffix == ".mp4" and path.is_file()):
            return path
    return None


def discover_designs(catalogue: dict[str, Any], robot_dir: Path = DEFAULT_ROBOT_DIR) -> None:
    """Attach saved designs to their compatible workspace variants."""
    entries = {entry["workspace_type"]: entry for entry in catalogue["workspaces"]}
    for entry in entries.values():
        entry["robot_designs"] = []
    for log in design_logs(robot_dir):
        try:
            design = read_design(log, robot_dir=robot_dir)
            design["source"] = log.parent.relative_to(robot_dir).as_posix()
            entry = entries.get(design["workspace_type"])
            if entry and design["style"] in entry["compatible_styles"].get(design["layout"], ()):
                entry["robot_designs"].append(design)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            catalogue["errors"].append(f"Could not read robot design {log.relative_to(robot_dir)}: {exc}")


def read_report(log: Path, robot_dir: Path) -> dict[str, Any]:
    """Adapt a published coding report to the catalogue's design and episode fields."""
    report = json.loads(log.with_name("report.json").read_text(encoding="utf-8"))
    sample, variant, suite = log.parents[1].name, log.parents[2].name, log.parents[3].name
    match = VARIANT_ID.fullmatch(variant)
    if not match or not RUN_ID.fullmatch(sample):
        raise ValueError("Expected <suite>/<variant>/<run>/result/results.log")
    layout, style = (f"layout{match[1]}", f"style{match[2]}")
    if (report.get("suite"), report.get("layout"), report.get("style")) != (suite, layout, style):
        raise ValueError("The suite, layout or style in report.json does not match the run folder")
    robot_kind = report.get("robot_kind")
    if robot_kind == "mobile-franka":
        robot_kind = "adaptive-franka"
    if robot_kind not in {"modular", "franka", "adaptive-franka", "ur5"}:
        raise ValueError(f"Unknown robot kind {robot_kind!r}")
    kind = robot_kind if robot_kind != "modular" else "robots"
    episodes = report.get("episodes", [])
    mount_path = log.with_name("mount.yaml")
    manifest = read_yaml(mount_path) if mount_path.is_file() else None
    usage, cost = report.get("token_usage") or {}, report.get("token_cost") or {}
    input_type = report.get("input_type")
    if input_type is None:
        config_path = log.parent.parent / "config.json"
        try:
            config = json.loads(config_path.read_text(encoding="utf-8"))
        except (OSError, UnicodeError, json.JSONDecodeError):
            config = {}
        input_type = config.get("input_type") if isinstance(config, dict) else None
        if input_type is None:
            input_type = "ground_truth"
    metadata = dict.fromkeys(METADATA_FIELDS)
    metadata.update(input_type=input_type, ground_truth_eef_tools=report.get("eef_tool"),
                    robot_count=len(manifest["robots"]) if manifest is not None else None,
                    total_design_duration=report.get("session", {}).get("elapsed_seconds"),
                    trial_count=report.get("trial_count"), model=report.get("model"),
                    token_usage_source=usage.get("source"), token_usage_scope=usage.get("scope"),
                    token_usage_notes=usage.get("note"), total_cost_usd=(cost.get("cost_usd") or {}).get("total"),
                    token_cost_notes=cost.get("note"))
    if metadata["total_design_duration"] is not None:
        metadata["total_design_duration"] = f"{metadata['total_design_duration']:.2f} s"
    for field in ("input_tokens", "cached_input_tokens", "output_tokens", "reasoning_output_tokens", "tokens"):
        metadata[f"total_{field}"] = usage.get("total_tokens" if field == "tokens" else field)
    if usage.get("coverage_complete") is False:
        metadata["token_usage_notes"] = f"Partial coverage. {usage.get('note') or ''}".strip()
    tasks, demos, listed_videos = [], [], set()

    def add_demo(filename: str, title: str) -> None:
        """Append an episode recording using the configured root's constrained media resolver."""
        url = None
        path = (log.parent / "demo" / filename).resolve()
        if (filename and Path(filename).name == filename and path.suffix == ".mp4"
                and path.is_relative_to(robot_dir.resolve()) and path.is_file()):
            url = f"/robot-demos/{quote(path.relative_to(robot_dir.resolve()).as_posix())}"
        demos.append({"title": title, "url": url})
        listed_videos.add(filename)

    for episode in episodes:
        task = episode["task"]
        title = display_title(task)
        tasks.append({"task": task, "title": title, "reward": episode.get("reward"),
                      "effort": episode.get("effort_efficiency"), "module_cost": episode.get("module_cost"),
                      "success": str(episode["success"]).lower() if episode.get("success") is not None else None})
        video = Path(episode.get("video") or "")
        add_demo(video.name if video.parent == Path("demo") else "", title)
    for video in sorted(log.with_name("demo").glob("*.mp4")):
        if video.name not in listed_videos:
            add_demo(video.name, display_title(video.stem))
    workspace_type = next(((episode.get("metrics") or {}).get("workspace_type") for episode in episodes
                           if (episode.get("metrics") or {}).get("workspace_type")), None)
    if workspace_type is None:
        suite_doc = json.loads((TASK_ROOT / suite / "suite.json").read_text(encoding="utf-8"))
        workspace_type = suite_doc["workspace_type"]
    return {"id": sample, "suite": suite, "kind": kind, "variant": variant, "layout": layout, "style": style,
            "directory": str(log.parent.resolve()), "candidates": scene_candidates(log.parent.parent),
            "workspace_type": workspace_type,
            "metadata": metadata, "tasks": tasks, "demos": demos}


def read_design(log: Path, *, robot_dir: Path = DEFAULT_ROBOT_DIR) -> dict[str, Any]:
    """Read the first final results table, ignoring any archived runs later in the log."""
    if log.parent.name == "result":
        return read_report(log, robot_dir)
    sample = log.parent.name
    variant = log.parent.parent.name
    kind = log.parent.parent.parent.name
    suite = log.parent.parent.parent.parent.name
    match = VARIANT_ID.fullmatch(variant)
    if kind not in DESIGN_KINDS or not match or not SAMPLE_ID.fullmatch(sample):
        raise ValueError("Expected a numbered robot design folder")
    layout_number, style_number = match.groups()
    layout, style = f"layout{layout_number}", f"style{style_number}"
    fields: dict[str, str] = {}
    columns: list[str] = []
    tasks: list[dict[str, Any]] = []
    demos: list[dict[str, str | None]] = []
    listed_videos: set[str] = set()

    def video_url(filename: str) -> str | None:
        """Build a public URL only for an existing demo file."""
        path = (log.parent / "demo" / filename).resolve()
        if (Path(filename).name != filename or path.suffix != ".mp4"
                or not path.is_relative_to(robot_dir.resolve()) or not path.is_file()):
            return None
        listed_videos.add(filename)
        return f"/robot-demos/{quote(path.relative_to(robot_dir.resolve()).as_posix())}"

    for line in log.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line.startswith("|"):
            cells = [cell.strip() for cell in line.strip("|").split("|")]
            if not columns:
                if cells[0].lower() == "task":
                    columns = [cell.lower() for cell in cells]
                continue
            if re.fullmatch(r":?-+:?", cells[0]) or len(cells) != len(columns):
                continue
            row = dict(zip(columns, cells))
            task = row["task"].strip("`")
            title = display_title(task)
            tasks.append({"task": task, "title": title, "reward": row.get("reward"),
                          "effort": row.get("effort_efficiency"), "module_cost": row.get("module_cost"),
                          "success": row.get("success")})
            video = Path(row.get("video", "").strip("`"))
            url = video_url(video.name) if video.parent == Path("demo") else None
            demos.append({"title": title, "url": url})
        elif columns:
            break
        else:
            key, separator, value = line.partition(":")
            if separator:
                fields.setdefault(key, value.strip())

    if (fields.get("workspace_layout", layout), fields.get("workspace_style", style)) != (layout, style):
        raise ValueError("The workspace layout or style in results.log does not match the design folder")
    if kind in {"franka", "ur5"}:
        fields.setdefault("ground_truth_eef_tools", fields.get("ground_truth_eef_tool", ""))
        fields.setdefault("robot_count", "1")
        fields.setdefault("total_design_duration", fields.get("total_deployment_duration", ""))
    fields.setdefault("input_type", fields.get("Input type", "ground_truth"))
    for video in sorted((log.parent / "demo").glob("*.mp4")):
        if video.name not in listed_videos and (url := video_url(video.name)):
            demos.append({"title": display_title(video.stem), "url": url})
    return {"id": sample, "suite": suite, "kind": kind, "variant": variant, "layout": layout, "style": style,
            "directory": str(log.parent.resolve()), "candidates": scene_candidates(log.parent),
            "workspace_type": fields.get("workspace_type"),
            "metadata": {key: fields.get(key) for key in METADATA_FIELDS}, "tasks": tasks, "demos": demos}
