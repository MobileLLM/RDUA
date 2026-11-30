"""Discover catalogue entries from the repository's authored YAML documents."""

from __future__ import annotations

import json
from pathlib import Path
import re
from typing import Any

import yaml

from byorobotsim.sim.core.document_validation import validate_document
from byorobotsim.tool_data import list_available_tool_profiles


ROOT = Path(__file__).resolve().parents[2]
WORKSPACE_ROOT = ROOT / "byorobotsim/envs/workspace"
TASK_ROOT = ROOT / "byorobotsim/envs/task"


def display_title(identifier: str) -> str:
    """Present authored identifiers as PascalCase without changing their source IDs."""
    return "".join(word[:1].upper() + word[1:] for word in re.split(r"[_\s-]+", identifier) if word)


def read_yaml(path: Path) -> dict[str, Any]:
    """Read a YAML mapping and reject documents with another root type."""
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ValueError(f"Expected a YAML mapping in {path.relative_to(ROOT)}")
    return document


def yaml_sources(directory: Path) -> list[Path]:
    """Return YAML documents in stable filename order."""
    return sorted((*directory.glob("*.yaml"), *directory.glob("*.yml")))


def preview_prefix(layout: str, style: str) -> str:
    """Use the authored numeric suffixes for portable layout/style preview names."""
    return f"L{layout.removeprefix('layout')}_S{style.removeprefix('style')}"


def preview_location(entry: dict[str, Any], layout: str, style: str, camera: str,
                     task: dict[str, Any] | None = None) -> tuple[Path, str]:
    """Return the tracked PNG destination and its catalogue URL."""
    prefix = preview_prefix(layout, style)
    package = task["suite"] if task else entry["id"]
    kind = "task" if task else "workspace"
    filename = f"{prefix}_{task['id']}_{camera}.png" if task else f"{prefix}_{camera}.png"
    root = TASK_ROOT if task else WORKSPACE_ROOT
    return root / package / "preview" / filename, f"/previews/{kind}/{package}/{filename}"


def discover_catalogue() -> dict[str, Any]:
    """Discover compatible layout/style pairs and associate tasks by workspace type."""
    entries: list[dict[str, Any]] = []
    errors: list[str] = []
    tasks: list[dict[str, Any]] = []
    suites: list[dict[str, Any]] = []
    task_ids: set[str] = set()
    for suite in sorted(TASK_ROOT.iterdir()):
        if not suite.is_dir() or suite.name.startswith(("_", ".")):
            continue
        try:
            source = suite / "suite.json"
            metadata = json.loads(source.read_text(encoding="utf-8"))
            validate_document(metadata, schema_name="task.suite.schema.yaml", source=source)
            if metadata["eef_tool"] not in list_available_tool_profiles():
                raise ValueError(f"eef_tool profile is not installed: {metadata['eef_tool']}")
            expected = f"suite{metadata['workspace'].split('_', 1)[0]}-{metadata['difficulty']}-{metadata['number']}"
            if (metadata["id"] != suite.name or expected != suite.name
                    or metadata["difficulty"] not in {"easy", "medium", "hard"}
                    or metadata["workspace"].split("_", 1)[1] != metadata["workspace_type"]):
                raise ValueError("Suite identity, workspace, and difficulty must match its folder")
            suites.append(metadata)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            errors.append(f"{suite.relative_to(ROOT)}/suite.json: {exc}")
            continue
        for path in yaml_sources(suite):
            try:
                document = read_yaml(path)
                if "workspace_type" not in document or "scenario" not in document:
                    continue
                if document["workspace_type"] != metadata["workspace_type"]:
                    raise ValueError("Every task in a suite must use its declared workspace")
                if document["id"] in task_ids:
                    raise ValueError(f"Duplicate task ID: {document['id']}")
                task_ids.add(document["id"])
                tasks.append({
                    "id": document["id"], "source": path.name, "suite": suite.name,
                    "workspace_type": document["workspace_type"],
                    "suite_name": metadata["name"], "difficulty": metadata["difficulty"],
                    "suite_number": metadata["number"],
                    "title": display_title(str(document["id"])),
                    "language": document.get("language", {}), "metadata": document.get("metadata", {}),
                    "region_bindings": document.get("region_bindings", {}),
                    "initial_states": document.get("scenario", {}).get("initial_states", {}),
                    "extended_observations": document.get("extended_observations", {}),
                    "object_count": len(document.get("scenario", {}).get("objects", [])),
                })
            except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
                errors.append(f"{path.relative_to(ROOT)}: {exc}")

    for package in sorted(WORKSPACE_ROOT.iterdir()):
        if not package.is_dir() or package.name.startswith(("_", ".")):
            continue
        try:
            layouts = [(path, read_yaml(path)) for path in yaml_sources(package / "layouts")]
            styles = [(path, read_yaml(path)) for path in yaml_sources(package / "styles")]
            if not layouts or not styles:
                continue
            workspace_type = layouts[0][1]["workspace_type"]
            compatible: dict[str, list[str]] = {}
            for _, layout in layouts:
                spatial = layout.get("layout", {})
                entities = [spatial.get("ground", {}), spatial.get("roof", {}),
                            *spatial.get("walls", []), *spatial.get("floor_sections", []),
                            *spatial.get("ceiling_sections", []), *layout.get("fixtures", []),
                            *layout.get("persistent_object_slots", [])]
                required = {item["style_key"] for item in entities if item and "style_key" in item}
                compatible[layout["id"]] = [style["id"] for _, style in styles
                                            if style["workspace_type"] == layout["workspace_type"]
                                            and required.issubset(style.get("styles", {}))]
            entry = {
                "id": package.name, "workspace_type": workspace_type,
                "number": package.name.split("_", 1)[0],
                "title": display_title(workspace_type),
                "description": layouts[0][1].get("description", ""),
                "layouts": [{"id": doc["id"], "source": path.name,
                             "description": doc.get("description", "")} for path, doc in layouts],
                "styles": [{"id": doc["id"], "source": path.name,
                            "description": doc.get("description", "")} for path, doc in styles],
                "compatible_styles": compatible,
                "tasks": [task for task in tasks if task["workspace_type"] == workspace_type],
                "suites": [dict(suite, task_count=sum(task["suite"] == suite["id"] for task in tasks))
                           for suite in sorted(suites, key=lambda item: item["number"])
                           if suite["workspace"] == package.name],
                "variants": sum(map(len, compatible.values())),
            }
            default_layout = next((doc for _, doc in layouts if compatible[doc["id"]]), None)
            if default_layout is None:
                raise ValueError("No compatible layout/style combination")
            entry["default_layout"] = default_layout["id"]
            entry["default_style"] = compatible[default_layout["id"]][0]
            cameras = default_layout.get("cameras", [])
            main_camera = default_layout.get("main_camera_id") or (cameras[0]["id"] if cameras else None)
            entry["preview"] = preview_location(entry, entry["default_layout"], entry["default_style"],
                                                main_camera)[1] if main_camera else None
            entries.append(entry)
        except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
            errors.append(f"{package.relative_to(ROOT)}: {exc}")
    return {"workspaces": entries, "errors": errors,
            "suite_count": sum(len(entry["suites"]) for entry in entries),
            "task_count": sum(len(entry["tasks"]) for entry in entries)}


def select_scene(catalogue: dict[str, Any], selection: dict[str, Any]) -> tuple[dict, str, str, dict | None]:
    """Validate public selection IDs against discovered entries before accessing files."""
    entry = next((item for item in catalogue["workspaces"] if item["id"] == selection.get("workspace")), None)
    if entry is None:
        raise ValueError("Unknown workspace")
    layout = selection.get("layout") or entry["default_layout"]
    style = selection.get("style") or entry["default_style"]
    if style not in entry["compatible_styles"].get(layout, []):
        raise ValueError("This layout/style combination is unavailable")
    task_key = selection.get("task")
    task = next((item for item in entry["tasks"] if f"{item['suite']}/{item['id']}" == task_key), None)
    if task_key and task is None:
        raise ValueError("Unknown task for this workspace")
    return entry, layout, style, task
