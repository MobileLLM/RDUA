"""Compose task previews with optional visuals authored by the task implementation."""

from __future__ import annotations

from importlib import import_module, invalidate_caches
from importlib.util import cache_from_source
from pathlib import Path
import sys
from threading import Lock
from typing import Any, Mapping

from byorobotsim.sim.core.workspace import Workspace
from byorobotsim.sim.gym.task import compose_task_workspace

from ._suites import SUITE_DIRECTORIES, load_numbered_suites


_SUITE_SOURCE_STAMPS: dict[str, tuple] = {}
_SUITE_IMPORT_LOCK = Lock()


def compose_task_preview(
    workspace: Workspace, task: Mapping[str, Any], task_path: Path, *, seed: int = 0,
) -> Workspace:
    """Compose the YAML scenario and a seeded preview of runtime-only task visuals."""
    workspace = compose_task_workspace(workspace, task, task_path)
    suite = next((name for name, directory in SUITE_DIRECTORIES.items()
                  if task_path.parent.name in {name, directory}), None)
    if suite is not None:
        module_name = f"{__package__}.{suite}"
        sources = sorted(path for directory in SUITE_DIRECTORIES.values()
                         for path in task_path.parent.parent.joinpath(directory).rglob("*.py")
                         if not {"robots", "franka"}.intersection(path.parts))
        metadata = [(path, path.stat()) for path in sources]
        stamp = tuple((path, stat.st_mtime_ns, stat.st_size) for path, stat in metadata)
        with _SUITE_IMPORT_LOCK:
            if _SUITE_SOURCE_STAMPS.get(suite) != stamp:
                # YAML discovery and disk render stamps can change while Python imports stay old.
                # Reload the complete suite so its registry and shared helpers agree with disk.
                for name in list(sys.modules):
                    if any(name == f"{__package__}.{alias}" or name.startswith(f"{__package__}.{alias}.")
                           for alias in SUITE_DIRECTORIES):
                        del sys.modules[name]
                for source in sources:
                    # Timestamp-based bytecode can be stale after equal-size edits in one second.
                    Path(cache_from_source(str(source))).unlink(missing_ok=True)
                invalidate_caches()
                load_numbered_suites()
                _SUITE_SOURCE_STAMPS.update({alias: stamp for alias in SUITE_DIRECTORIES})
            package = import_module(module_name)
            task_types = getattr(package, "TASK_TYPES", None)
            task_type = next((kind for kind in task_types or () if kind.TASK_ID == task["id"]), None)
            if task_types is not None and task_type is None:
                raise ValueError(f"Task '{task['id']}' is not registered in suite '{suite}'")
        preview = getattr(task_type, "preview_workspace", None)
        if preview is not None:
            workspace = preview(workspace, seed=seed)
    return workspace
