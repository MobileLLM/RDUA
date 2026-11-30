"""Discover task environments and their single-class robot controllers."""

from __future__ import annotations

from hashlib import sha256
from importlib import import_module
from importlib.util import module_from_spec, spec_from_file_location
from inspect import isabstract
from pathlib import Path
import re
import sys
from types import ModuleType
from typing import Any

from byorobotsim.controller import BaseController
from byorobotsim.envs.task._suites import SUITE_DIRECTORIES, task_suite_path

from .runner import MAX_EPISODE_TIME_SEC


EPISODE_SECONDS = {suite: MAX_EPISODE_TIME_SEC for suite in SUITE_DIRECTORIES}


def _controller_module(path: Path) -> ModuleType:
    """Load a controller file without treating numeric design IDs as package names."""
    path = path.resolve()
    module_name = f"_robot_controller_{sha256(str(path).encode()).hexdigest()}"
    if module_name in sys.modules:
        return sys.modules[module_name]
    spec = spec_from_file_location(module_name, path)
    if spec is None or spec.loader is None:
        raise ImportError(f"Cannot load controller from {path}")
    module = module_from_spec(spec)
    sys.modules[module_name] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        del sys.modules[module_name]
        raise
    return module


def load_controller(reference: str) -> type[BaseController]:
    """Resolve a module:Class or path.py:Class reference to a controller subclass."""
    module_name, separator, class_name = reference.partition(":")
    if not separator:
        raise ValueError("Controller reference must have the form module:Class or path.py:Class")
    module = _controller_module(Path(module_name)) if module_name.endswith(".py") else import_module(module_name)
    value = getattr(module, class_name)
    if not isinstance(value, type) or not issubclass(value, BaseController):
        raise TypeError(f"{reference} must identify a BaseController subclass")
    return value


def controller_catalogue(
    *, workspace_layout: str = "layout01", workspace_style: str = "style01", design_id: str = "001",
    suites: tuple[str, ...] | None = None,
) -> list[dict[str, Any]]:
    """List controllers for a selected workspace combination and numbered design."""
    layout = re.fullmatch(r"layout([0-9]{2,})", workspace_layout)
    style = re.fullmatch(r"style([0-9]{2,})", workspace_style)
    if layout is None or style is None or re.fullmatch(r"[0-9]{3,}", design_id) is None:
        raise ValueError("Expected layoutNN, styleNN, and a numeric design ID with at least three digits")
    combination = f"L{layout.group(1)}S{style.group(1)}"
    entries = []
    for suite in SUITE_DIRECTORIES:
        if suites is not None and suite not in suites:
            continue
        package = import_module(f"byorobotsim.envs.task.{suite}")
        directory = task_suite_path(suite) / "robots" / combination / design_id
        for path in sorted((directory / "controllers").glob("*.py")):
            if path.stem.startswith("_"):
                continue
            task_id = path.stem
            module = _controller_module(path)
            controllers = [
                value
                for value in vars(module).values()
                if isinstance(value, type)
                and value.__module__ == module.__name__
                and issubclass(value, BaseController)
                and not isabstract(value)
            ]
            if len(controllers) != 1:
                raise ValueError(f"{path} must define exactly one concrete BaseController subclass")
            tasks = [
                value
                for value in vars(package).values()
                if isinstance(value, type) and getattr(value, "TASK_ID", None) == task_id
            ]
            if len(tasks) != 1:
                raise ValueError(f"Cannot uniquely resolve environment for {suite}/{task_id}")
            entries.append(
                {
                    "suite": suite,
                    "task": task_id,
                    "env": tasks[0],
                    "controller": controllers[0],
                    "controller_path": path,
                    "design_id": design_id,
                    "workspace_layout": workspace_layout,
                    "workspace_style": workspace_style,
                    "robot": directory / "robot_1.yaml",
                    "mount": directory / "mount.yaml",
                    "episode_seconds": EPISODE_SECONDS[suite],
                }
            )
    return entries
