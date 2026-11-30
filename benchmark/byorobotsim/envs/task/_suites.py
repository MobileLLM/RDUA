"""Discover workspace-specific task suites and expose stable Python imports."""

from __future__ import annotations

from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import re
import sys
from types import ModuleType

from byorobotsim.sim.core.document_validation import validate_document
from byorobotsim.tool_data import list_available_tool_profiles


TASK_ROOT = Path(__file__).parent
SUITE_PATTERN = re.compile(r"suite([0-9]{2})-(easy|medium|hard)-([1-9][0-9]*)")


def discover_suites(task_root: Path | None = None) -> list[dict]:
    """Validate suite metadata, installed tools, and the matching workspace/folder identity."""
    root = task_root if task_root is not None else TASK_ROOT
    suites = []
    for directory in sorted(root.glob("suite*-*-*")):
        if not directory.is_dir():
            continue
        match = SUITE_PATTERN.fullmatch(directory.name)
        if match is None:
            raise ValueError(f"Invalid task suite directory: {directory.name}")
        source = directory / "suite.json"
        document = json.loads(source.read_text(encoding="utf-8"))
        validate_document(document, schema_name="task.suite.schema.yaml", source=source)
        if document["eef_tool"] not in list_available_tool_profiles():
            raise ValueError(f"{source}: eef_tool profile is not installed: {document['eef_tool']}")
        number, difficulty, suite_number = match.groups()
        if (document["id"] != directory.name or document["difficulty"] != difficulty
                or document["number"] != int(suite_number)
                or document["workspace"] != f"{number}_{document['workspace_type']}"):
            raise ValueError(f"Suite metadata does not match directory: {directory.name}")
        suites.append(document)
    return sorted(suites, key=lambda item: (item["workspace"], item["number"]))


SUITE_DIRECTORIES = {item["id"].replace("-", "_"): item["id"] for item in discover_suites()}


def task_suite_path(suite: str, task_root: Path | None = None) -> Path:
    """Resolve a suite ID, Python alias, or workspace with exactly one suite."""
    if not suite or Path(suite).name != suite or suite in {".", ".."}:
        raise ValueError(f"Task suite must be a directory name: {suite}")
    root = task_root if task_root is not None else TASK_ROOT
    directory = root / SUITE_DIRECTORIES.get(suite, suite)
    if directory.is_dir():
        return directory
    matches = [item for item in discover_suites(root) if suite in {item["workspace"], item["workspace_type"]}]
    if len(matches) > 1:
        raise ValueError(f"Workspace '{suite}' has multiple task suites; choose one of: "
                         + ", ".join(item["id"] for item in matches))
    return root / matches[0]["id"] if matches else directory


def load_numbered_suites() -> None:
    """Load each suite and provide legacy workspace imports aggregating its tasks."""
    grouped: dict[str, list[ModuleType]] = {}
    for item in discover_suites():
        suite = item["id"].replace("-", "_")
        module_name = f"{__package__}.{suite}"
        if module_name not in sys.modules:
            initializer = TASK_ROOT / item["id"] / "__init__.py"
            spec = spec_from_file_location(module_name, initializer)
            if spec is None or spec.loader is None:
                raise ImportError(f"Cannot load task suite from {initializer}")
            module = module_from_spec(spec)
            sys.modules[module_name] = module
            try:
                spec.loader.exec_module(module)
            except BaseException:
                del sys.modules[module_name]
                raise
            setattr(sys.modules[__package__], suite, module)
        grouped.setdefault(item["workspace_type"], []).append(sys.modules[module_name])
    for workspace_type, packages in grouped.items():
        name = f"{__package__}.{workspace_type}"
        aggregate = ModuleType(name, f"Compatibility imports for {workspace_type} task suites.")
        aggregate.__path__ = [str(Path(package.__file__).parent) for package in packages]
        task_types = tuple(kind for package in packages for kind in getattr(package, "TASK_TYPES", ()))
        if not task_types:
            task_types = tuple(value for package in packages for value in vars(package).values()
                               if isinstance(value, type) and getattr(value, "TASK_ID", ""))
        aggregate.TASK_TYPES = tuple(dict.fromkeys(task_types))
        aggregate.__all__ = [kind.__name__ for kind in aggregate.TASK_TYPES]
        for kind in aggregate.TASK_TYPES:
            setattr(aggregate, kind.__name__, kind)
        sys.modules[name] = aggregate
        setattr(sys.modules[__package__], workspace_type, aggregate)
        for module_name in list(sys.modules):
            if module_name.startswith(f"{name}."):
                del sys.modules[module_name]
        # Existing controller and validation imports resolve to the same class objects.
        for package in packages:
            for module_name, module in list(sys.modules.items()):
                if module_name.startswith(f"{package.__name__}."):
                    sys.modules.setdefault(name + module_name[len(package.__name__):], module)
