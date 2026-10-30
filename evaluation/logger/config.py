"""Evaluation run layout and self-contained configuration snapshots."""

from collections.abc import Mapping
from dataclasses import fields, is_dataclass
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path
import re
from uuid import uuid4

from evaluation.logger.recording import encode, write_json


def configuration_value(value):
    """Serialize resolved simulator configuration without private runtime caches."""
    if is_dataclass(value):
        # Mesh files are assets, not settings. Keep their source and scale rather
        # than duplicating millions of loaded vertices in the config/worker reply.
        external_mesh = bool(getattr(value, "source_path", None))
        return {field.name: configuration_value(getattr(value, field.name))
                for field in fields(value) if not field.name.startswith("_")
                and not (external_mesh and field.name in {"vertices", "faces"})}
    if isinstance(value, Mapping):
        return {str(key): configuration_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list, set, frozenset)):
        return [configuration_value(item) for item in value]
    if isinstance(value, Enum):
        return value.value
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    return configuration_value(encode(value))


def create_run_directory(root, config):
    def component(value):
        return re.sub(r"[^a-zA-Z0-9_.-]+", "_", str(value)).strip(".") or "unknown"
    directory = Path(root).joinpath(*(component(config.get(key, default)) for key, default in (
        ("benchmark", "unknown"), ("task_suite", "libero_spatial"), ("task", "0"))))
    directory /= datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ") + "-" + str(uuid4())
    directory.mkdir(parents=True, exist_ok=False)
    return directory


def snapshot_config(directory, config, args, **runtime):
    sources = {}
    for key in ("robot", "mount", "bddl_file"):
        if config.get(key):
            path = Path(config[key])
            if path.is_file():
                sources[key] = {"path": str(path), "content": path.read_text()}
    for key in ("manipulation_config", "scene"):
        path = getattr(args, key, None)
        if path:
            sources[key] = {"path": str(path), "content": Path(path).read_text()}
    from controller.agents.prompts import ACTOR_PROMPT, PLANNER_PROMPT
    from utils.agents.client import DEFAULT_MAX_RETRIES
    write_json(directory / "config.json", {
        "environment": config, "controller": vars(args), "source_files": sources,
        "prompts": {"planner": PLANNER_PROMPT, "actor": ACTOR_PROMPT},
        "model_defaults": {"max_output_tokens": 4096, "max_retries": DEFAULT_MAX_RETRIES, "image_max_side": 1024},
        **runtime,
    })
