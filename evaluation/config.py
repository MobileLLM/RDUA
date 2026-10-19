"""Environment-only evaluation configs; file paths are relative to the config."""

import yaml
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKERS = {
    "byorobotsim": ("evaluation.workers.byorobotsim:BYORobotSimEnvironment", None),
    "libero-pro": ("evaluation.workers.libero_pro:LiberoEnvironment",
                   ROOT / "benchmark/.venv-libero-pro/bin/python"),
    "robosuite": ("evaluation.workers.robosuite:RobosuiteEnvironment",
                  ROOT / "benchmark/.venv-robosuite/bin/python"),
}
PATH_OPTIONS = ("data_root", "bddl_file", "init_state_file", "robot", "mount")


def load_config(path):
    path = Path(path).absolute()
    try:
        config = yaml.safe_load(path.read_text())
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid environment YAML in {path}: {exc}") from exc
    return normalize_config(config, base=path.parent)


def normalize_config(config, *, base=ROOT):
    if not isinstance(config, dict):
        raise ValueError("eval_config must be a YAML mapping")
    if not isinstance(config.get("benchmark"), str) or not config["benchmark"]:
        raise ValueError("eval_config requires a benchmark name")
    if "repository" in config:
        raise ValueError("repository is no longer configurable; LIBERO-Pro uses benchmark/libero-pro")
    forbidden = set(config) & {
        "version", "environment", "worker", "controller", "manipulation", "viewer", "output",
        "model", "actor_model", "model_timeout", "reasoning_effort", "log_dir", "cache_dir",
        "export_robot", "export_scene",
    }
    if forbidden:
        raise ValueError(f"eval_config contains non-environment fields: {sorted(forbidden)}; use CLI flags")
    result = dict(config)
    for key in PATH_OPTIONS:
        if key == "robot" and result["benchmark"] == "robosuite":
            continue
        if result.get(key) is not None:
            path = Path(result[key]).expanduser()
            result[key] = str(path if path.is_absolute() else (base / path).absolute())
    return result
