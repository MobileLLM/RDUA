"""Report setup prerequisites without pretending that backends are ready."""

import argparse
import json
import sys
import tempfile
from pathlib import Path

from .config import Paths, load_paths


def inspect_paths(paths: Paths, *, initialize: bool = False) -> dict:
    checks = {}
    required = {
        "curobo": (paths.curobo, ("pyproject.toml",)),
        "graspgenx": (paths.graspgenx, ("pyproject.toml",)),
        "gloria_source": (
            paths.gloria_source,
            ("manifest.json", "urdf/Gloria_M.urdf", "meshes"),
        ),
    }
    for name, (root, entries) in required.items():
        missing = [entry for entry in entries if not (root / entry).exists()]
        checks[name] = {"path": str(root), "present": not missing, "missing": missing}
    if initialize:
        paths.data_dir.mkdir(parents=True, exist_ok=True)
        for directory in ("checkpoints", "geometry", "robots", "grippers", ".cache"):
            (paths.data_dir / directory).mkdir(exist_ok=True)
    writable = False
    error = None
    if paths.data_dir.is_dir():
        try:
            with tempfile.TemporaryFile(dir=paths.data_dir) as probe:
                probe.write(b"setup probe")
                probe.flush()
            writable = True
        except OSError as exc:
            error = str(exc)
    checks["data_dir"] = {
        "path": str(paths.data_dir), "writable": writable, "error": error,
    }
    return {
        "prerequisites_present": writable and all(
            checks[name]["present"] for name in required
        ),
        "backend_readiness": "not_implemented",
        "checks": checks,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--init-data", action="store_true")
    args = parser.parse_args()
    try:
        import yaml
    except ImportError:
        print("Install manipulation-tools[server] to use setup.", file=sys.stderr)
        return 2
    try:
        report = inspect_paths(load_paths(args.config), initialize=args.init_data)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(json.dumps({"error": str(exc)}), file=sys.stderr)
        return 2
    print(json.dumps(report, indent=4))
    return 0 if report["prerequisites_present"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
