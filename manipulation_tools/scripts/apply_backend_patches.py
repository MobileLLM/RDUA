"""Apply preserved local changes only to their exact, pinned source files."""

import hashlib
import json
from pathlib import Path
import subprocess


PROJECT = Path(__file__).resolve().parents[1]


def digest(path: Path) -> str | None:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None


def apply(project: Path = PROJECT) -> str:
    manifest = json.loads((project / "backends.json").read_text())
    for name, directory in (("curobo", "curobo"), ("graspgenx", "GraspGenX")):
        checkout = project / "ext" / directory
        head = subprocess.check_output(
            ["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True,
        ).strip()
        if head != manifest[name]["revision"]:
            raise ValueError(f"{name}: expected {manifest[name]['revision']}, got {head}")
    results = []
    for name, directory in (("curobo", "curobo"), ("graspgenx", "GraspGenX")):
        entry = manifest[name]
        if "patch" in entry:
            results.append(apply_patch(project, project / "ext" / directory, name, entry))
    return "; ".join(results)


def apply_patch(project: Path, checkout: Path, name: str, entry: dict) -> str:
    """Apply one backend patch after validating its checksum and target files."""
    patch = project / entry["patch"]
    if digest(patch) != entry["patch_sha256"]:
        raise ValueError("Patch checksum differs from backends.json")
    states = {
        name: digest(checkout / name) for name in entry["files"]
    }
    if all(states[name] == hashes["after"] for name, hashes in entry["files"].items()):
        return f"{name} patch already applied"
    if not all(states[name] == hashes["before"] for name, hashes in entry["files"].items()):
        raise ValueError(f"{name} target files have edits or a partial patch; refusing to overwrite")
    command = ["git", "-C", str(checkout), "apply"]
    subprocess.run([*command, "--check", str(patch)], check=True)
    subprocess.run([*command, str(patch)], check=True)
    return f"{name} local changes applied"


if __name__ == "__main__":
    try:
        print(apply())
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        raise SystemExit(str(exc)) from exc
