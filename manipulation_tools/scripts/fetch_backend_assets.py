"""Fetch pinned native model/gripper assets into the configured data directory."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

from manipulation_tools.server.config import load_paths


def check_local_changes(destination: Path) -> None:
    command = ["git", "-C", str(destination)]
    changed = subprocess.check_output([*command, "diff", "--name-only", "-z", "HEAD"])
    for raw_name in changed.split(b"\0"):
        if not raw_name:
            continue
        name = os.fsdecode(raw_name)
        original = subprocess.check_output([*command, "show", f"HEAD:{name}"])
        # Some upstream mesh pointers lack matching .gitattributes entries.
        # git-lfs materializes them in the index too; accept only exact LFS bytes.
        if not original.startswith(b"version https://git-lfs.github.com/spec/v1\n"):
            raise ValueError(f"Local asset edits in {destination / name}; leaving them unchanged")
        fields = dict(line.split(b" ", 1) for line in original.splitlines())
        path = destination / name
        if not path.is_file():
            raise ValueError(f"Local asset removed: {path}")
        with path.open("rb") as stream:
            digest = hashlib.sha256()
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        if (fields[b"oid"] != b"sha256:" + digest.hexdigest().encode()
                or path.stat().st_size != int(fields[b"size"])):
            raise ValueError(f"Local asset edits in {path}; leaving them unchanged")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    args = parser.parse_args()
    paths = load_paths(args.config)
    project = Path(__file__).resolve().parents[1]
    assets = json.loads((project / "backends.json").read_text())["assets"]
    subprocess.run(["git", "lfs", "version"], check=True)
    for entry in assets.values():
        destination = paths.data_dir / entry["directory"]
        if not destination.exists():
            destination.parent.mkdir(parents=True, exist_ok=True)
            subprocess.run(
                ["git", "clone", "--no-checkout", entry["url"], str(destination)],
                env={**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"}, check=True,
            )
            subprocess.run(
                ["git", "-C", str(destination), "checkout", entry["revision"]],
                env={**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"}, check=True,
            )
        command = ["git", "-C", str(destination)]
        head = subprocess.check_output([*command, "rev-parse", "HEAD"], text=True).strip()
        if head != entry["revision"]:
            raise ValueError(f"{destination}: unexpected revision {head}; leaving it unchanged")
        check_local_changes(destination)
        subprocess.run([*command, "lfs", "pull", f"--include={entry['lfs_include']}"], check=True)
        subprocess.run([*command, "lfs", "fsck", "HEAD"], check=True)
        check_local_changes(destination)


if __name__ == "__main__":
    main()
