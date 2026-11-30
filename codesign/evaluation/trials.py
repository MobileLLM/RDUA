"""Recover design trial usage from the host's persisted reset requests."""

from __future__ import annotations

from pathlib import Path


def count_trials(private_dir: Path) -> int:
    """Count accepted design resets, including setup failures and unfinished trials."""
    return sum(
        1 for path in private_dir.glob("trials/[0-9]*/request.json")
        if path.parent.name.isdecimal() and path.is_file()
    )
