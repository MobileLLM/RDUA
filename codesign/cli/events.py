"""Optional progress events shared by the runner and its CLI display."""

from collections.abc import Callable
from typing import Any


ProgressCallback = Callable[[str, dict[str, Any]], None]


def emit(callback: ProgressCallback | None, kind: str, **data: Any) -> None:
    """Keep display failures independent of simulation, scoring and log capture."""
    if callback is not None:
        try:
            callback(kind, data)
        except Exception:
            pass
