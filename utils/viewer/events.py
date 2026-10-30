"""Optional, UI-independent debug events. Observers must return promptly."""

from collections.abc import Callable
from copy import deepcopy
from typing import Any
import warnings


Observer = Callable[[dict[str, Any]], None]


def publish(observer: Observer | None, event: str, **payload: Any) -> None:
    """Isolate observers from live state and keep UI failures out of control."""
    if observer is not None:
        try:
            observer(deepcopy({"event": event, **payload}))
        except Exception as exc:
            warnings.warn(f"Debug observer failed for {event}: {exc}", RuntimeWarning, stacklevel=2)
