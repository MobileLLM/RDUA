"""Workspace-specific task suites with compatibility exports for task classes."""

from __future__ import annotations

import sys

from ._suites import discover_suites, load_numbered_suites, task_suite_path

load_numbered_suites()

__all__ = ["discover_suites", "task_suite_path"]
for _suite in discover_suites():
    _package = sys.modules[f"{__name__}.{_suite['id'].replace('-', '_')}"]
    for _kind in getattr(_package, "TASK_TYPES", ()):
        globals()[_kind.__name__] = _kind
        __all__.append(_kind.__name__)
