"""Preserve the original selected DSL and environment asset export."""

from __future__ import annotations

import shutil
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..task_suite import TaskSuite


def prepare(suite: TaskSuite) -> None:
    """Copy only the selected documents and their allowlisted asset directories."""
    from ..task_suite import ASSET_SUFFIXES, INPUT_ROOT, _copy_tree

    public = suite.sandbox.public
    for source in (suite._suite_source, suite._layout, suite._style, *suite._task_paths):
        destination = public / "inputs" / source.relative_to(INPUT_ROOT)
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
    for source in sorted(suite._assets):
        _copy_tree(source, public / "inputs" / source.relative_to(INPUT_ROOT), ASSET_SUFFIXES)
