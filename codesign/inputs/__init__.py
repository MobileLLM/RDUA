"""Prepare the selected public information before launching the design agent."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..task_suite import TaskSuite


def prepare_inputs(suite: TaskSuite) -> None:
    """Select an explicit export policy while keeping benchmark sources on the host."""
    if suite.config.input_type == "rgbd":
        from .rgbd import prepare
    elif suite.config.input_type == "ground_truth":
        from .ground_truth import prepare
    else:
        raise ValueError("Unknown input type; refusing to export benchmark inputs")
    prepare(suite)
