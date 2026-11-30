"""Press the physically middle cap in the selected workspace layout."""

from __future__ import annotations

import numpy as np

from byorobotsim.sim.core.workspace import Workspace, WorkspaceFrame

from ._button_task import BUTTON_COLORS, ButtonTask


class PressMiddleButtonTask(ButtonTask):
    """Resolve the middle position from composed geometry before scoring press and release."""

    TASK_ID = "press_middle_button"

    def load_task_geometry(self, workspace: Workspace) -> None:
        """Find the cap between the two farthest-apart buttons in any layout orientation."""
        positions = np.asarray([workspace.frame_world_pose(WorkspaceFrame(f"button_{color}"))[0]
                                for color in BUTTON_COLORS])
        if not np.isfinite(positions).all():
            raise ValueError("Middle-button selection requires finite positions")
        distances = np.linalg.norm(positions[:, None] - positions[None, :], axis=2)
        first, last = np.unravel_index(np.argmax(distances), distances.shape)
        middle = next(index for index in range(3) if index not in (first, last))
        span = positions[last] - positions[first]
        if np.linalg.norm(span) <= 1e-6:
            raise ValueError("Middle-button selection requires distinct finite positions")
        fraction = float(np.dot(positions[middle] - positions[first], span) / np.dot(span, span))
        deviation = np.linalg.norm(positions[middle] - positions[first] - fraction * span)
        if not 0. < fraction < 1. or deviation > .001:
            raise ValueError("The middle cap must lie between the outer two buttons")
        self.sequence = (BUTTON_COLORS[middle],)
