"""Swap red and blue cans onto matching shelf marks while green stays on its mark."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.spatial import quat_from_axis_angle
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody

from ..suite06_medium_1._arrangement_task import CanArrangementTask


class SwapRedAndBlueCansTask(CanArrangementTask):
    """Require red and blue at each other's original positions and preserve green."""

    TASK_ID = "swap_red_and_blue_cans"

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Draw fixed colored outlines at the same goal positions used at runtime."""
        del seed
        fixtures = dict(workspace.fixtures)
        for color, source, rgba in (("red", "blue", (.9, .025, .035, 1.)),
                                    ("blue", "red", (.025, .16, .95, 1.)),
                                    ("green", "green", (.025, .7, .12, 1.))):
            position, quaternion = workspace.task_objects[f"{source}_can"].root_pose
            # Cans are seated 1 mm above the shelf; paint remains just above the support.
            position = (position[0], position[1], position[2] - .0007)
            visuals = []
            for index in range(48):
                angle = 2 * np.pi * index / 48
                transform = ((.048 * np.cos(angle), .048 * np.sin(angle), 0.),
                             quat_from_axis_angle((0., 0., 1.), float(angle)))
                visuals.append(GeometrySpec(f"strip_{index:02d}", "box", (.003, .0033, .00015),
                                            transform=transform, rgba=rgba))
            marker = WorkspaceBody(f"{color}_goal_mark", pose=(position, quaternion), visuals=tuple(visuals))
            fixtures[marker.id] = marker
        return replace(workspace, fixtures=fixtures)

    def target_placements(self) -> dict[str, tuple[str, tuple]]:
        """Anchor each colored goal to its marked scenario position."""
        sources = {"red_can": "blue_can", "blue_can": "red_can", "green_can": "green_can"}
        return {identifier: (self.source_regions[source], self.source_offsets[source])
                for identifier, source in sources.items()}
