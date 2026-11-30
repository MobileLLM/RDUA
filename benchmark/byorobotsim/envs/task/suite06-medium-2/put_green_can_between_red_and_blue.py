"""Place green in the empty physical shelf slot between the red and blue cans."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody

from ..suite06_medium_1._arrangement_task import CanArrangementTask


class PutGreenCanBetweenRedAndBlueTask(CanArrangementTask):
    """Fill the middle pocket and keep red and blue in their original outer pockets."""

    TASK_ID = "put_green_can_between_red_and_blue"
    SLOT_PITCH_M = .078
    GOAL_RADIUS_M = None
    GOAL_SIZE_M = (.076, .074)

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Add a fixed three-pocket guide with a can-sized empty middle opening."""
        del seed
        red = np.asarray(workspace.task_objects["red_can"].root_pose[0])
        blue = np.asarray(workspace.task_objects["blue_can"].root_pose[0])
        center = (red + blue) / 2
        center[2] -= .001
        shapes = []
        # The 4 mm dividers leave 74 mm openings for 66 mm cans; walls rise 14 mm.
        for index, y in enumerate((-.117, -.039, .039, .117)):
            shapes.append(GeometrySpec(f"divider_{index}", "box", (.042, .002, .007),
                                      transform=((0., y, .007), (1., 0., 0., 0.)), rgba=(.23, .27, .28, 1.)))
        for index, x in enumerate((-.040, .040)):
            shapes.append(GeometrySpec(f"rail_{index}", "box", (.002, .119, .007),
                                      transform=((x, 0., .007), (1., 0., 0., 0.)), rgba=(.23, .27, .28, 1.)))
        guide = WorkspaceBody("three_can_slot_guide", pose=(tuple(center), (1., 0., 0., 0.)),
                              visuals=tuple(shapes), collisions=tuple(replace(shape, id=f"{shape.id}_collision") for shape in shapes))
        return replace(workspace, fixtures={**workspace.fixtures, guide.id: guide})

    def target_placements(self) -> dict[str, tuple[str, tuple]]:
        """Keep the outer targets fixed and derive green's exact midpoint pocket."""
        targets = super().target_placements()
        red, blue = self.source_offsets["red_can"], self.source_offsets["blue_can"]
        midpoint = tuple(float(value) for value in (np.asarray(red) + blue) / 2)
        targets["green_can"] = (self.source_regions["red_can"], midpoint)
        return targets
