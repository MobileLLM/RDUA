"""Clear a centered black square on the slanted surface, one contacted cell at a time."""

from __future__ import annotations

from dataclasses import replace
from typing import Any, Mapping

import numpy as np

from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody, WorkspaceFrame

from ._wiping_task import WipingTask


class WipeWholeSurfaceTask(WipingTask):
    """Require every cell of an inset square to be wiped and reveal progress visually."""

    TASK_ID = "wipe_whole_surface"
    COLOR = None
    # The pad covers a cell's diagonal with 10 mm of radial placement clearance.
    CELL_M = (WipingTask.PAD_DIAMETER_M - .02) / np.sqrt(2.)
    EDGE_MARGIN_M = .05
    PAINT_UNTARGETED = False

    @classmethod
    def target_cells(cls, points: np.ndarray, half: np.ndarray) -> np.ndarray:
        """Select the cells that must be completely covered for success."""
        return np.ones(len(points), dtype=bool)

    @classmethod
    def surface_half_size(cls, half: np.ndarray) -> np.ndarray:
        """Center the largest square with at least five centimetres of plate-edge clearance."""
        patch_half = float(min(half[:2]) - cls.EDGE_MARGIN_M)
        if patch_half <= 0:
            raise ValueError("Wiping surface is too small for the square's edge margin")
        return np.array([patch_half, patch_half, half[2]])

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Cover the target square with non-colliding black cell visuals."""
        half = np.asarray(workspace.fixtures["slanted_surface"].size_m) / 2
        points = cls.surface_samples(half)
        cell_half = cls.surface_cell_half_size(half)
        painted = cls.target_cells(points, half) | cls.PAINT_UNTARGETED
        visuals = tuple(GeometrySpec(
            f"cell_{index}", "box", (float(cell_half[0]), float(cell_half[1]), .0001),
            transform=((float(x), float(y), float(z + .0002)), (1., 0., 0., 0.)),
            rgba=(*cls.COLORS["black"][:3], float(painted[index])),
        ) for index, (x, y, z) in enumerate(points))
        patch = WorkspaceBody("wipe_patch", pose=workspace.frame_world_pose(WorkspaceFrame("slanted_surface")),
                              visuals=visuals)
        return replace(workspace, fixtures={**workspace.fixtures, patch.id: patch})

    def __init__(self, **kwargs: Any) -> None:
        """Bind each target sample to its independently removable visual cell."""
        super().__init__(**kwargs)
        model = self.runtime.model
        body = model.body(self.runtime.workspace_body_ids["wipe_patch"]).name
        self._patch_geoms = np.array([model.geom(f"{body}/geom/cell_{index}").id
                                     for index in range(len(self._points))])

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Restore every black cell and clear cumulative patch coverage."""
        super().on_reset(options)
        self._target = self.target_cells(self._points, self._half)
        self.runtime.model.geom_rgba[self._patch_geoms, 3] = self._target | self.PAINT_UNTARGETED

    def _sample_contact(self) -> None:
        """Reveal metal only after a contacting pad has covered the complete cell."""
        if self._failure_reason:
            return
        super()._sample_contact()
        self._wiped &= self._target
        self.runtime.model.geom_rgba[self._patch_geoms[self._wiped], 3] = 0.
