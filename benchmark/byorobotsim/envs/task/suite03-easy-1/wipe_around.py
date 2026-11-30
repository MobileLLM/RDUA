"""Wipe a square ring of dirt around a fixed central block."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody, WorkspaceFrame

from .wipe_whole_surface import WipeWholeSurfaceTask


class WipeAroundTask(WipeWholeSurfaceTask):
    """Clear every ring cell, leaving a clean pad-width gap around a physical block."""

    TASK_ID = "wipe_around"
    BLOCK_SIZE_M = (.12, .12, .08)
    BLOCK_MARGIN_M = .06

    @classmethod
    def target_cells(cls, points: np.ndarray, half: np.ndarray) -> np.ndarray:
        """Exclude whole cells that enter the block's six-centimetre clean margin."""
        cell_half = cls.surface_cell_half_size(half)
        inner_half = np.asarray(cls.BLOCK_SIZE_M[:2]) / 2 + cls.BLOCK_MARGIN_M
        return np.any(np.abs(points[:, :2]) - cell_half >= inner_half - 1e-9, axis=1)

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Add the same rigid collision block to both native tasks and static previews."""
        workspace = super().preview_workspace(workspace, seed=seed)
        half = np.asarray(workspace.fixtures["slanted_surface"].size_m) / 2
        size = tuple(value / 2 for value in cls.BLOCK_SIZE_M)
        transform = ((0., 0., float(half[2] + size[2])), (1., 0., 0., 0.))
        block = WorkspaceBody(
            "wipe_block", pose=workspace.frame_world_pose(WorkspaceFrame("slanted_surface")),
            visuals=(GeometrySpec("block", "box", size, transform=transform, rgba=(.85, .52, .12, 1.)),),
            collisions=(GeometrySpec("block_collision", "box", size, transform=transform),),
        )
        return replace(workspace, fixtures={**workspace.fixtures, block.id: block})
