"""Clean only the uphill half of a completely colored plate."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody, WorkspaceFrame

from .wipe_whole_surface import WipeWholeSurfaceTask


class WipeUpperHalfTask(WipeWholeSurfaceTask):
    """Clear surface-local +X while forbidding contact below a 1 cm midpoint tolerance."""

    TASK_ID = "wipe_upper_half"
    LOWER_HALF_TOLERANCE_M = .01
    PAINT_UNTARGETED = True
    CELL_M = .05

    @classmethod
    def surface_half_size(cls, half: np.ndarray) -> np.ndarray:
        """Track the entire rectangular face rather than the inset square."""
        return half.copy()

    @classmethod
    def surface_cell_counts(cls, half: np.ndarray) -> np.ndarray:
        """Place a cell boundary exactly on the uphill/downhill midpoint."""
        counts = super().surface_cell_counts(half)
        counts[0] += counts[0] % 2
        return counts

    @classmethod
    def target_cells(cls, points: np.ndarray, half: np.ndarray) -> np.ndarray:
        """Require all cells on the uphill side of the midpoint."""
        return points[:, 0] > 0

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Color both halves and mark their boundary with a thin yellow line."""
        workspace = super().preview_workspace(workspace, seed=seed)
        half = np.asarray(workspace.fixtures["slanted_surface"].size_m) / 2
        line = WorkspaceBody(
            "wipe_midpoint", pose=workspace.frame_world_pose(WorkspaceFrame("slanted_surface")),
            visuals=(GeometrySpec("line", "box", (.0005, float(half[1]), .0001),
                                  transform=((0., 0., float(half[2] + .0005)), (1., 0., 0., 0.)),
                                  rgba=(1., .8, .1, 1.)),),
        )
        return replace(workspace, fixtures={**workspace.fixtures, line.id: line})

    def _sample_contact(self) -> None:
        """Latch failure for any robot contact or pad footprint in the protected half."""
        if self._failure_reason:
            return
        contacts = self._surface_contacts()
        invalid = any(point[0] < -self.LOWER_HALF_TOLERANCE_M for _, point in contacts)
        for pad in {other for other, _ in contacts if other in self._pads}:
            footprint = self._pad_footprint(pad)
            invalid |= bool(len(footprint) and np.min(footprint[:, 0]) < -self.LOWER_HALF_TOLERANCE_M - 1e-9)
        if invalid:
            self._failure_reason = "Contact entered the lower half beyond the 0.01 m midpoint tolerance."
            return
        super()._sample_contact()
