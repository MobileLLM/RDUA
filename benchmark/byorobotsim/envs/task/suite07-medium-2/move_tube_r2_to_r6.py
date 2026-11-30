"""Move the sample tube from rack hole 02 to rack hole 06."""

from __future__ import annotations

from ..suite07_easy_1._transfer_task import LaboratoryTransferTask


class MoveTubeR2ToR6Task(LaboratoryTransferTask):
    """Require the tube upright, inserted, supported, stationary, and released in hole 06."""

    TASK_ID = "move_tube_r2_to_r6"
    OBJECT_ID = "sample_tube"
