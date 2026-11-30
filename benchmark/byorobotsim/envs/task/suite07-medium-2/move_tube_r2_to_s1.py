"""Move the sample tube from rack hole 02 to incubator shelf 1."""

from __future__ import annotations

from ..suite07_easy_1._transfer_task import LaboratoryTransferTask


class MoveTubeR2ToS1Task(LaboratoryTransferTask):
    """Place upright and released on the target surface; rack hole numbers follow the rack local +X axis. Door starts at 90 degrees."""

    TASK_ID = "move_tube_r2_to_s1"
    OBJECT_ID = "sample_tube"
