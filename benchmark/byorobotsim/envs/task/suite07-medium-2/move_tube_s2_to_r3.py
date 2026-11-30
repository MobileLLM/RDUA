"""Move the sample tube from incubator shelf 2 to rack hole 03."""

from __future__ import annotations

from ..suite07_easy_1._transfer_task import LaboratoryTransferTask


class MoveTubeS2ToR3Task(LaboratoryTransferTask):
    """Place upright and released on the target surface; rack hole numbers follow the rack local +X axis. Door starts at 90 degrees."""

    TASK_ID = "move_tube_s2_to_r3"
    OBJECT_ID = "sample_tube"
