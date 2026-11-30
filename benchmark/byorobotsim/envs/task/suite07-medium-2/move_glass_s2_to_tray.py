"""Move the beaker glass from incubator shelf 2 to tray interior."""

from __future__ import annotations

from ..suite07_easy_1._transfer_task import LaboratoryTransferTask


class MoveGlassS2ToTrayTask(LaboratoryTransferTask):
    """Place upright and released on the target surface; rack hole numbers follow the rack local +X axis. Door starts at 90 degrees."""

    TASK_ID = "move_glass_s2_to_tray"
    OBJECT_ID = "beaker_glass"
