"""Move the beaker glass from tray interior to incubator shelf 1."""

from __future__ import annotations

from ..suite07_easy_1._transfer_task import LaboratoryTransferTask


class MoveGlassTrayToS1Task(LaboratoryTransferTask):
    """Place upright and released on the target surface; rack hole numbers follow the rack local +X axis. Door starts at 90 degrees."""

    TASK_ID = "move_glass_tray_to_s1"
    OBJECT_ID = "beaker_glass"
