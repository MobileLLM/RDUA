"""Open the incubator, move the beaker from the tray to shelf 1, then close the incubator."""

from __future__ import annotations

from ..suite07_easy_1._sequence_task import LaboratorySequenceTask


class OpenLoadGlassCloseIncubatorTask(LaboratorySequenceTask):
    """Record each ordered stage; require upright, supported, released labware at the final destination."""

    TASK_ID = 'open_load_glass_close_incubator'
    OBJECT_ID = 'beaker_glass'
    STAGES = ('open', 'place:incubator_shelf_1', 'close')
