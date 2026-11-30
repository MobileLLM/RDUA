"""Open the incubator, then move the beaker from shelf 2 to the tray."""

from __future__ import annotations

from ..suite07_easy_1._sequence_task import LaboratorySequenceTask


class OpenIncubatorMoveGlassToTrayTask(LaboratorySequenceTask):
    """Record each ordered stage; require upright, supported, released labware at the final destination."""

    TASK_ID = 'open_incubator_move_glass_to_tray'
    OBJECT_ID = 'beaker_glass'
    STAGES = ('open', 'place:tray_interior')
