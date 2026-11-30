"""Open the incubator, move the sample tube from shelf 2 to rack slot 04, then close the incubator."""

from __future__ import annotations

from ..suite07_easy_1._sequence_task import LaboratorySequenceTask


class OpenUnloadTubeR4CloseIncubatorTask(LaboratorySequenceTask):
    """Record each ordered stage; require upright, supported, released labware at the final destination."""

    TASK_ID = 'open_unload_tube_r4_close_incubator'
    OBJECT_ID = 'sample_tube'
    STAGES = ('open', 'place:rack_slot_04', 'close')
