"""Move the sample tube from rack slot 04 to incubator shelf 1, then close the incubator."""

from __future__ import annotations

from ..suite07_easy_1._sequence_task import LaboratorySequenceTask


class PutTubeR4InIncubatorCloseTask(LaboratorySequenceTask):
    """Record each ordered stage; require upright, supported, released labware at the final destination."""

    TASK_ID = 'put_tube_r4_in_incubator_close'
    OBJECT_ID = 'sample_tube'
    STAGES = ('place:incubator_shelf_1', 'close')
