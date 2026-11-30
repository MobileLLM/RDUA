"""Move the sample tube from rack slot 01 to slot 05, then to slot 06."""

from __future__ import annotations

from ..suite07_easy_1._sequence_task import LaboratorySequenceTask


class MoveTubeR1ViaR5ToR6Task(LaboratorySequenceTask):
    """Record each ordered stage; require upright, supported, released labware at the final destination."""

    TASK_ID = 'move_tube_r1_via_r5_to_r6'
    OBJECT_ID = 'sample_tube'
    STAGES = ('place:rack_slot_05', 'place:rack_slot_06')
