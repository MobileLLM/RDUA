"""Ordered task definition for load_both_cassette_slots."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class LoadBothCassetteSlotsTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'load_both_cassette_slots'
    CUES = (('cap', 'blue'), ('cap', 'black'))
    STAGES = (
        ('open', 'left'),
        ('seat', 'left', 'cassette_a', 'either'),
        ('close', 'left'),
        ('open', 'right'),
        ('seat', 'right', 'cassette_b', 'either'),
        ('close', 'right'),
    )
