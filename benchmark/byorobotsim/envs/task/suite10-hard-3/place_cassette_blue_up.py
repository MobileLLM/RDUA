"""Ordered task definition for place_cassette_blue_up."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PlaceCassetteBlueUpTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'place_cassette_blue_up'
    CUES = (('cap', 'red'),)
    STAGES = (('open', 'left'), ('seat', 'left', 'cassette', 'blue_up'), ('close', 'left'))
