"""Press the black cap, then the cap selected by the black cable."""

from __future__ import annotations

from ._button_task import ButtonTask


class PressBlackThenBlackCableTask(ButtonTask):
    """Resolve the cable through route metadata and require both presses with releases."""

    TASK_ID = "press_black_then_black_cable"
    CUES = (("cap", "black"), ("cable", "black"))
