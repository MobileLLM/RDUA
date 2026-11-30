"""Press and release yellow, then green, inside the accessible left rack."""

from __future__ import annotations

from dataclasses import replace
from typing import Any, Mapping

from byorobotsim.sim import TaskEvaluation

from ..suite09_easy_1._rack_task import RackTask


class PressYellowThenGreenLeftTask(RackTask):
    """Reject reversed or simultaneous presses and require release between buttons."""

    TASK_ID = "press_yellow_then_green_left"
    ENTITY_ID = "left_rack"
    GOAL = "open"
    REQUIRED_BUTTONS = ("amber_button_press", "green_button_press")
    RELEASE_TRAVEL_M = .001

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear ordered progress, release state, and any prior ordering failure."""
        super().on_reset(options)
        self._press_index = 0
        self._awaiting_release = False
        self._sequence_failure = ""
        self._ordered_down = dict(self._button_down)

    def _controls_complete(self) -> bool:
        """Require both accessible button events in the requested released order."""
        return super()._controls_complete() and self._press_index == len(self.REQUIRED_BUTTONS)

    def _sample_progress(self) -> None:
        """Track distinct press and release events at every native physics tick."""
        super()._sample_progress()
        if self._invalid_interval or self._sequence_failure:
            return
        travels = {joint: self._position(joint) for joint in self.REQUIRED_BUTTONS}
        pressed = {joint for joint, travel in travels.items() if travel >= self.PRESS_TRAVEL_M - 1e-9}
        accessible = self._position() >= self.OPEN_ANGLE_RAD - 1e-7
        if self._press_index == len(self.REQUIRED_BUTTONS):
            if pressed:
                self._sequence_failure = "An extra button was pressed after the sequence."
        elif not accessible:
            # A press begun behind a closed door must be released and repeated after access.
            self._awaiting_release = False
        else:
            expected = self.REQUIRED_BUTTONS[self._press_index]
            if pressed - {expected}:
                self._sequence_failure = "Press and release yellow before pressing green."
            elif expected in pressed and not self._ordered_down[expected]:
                self._awaiting_release = True
            elif self._awaiting_release and travels[expected] <= self.RELEASE_TRAVEL_M:
                self._press_index += 1
                self._awaiting_release = False
        self._ordered_down = {joint: joint in pressed for joint in self.REQUIRED_BUTTONS}

    def evaluate_task(self) -> TaskEvaluation:
        """Combine physical joint validity with ordered progress and latched failure."""
        evaluation = super().evaluate_task()
        failure = evaluation.failure or bool(self._sequence_failure)
        success = evaluation.success and not failure
        return replace(evaluation, reward=float(success and not self._success_awarded), success=success,
                       failure=failure, language_feedback=evaluation.language_feedback or self._sequence_failure,
                       metrics={**evaluation.metrics, "completed_presses": self._press_index,
                                "required_presses": len(self.REQUIRED_BUTTONS)})
