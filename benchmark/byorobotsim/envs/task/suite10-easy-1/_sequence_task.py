"""Evaluate button, slot-door, and cassette operations in physical event order."""

from __future__ import annotations

import math
from typing import Any, Mapping

import numpy as np

from byorobotsim.sim import TaskEvaluation
from byorobotsim.sim.core.workspace import Workspace

from .._observations import frame_array
from ._button_task import ButtonTask
from ._cell_task import CellTask
from ._slot_task import CassetteTask, OPEN_M, SIDES, SlotTask


class CellSequenceTask(ButtonTask, CassetteTask):
    """Record released button presses before explicitly ordered door and loading stages."""

    STAGES: tuple[tuple[str, ...], ...]

    def load_task_geometry(self, workspace: Workspace) -> None:
        """Read both cable mappings and physical slot and cassette envelopes."""
        ButtonTask.load_task_geometry(self, workspace)
        SlotTask.load_task_geometry(self, workspace)

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Forget every operation, timer, and initial object pose at episode reset."""
        super().on_reset(options)
        self._stage = 0
        self._loaded: dict[str, tuple[str, bool]] = {}
        self._sequence_failure = ""
        self._object_starts = {identifier: np.asarray(self.runtime.entity_pose(identifier).position)
                               for identifier in self.cassettes}
        self._door_starts = {side: state.position_rad for side, state in self.door_states().items()}

    def sample_buttons(self) -> None:
        """Sample one stage per physics tick and reject skipped prerequisites."""
        if self._sequence_failure or self._press_failure:
            return
        doors = self.door_states()
        if not all(math.isfinite(value) for state in doors.values()
                   for value in (state.position_rad, state.velocity_rad_s)):
            self._sequence_failure = "A slot door has invalid state."
            return
        if any(not -.005 <= state.position_rad <= .195 for state in doors.values()):
            self._sequence_failure = "A slot door is outside its physical travel."
            return
        if self._press_index < len(self.sequence):
            if any(abs(state.position_rad - self._door_starts[side]) > .012 for side, state in doors.items()):
                self._sequence_failure = "Complete the button sequence before moving a slot door."
                return
            if any(np.linalg.norm(np.asarray(self.runtime.entity_pose(identifier).position) - start) > .025
                   for identifier, start in self._object_starts.items()):
                self._sequence_failure = "Complete the button sequence before moving a cassette."
                return
            ButtonTask.sample_buttons(self)
            return
        # Keep validating physical travel after the button prerequisites finish.
        ButtonTask.sample_buttons(self)
        if self._press_failure:
            return
        contacts = self.runtime.contacts()
        for identifier, (side, blue_up) in self._loaded.items():
            if not self.seated(identifier, side, contacts, blue_up=blue_up):
                self._sequence_failure = "Keep each loaded cassette seated and released in its slot."
                return
        if self._stage >= len(self.STAGES):
            return
        operation, side, *arguments = self.STAGES[self._stage]
        # Every door waits at its previous endpoint until its own next operation.
        for waiting_side in SIDES:
            if operation in {"open", "close"} and waiting_side == side:
                continue
            expected = self._door_starts[waiting_side]
            for earlier in self.STAGES[:self._stage]:
                if earlier[0] in {"open", "close"} and earlier[1] == waiting_side:
                    expected = .19 if earlier[0] == "open" else 0.
            if abs(doors[waiting_side].position_rad - expected) > .015:
                self._sequence_failure = "Operate the slot doors in the requested order."
                return
        if operation in {"open", "close"}:
            if self.door_at_end(doors[side], opened=operation == "open"):
                self._stage += 1
        elif operation == "seat":
            identifier, orientation = arguments
            if doors[side].position_rad < OPEN_M - .01:
                self._sequence_failure = "Keep the selected slot open until its cassette is seated."
                return
            blue_up = orientation == "blue_up"
            if self.door_at_end(doors[side], opened=True) and self.settled(
                identifier, side, contacts, blue_up=blue_up,
            ):
                self._loaded[identifier] = (side, blue_up)
                self._stage += 1
            elif not self.door_at_end(doors[side], opened=True):
                self._seated_since.pop((identifier, side), None)
        # Unloaded objects may move only during their own seating stage.
        active = arguments[0] if operation == "seat" else None
        for identifier, start in self._object_starts.items():
            if identifier not in self._loaded and identifier != active:
                if np.linalg.norm(np.asarray(self.runtime.entity_pose(identifier).position) - start) > .025:
                    self._sequence_failure = "Wait for the requested slot to open before moving its cassette."

    def after_step(self) -> None:
        """Use the physics-tick history without the legacy placement-only progression."""
        CellTask.after_step(self)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose buttons, doors, loading geometry, and the completed operation count."""
        result = {**ButtonTask.observe_task(self), **SlotTask.observe_task(self),
                  "sequence_stage": np.asarray([self._stage], dtype=np.float32)}
        if self.cassettes:
            poses = [self.runtime.entity_pose(identifier) for identifier in self.cassettes]
            result.update(cassette_frames=np.stack([frame_array(pose.position, pose.quaternion) for pose in poses]),
                          slot_frames=np.stack([frame_array(*self.slot_frame(side)) for side in SIDES]))
        return result

    def evaluate_task(self) -> TaskEvaluation:
        """Require recorded prerequisites and live final door and supported object states."""
        complete = self._press_index == len(self.sequence) and self._stage == len(self.STAGES)
        final_doors = {}
        for operation, side, *_ in self.STAGES:
            if operation in {"open", "close"}:
                final_doors[side] = operation == "open"
        doors = self.door_states()
        complete &= all(self.door_at_end(doors[side], opened=opened) for side, opened in final_doors.items())
        contacts = self.runtime.contacts()
        complete &= all(self.seated(identifier, side, contacts, blue_up=blue_up)
                        for identifier, (side, blue_up) in self._loaded.items())
        return self.outcome(complete, {"completed_presses": self._press_index, "sequence_stage": self._stage,
                                       "required_stages": len(self.STAGES)},
                            failure=self._press_failure or self._sequence_failure)
