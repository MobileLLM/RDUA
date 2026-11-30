"""Evaluate the sliding doors and physical cassette seating."""

from __future__ import annotations

import json
import math
from typing import Any, Mapping

import numpy as np

from byorobotsim.sim import TaskEvaluation
from byorobotsim.sim.core.spatial import compose_transform, rotate_vec
from byorobotsim.sim.core.workspace import Workspace
from byorobotsim.sim.engines.base.runtime import ArticulationJointState, ContactState

from .._observations import frame_array
from ._cell_task import CellTask

SIDES = ("left", "right")
RACK = "sample_rack"
OPEN_M = .186
CLOSED_M = .004
DOOR_SPEED_M_S = .025
SETTLE_S = .12


class SlotTask(CellTask):
    """Read both door states and load the usable seating bounds from the rack asset."""

    def load_task_geometry(self, workspace: Workspace) -> None:
        """Resolve the rack's authored slot interiors and scenario cassette envelopes."""
        rack = workspace.fixture_articulations[RACK]
        self.slots = json.loads((rack.source.root / "asset.json").read_text())["slots"]
        self.cassettes = {}
        for identifier, item in workspace.task_objects.items():
            asset = json.loads((item.source.root / "asset.json").read_text())
            width, _, height = np.asarray(asset["dimensions_m"]) * item.source.scale
            self.cassettes[identifier] = (float(width / 2), float(height / 2))

    def door_states(self) -> dict[str, ArticulationJointState]:
        """Read door joint positions and velocities in metres and metres per second."""
        return {side: self.runtime.articulation_joint_state(RACK, self.slots[side]["joint"]) for side in SIDES}

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose live door frames and their corresponding travels, left then right."""
        doors = [self.runtime.entity_pose(RACK, link_id=f"{side}_door") for side in SIDES]
        return {"door_frames": np.stack([frame_array(pose.position, pose.quaternion) for pose in doors]),
                "door_travel": np.asarray([state.position_rad for state in self.door_states().values()],
                                          dtype=np.float32)}

    def door_at_end(self, state: ArticulationJointState, *, opened: bool) -> bool:
        """Require the selected open or closed end of the slide to be nearly stationary."""
        at_end = state.position_rad >= OPEN_M if opened else state.position_rad <= CLOSED_M
        return at_end and abs(state.velocity_rad_s) <= DOOR_SPEED_M_S


class DoorTask(SlotTask):
    """Move the named door from its authored start to the requested endpoint."""

    SIDE: str
    OPEN: bool

    def evaluate_task(self) -> TaskEvaluation:
        """Score a settled endpoint of the named slide."""
        state = self.door_states()[self.SIDE]
        valid = math.isfinite(state.position_rad) and math.isfinite(state.velocity_rad_s)
        return self.outcome(valid and self.door_at_end(state, opened=self.OPEN),
                            {"door": self.SIDE, "door_travel_m": state.position_rad},
                            failure="" if valid else "The slot door has invalid state.")


class CassetteTask(SlotTask):
    """Validate supported, released placements and enforce the two-door sequence."""

    TWO_CASSETTES = False

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear settled-placement timers and the remembered cassette assignments."""
        super().on_reset(options)
        self._phase = 0
        self._left_cassette = None
        self._seated_since: dict[tuple[str, str], float] = {}
        self._sequence_failure = ""
        self._placement_complete = False

    def slot_frame(self, side: str) -> tuple:
        """Resolve a slot's shelf center and orientation against the live rack root."""
        rack = self.runtime.entity_pose(RACK)
        return compose_transform(rack.position, rack.quaternion, tuple(self.slots[side]["center_m"]), (1., 0., 0., 0.))

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the live cassette frames, usable shelf centers, and sequence phase."""
        samples = [self.runtime.entity_pose(identifier) for identifier in self.cassettes]
        return {**super().observe_task(),
                "cassette_frames": np.stack([frame_array(pose.position, pose.quaternion) for pose in samples]),
                "slot_frames": np.stack([frame_array(*self.slot_frame(side)) for side in SIDES]),
                "placement_phase": np.asarray([self._phase], dtype=np.float32)}

    def seated(self, identifier: str, side: str, contacts: tuple[ContactState, ...], *, blue_up: bool) -> bool:
        """Check cylinder bounds, shelf contact, release, upright orientation, and motion."""
        state = self.runtime.body_state(identifier)
        pose = state.pose
        if (not np.isfinite([*pose.position, *pose.quaternion, *state.linear_velocity_m_s,
                             *state.angular_velocity_rad_s]).all()
                or np.linalg.norm(state.linear_velocity_m_s) > .025
                or np.linalg.norm(state.angular_velocity_rad_s) > .30):
            return False
        shelf_position, shelf_rotation = self.slot_frame(side)
        shelf_axes = np.asarray([rotate_vec(shelf_rotation, axis) for axis in np.eye(3)])
        sample_axis = np.asarray(rotate_vec(pose.quaternion, (0., 0., 1.)))
        axis = shelf_axes @ sample_axis
        if (axis[2] if blue_up else abs(axis[2])) < math.cos(math.radians(12)):
            return False
        radius, half_height = self.cassettes[identifier]
        center = shelf_axes @ (np.asarray(pose.position) + half_height * sample_axis - shelf_position)
        extent = radius * np.sqrt(np.maximum(0., 1. - axis ** 2)) + half_height * np.abs(axis)
        bounds = np.asarray(self.slots[side]["size_m"])
        if (np.any(np.abs(center[:2]) + extent[:2] > bounds[:2] / 2 + 1e-6)
                or abs(center[2] - extent[2]) > .004 or center[2] + extent[2] > bounds[2]):
            return False
        supported = False
        for contact in contacts:
            if contact.entity_a == identifier:
                entity, link = contact.entity_b, contact.body_b
            elif contact.entity_b == identifier:
                entity, link = contact.entity_a, contact.body_a
            else:
                continue
            if entity in {"robot", *self.robots}:
                return False
            supported |= entity == RACK and link in (None, "base")
        return supported

    def settled(self, identifier: str, side: str, contacts: tuple[ContactState, ...], *, blue_up: bool = False) -> bool:
        """Require uninterrupted, released seating for a short stability interval."""
        key = (identifier, side)
        if not self.seated(identifier, side, contacts, blue_up=blue_up):
            self._seated_since.pop(key, None)
            return False
        since = self._seated_since.setdefault(key, self.runtime.time)
        return self.runtime.time - since >= SETTLE_S - 1e-9

    def advance_pair(self, doors: Mapping[str, ArticulationJointState], contacts: tuple[ContactState, ...]) -> bool:
        """Record left placement, left closure, right opening, right placement, and right closure in order."""
        left, right = (doors[side] for side in SIDES)
        if self._phase < 2 and right.position_rad > .015:
            self._sequence_failure = "Close the left door after loading it before opening the right door."
        if self._phase >= 2 and left.position_rad > .015:
            self._sequence_failure = "Leave the left door closed while loading the right slot."
        if self._sequence_failure:
            return False

        if self._phase == 0:
            if not self.door_at_end(left, opened=True):
                self._seated_since.clear()
                return False
            for identifier in self.cassettes:
                if self.settled(identifier, "left", contacts):
                    self._left_cassette, self._phase = identifier, 1
                    break
            return False

        first = self._left_cassette
        assert first is not None  # Only a qualified left placement advances beyond phase zero.
        second = next(identifier for identifier in self.cassettes if identifier != first)
        if not self.seated(first, "left", contacts, blue_up=False):
            self._sequence_failure = "Keep the first cassette seated in the left slot."
            return False
        if self._phase == 1 and self.door_at_end(left, opened=False):
            self._phase = 2
        elif self._phase == 2 and self.door_at_end(right, opened=True):
            state = self.runtime.body_state(second)
            if state.pose.position[0] >= -.032 or not any(
                {contact.entity_a, contact.entity_b} == {second, "floor"} for contact in contacts
            ):
                self._sequence_failure = "Leave the second cassette on the left floor until the right door is open."
            else:
                self._phase = 3
        elif self._phase == 3:
            if self.door_at_end(right, opened=False):
                self._sequence_failure = "Seat the second cassette before closing the right door."
            elif self.door_at_end(right, opened=True):
                if self.settled(second, "right", contacts):
                    self._phase = 4
            else:
                self._seated_since.pop((second, "right"), None)
        elif self._phase == 4 and self.door_at_end(right, opened=False):
            return self.seated(second, "right", contacts, blue_up=False)
        return False

    def after_step(self) -> None:
        """Advance the seating or door sequence once per control interval."""
        doors = self.door_states()
        contacts = self.runtime.contacts()
        self._placement_complete = False
        if not self._sequence_failure:
            if not all(math.isfinite(value) for state in doors.values()
                       for value in (state.position_rad, state.velocity_rad_s)):
                self._sequence_failure = "A slot door has invalid state."
            elif self.TWO_CASSETTES:
                self._placement_complete = self.advance_pair(doors, contacts)
            elif self.door_at_end(doors["left"], opened=True):
                self._placement_complete = self.settled(next(iter(self.cassettes)), "left", contacts, blue_up=True)
                self._phase = int(self._placement_complete)
            else:
                self._seated_since.clear()
        super().after_step()

    def evaluate_task(self) -> TaskEvaluation:
        """Report the latest qualified placement or sequence outcome."""
        return self.outcome(self._placement_complete,
                            {"placement_phase": self._phase, "left_cassette": self._left_cassette},
                            failure=self._sequence_failure)
