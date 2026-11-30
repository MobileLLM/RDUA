"""Turn on both accessible rack switches and leave both at their ON endpoints."""

from __future__ import annotations

from dataclasses import replace
import math
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import numpy as np

from byorobotsim.sim import TaskEvaluation

from .._observations import frame_array, frame_space
from ..suite09_easy_1._rack_task import RackTask


class ToggleRedSwitchBothTask(RackTask):
    """Remember accessible OFF-to-ON events separately for the left and right rack."""

    TASK_ID = "toggle_red_switch_both"
    ENTITY_ID = "left_rack"
    GOAL = "open"
    REQUIRE_SWITCH = True

    def build_scene(self, **kwargs: Any) -> tuple:
        """Validate the right rack's own hinge and rocker limits before runtime setup."""
        scene = super().build_scene(**kwargs)
        fixture = scene[1].fixture_articulations["right_rack"]
        model = ET.parse(fixture.source.sapien_path)
        self._right_limits = {}
        for joint_id in ("door_hinge", "power_switch"):
            joint = model.find(f"joint[@name='{joint_id}']")
            if joint is None or joint.get("type") != "revolute" or joint.find("limit") is None:
                raise ValueError(f"Expected a bounded revolute right_rack/{joint_id}")
            limit = joint.find("limit")
            lower, upper = float(limit.get("lower")), float(limit.get("upper"))
            if not all(math.isfinite(value) for value in (lower, upper)) or lower >= upper:
                raise ValueError(f"Right rack joint {joint_id} requires ordered finite limits")
            if joint_id == "door_hinge":
                if not math.isclose(lower, 0., abs_tol=1e-9) or upper < self.OPEN_ANGLE_RAD:
                    raise ValueError("Right rack door must reach the access threshold from zero")
            elif not lower < 0 < upper or upper - self.SWITCH_TOLERANCE_RAD <= 0:
                raise ValueError("Right rack switch must have distinct OFF and ON endpoints")
            else:
                self._right_switch_link = joint.find("child").attrib["link"]
            self._right_limits[joint_id] = (lower, upper)
        return scene

    def __init__(self, **kwargs: Any) -> None:
        """Add the right switch pose to the inherited left-rack control observations."""
        super().__init__(**kwargs)
        self.extend_observation_space({"right_red_switch_pose": frame_space()})

    def _right_position(self, joint_id: str) -> float:
        """Read one right-rack revolute joint in radians."""
        return float(self.runtime.articulation_joint_state("right_rack", joint_id).position_rad)

    def _right_valid(self) -> bool:
        """Reject invalid right-rack states using the same solver compliance as the left."""
        compliance = math.radians(.5)
        return all(math.isfinite(value := self._right_position(joint))
                   and lower - compliance <= value <= upper + compliance
                   for joint, (lower, upper) in self._right_limits.items())

    def _right_on(self) -> bool:
        """Recognize the right switch's own upper ON endpoint."""
        return self._right_position("power_switch") >= self._right_limits["power_switch"][1] - self.SWITCH_TOLERANCE_RAD - 1e-7

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Forget both operation histories and initialize the right rocker edge detector."""
        super().on_reset(options)
        self._right_operated = False
        self._right_was_on = self._right_on()

    def _sample_progress(self) -> None:
        """Sample each rack independently so one open door cannot grant access to both."""
        super()._sample_progress()
        if not self._right_valid():
            self._invalid_interval = True
            return
        on = self._right_on()
        if self._right_position("door_hinge") >= self.OPEN_ANGLE_RAD - 1e-7 and on and not self._right_was_on:
            self._right_operated = True
        self._right_was_on = on

    def _controls_complete(self) -> bool:
        """Require separately recorded operations and both switches still ON."""
        return super()._controls_complete() and self._right_operated and self._right_on()

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose both live switch frames, with the inherited red pose naming the left."""
        pose = self.runtime.entity_pose("right_rack", link_id=self._right_switch_link)
        return {**super().observe_task(), "right_red_switch_pose": frame_array(pose.position, pose.quaternion)}

    def evaluate_task(self) -> TaskEvaluation:
        """Combine both switches' event histories and reject invalid states on either rack."""
        evaluation = super().evaluate_task()
        invalid = evaluation.failure or not self._right_valid()
        success = evaluation.success and not invalid
        return replace(evaluation, reward=float(success and not self._success_awarded), success=success,
                       failure=invalid, language_feedback="A required rack joint is invalid." if invalid else "",
                       metrics={**evaluation.metrics, "right_switch_operated": self._right_operated,
                                "right_switch_on": self._right_on()})
