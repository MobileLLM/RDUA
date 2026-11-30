"""Evaluate color cues and ordered press-and-release events."""

from __future__ import annotations

import json
import math
from typing import Any, Mapping

import numpy as np

from byorobotsim.sim import TaskEvaluation
from byorobotsim.sim.core.workspace import Workspace

from .._observations import frame_array
from ._cell_task import CellTask

BUTTON_COLORS = ("red", "blue", "black")
PRESS_M = .0045
RELEASE_M = .001


class ButtonTask(CellTask):
    """Resolve a cap or cable cue to a physical cap, then score distinct presses."""

    CUES: tuple[tuple[str, str], ...]

    def load_task_geometry(self, workspace: Workspace) -> None:
        """Resolve cable cues through the route metadata from the composed asset."""
        asset = workspace.fixture_articulations["cable_harness"].source
        routes = json.loads((asset.root / "asset.json").read_text())["cable_routes"]
        caps = {route["color"]: route["button_color"] for route in routes}
        self.sequence = tuple(caps[color] if cue == "cable" else color for cue, color in self.CUES)

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear button history and release state for the new episode."""
        super().on_reset(options)
        self._press_index = 0
        self._awaiting_release = False
        self._press_failure = ""

    def button_travel(self) -> dict[str, float]:
        """Read the actual plunger travel of all three caps in metres."""
        return {color: self.runtime.articulation_joint_state(f"button_{color}", "press").position_rad
                for color in BUTTON_COLORS}

    def sample_buttons(self) -> None:
        """Latch one correct press at a time and reject extra or concurrent presses."""
        if self._press_failure:
            return
        travels = self.button_travel()
        if not all(math.isfinite(value) and -.003 <= value <= .0061 for value in travels.values()):
            self._press_failure = "A button has invalid travel."
            return
        pressed = {color for color, travel in travels.items() if travel >= PRESS_M}
        if self._press_index == len(self.sequence):
            if pressed:
                self._press_failure = "An extra button was pressed after the sequence."
            return
        expected = self.sequence[self._press_index]
        if pressed - {expected}:
            self._press_failure = "A wrong button was pressed or a press was out of order."
        elif expected in pressed:
            self._awaiting_release = True
        elif self._awaiting_release and travels[expected] <= RELEASE_M:
            self._press_index += 1
            self._awaiting_release = False

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Record press events at physics frequency, even between two observations."""
        if self._mount_constraint_failed:
            return super().step(action)
        bounded = self._validated_action(action)
        targets = self.action_to_targets(bounded)
        self.before_step(bounded, targets)
        self.runtime.set_targets(targets)
        for _ in range(self._physics_steps_per_action):
            self.runtime.step(1)
            self.sample_buttons()
        self._reset_camera_frames()
        self.after_step()
        observation = self.observe()
        limit = self.gym_config.max_episode_time_sec
        truncated = (limit is not None and self.runtime.time >= limit - 1e-9) or self.is_truncated(observation)
        return (observation, self.compute_reward(observation, bounded), self.is_terminated(observation),
                bool(truncated), self._info(observation, action=bounded))

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose live cap frames, travel, and completed press count."""
        poses = [self.runtime.entity_pose(f"button_{color}", link_id="cap") for color in BUTTON_COLORS]
        return {"button_frames": np.stack([frame_array(pose.position, pose.quaternion) for pose in poses]),
                "button_travel": np.asarray(tuple(self.button_travel().values()), dtype=np.float32),
                "completed_presses": np.asarray([self._press_index], dtype=np.float32)}

    def evaluate_task(self) -> TaskEvaluation:
        """Succeed only after every required press has also been released."""
        return self.outcome(self._press_index == len(self.sequence),
                            {"completed_presses": self._press_index, "required_presses": len(self.sequence)},
                            failure=self._press_failure)
