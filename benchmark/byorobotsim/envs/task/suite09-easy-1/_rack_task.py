"""Shared door evaluation and episode progress for the six server rack tasks."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation

from .._observations import frame_array, frame_space


class RackTask(RobotTaskGymnasium):
    """Evaluate door goals or ordered access, control operation, and final closure."""

    ENTITY_ID: str
    GOAL: str
    JOINT_ID = "door_hinge"
    REQUIRED_BUTTONS: tuple[str, ...] = ()
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = False
    OPEN_ANGLE_RAD = math.pi / 3
    CLOSED_TOLERANCE_RAD = math.radians(2)
    PRESS_TRAVEL_M = .0045
    SWITCH_TOLERANCE_RAD = .028
    CONTROL_FIELDS = {"green_button_press": "green_button_pose", "amber_button_press": "yellow_button_pose",
                      "power_switch": "red_switch_pose"}

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Compose declarative reset poses and validate every joint used by this task."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        fixture = workspace.fixture_articulations[self.ENTITY_ID]
        model = ET.parse(fixture.source.sapien_path)
        controls = self.REQUIRED_BUTTONS + (("power_switch",) if self.REQUIRE_SWITCH else ())
        self._rack_joint_limits: dict[str, tuple[float, float]] = {}
        self._control_links: dict[str, str] = {}
        for joint_id in ("door_hinge", *controls):
            joint = model.find(f"joint[@name='{joint_id}']")
            button = joint_id in self.REQUIRED_BUTTONS
            expected_type = "prismatic" if button else "revolute"
            if joint is None or joint.get("type") != expected_type:
                raise ValueError(f"Expected {expected_type} joint {self.ENTITY_ID}/{joint_id}")
            limit = joint.find("limit")
            if limit is None:
                raise ValueError(f"Rack joint {joint_id} must have finite limits")
            scale = fixture.source.scale if button else 1.
            lower, upper = float(limit.get("lower")) * scale, float(limit.get("upper")) * scale
            if not all(math.isfinite(value) for value in (lower, upper)) or lower >= upper:
                raise ValueError(f"Rack joint {joint_id} must have ordered finite limits")
            if joint_id == "power_switch":
                if not lower < 0 < upper or upper - self.SWITCH_TOLERANCE_RAD <= 0:
                    raise ValueError("Switch must have distinct OFF and ON endpoints")
            else:
                required = self.PRESS_TRAVEL_M if button else self.OPEN_ANGLE_RAD
                if not math.isclose(lower, 0., abs_tol=1e-9) or upper < required:
                    raise ValueError(f"Rack joint {joint_id} cannot reach its task threshold from zero")
            self._rack_joint_limits[joint_id] = lower, upper
            if joint_id in controls:
                self._control_links[joint_id] = joint.find("child").attrib["link"]
        self.lower, self.upper = self._rack_joint_limits["door_hinge"]
        self._door_opened = False
        self._pressed = dict.fromkeys(self.REQUIRED_BUTTONS, False)
        self._button_down = dict.fromkeys(self.REQUIRED_BUTTONS, False)
        self._switch_operated = False
        self._switch_was_on = False
        self._invalid_interval = False
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        fields = {"door_joint_state": spaces.Box(-np.inf, np.inf, shape=(1,), dtype=np.float32),
                  "door_joint_target": spaces.Box(0., np.inf, shape=(1,), dtype=np.float32)}
        fields.update({self.CONTROL_FIELDS[joint]: frame_space() for joint in self._control_links})
        self.extend_observation_space(fields)

    @property
    def is_sequence(self) -> bool:
        """Identify tasks that require control events after opening the selected door."""
        return bool(self.REQUIRED_BUTTONS or self.REQUIRE_SWITCH)

    @property
    def threshold(self) -> float:
        """Return the door angle required by the current operation stage."""
        closing = self.GOAL == "close" or (self.CLOSE_AFTER_CONTROLS and self._controls_complete())
        return self.CLOSED_TOLERANCE_RAD if closing else self.OPEN_ANGLE_RAD

    def _position(self, joint_id: str = "door_hinge") -> float:
        """Read one selected-rack joint from the live runtime in metres or radians."""
        return float(self.runtime.articulation_joint_state(self.ENTITY_ID, joint_id).position_rad)

    def _valid_position(self, position: float, joint_id: str = "door_hinge") -> bool:
        """Allow documented solver compliance while rejecting invalid physical states."""
        lower, upper = self._rack_joint_limits[joint_id]
        button = joint_id in self.REQUIRED_BUTTONS
        # MuJoCo's spring buttons can rebound about 2.6 mm past the soft lower stop.
        lower_compliance = .003 if button else math.radians(.5)
        upper_compliance = .0001 if button else math.radians(.5)
        return (math.isfinite(position)
                and lower - lower_compliance <= position <= upper + upper_compliance)

    def _switch_on(self, position: float) -> bool:
        """Recognize the ON endpoint with the existing angular tolerance."""
        return position >= self._rack_joint_limits["power_switch"][1] - self.SWITCH_TOLERANCE_RAD - 1e-7

    def _controls_complete(self) -> bool:
        """Combine remembered button events with a currently ON operated rocker."""
        switch_ready = not self.REQUIRE_SWITCH or (
            self._switch_operated and self._switch_on(self._position("power_switch")))
        return self._door_opened and all(self._pressed.values()) and switch_ready

    def _sample_progress(self) -> None:
        """Record opening and new control events at physics frequency in causal order."""
        positions = {joint: self._position(joint) for joint in self._rack_joint_limits}
        if any(not self._valid_position(value, joint) for joint, value in positions.items()):
            self._invalid_interval = True
            return
        accessible = positions["door_hinge"] >= self.OPEN_ANGLE_RAD - 1e-7
        self._door_opened |= accessible
        for joint_id in self.REQUIRED_BUTTONS:
            down = positions[joint_id] >= self.PRESS_TRAVEL_M - 1e-9
            if accessible and down and not self._button_down[joint_id]:
                self._pressed[joint_id] = True
            self._button_down[joint_id] = down
        if self.REQUIRE_SWITCH:
            on = self._switch_on(positions["power_switch"])
            if accessible and on and not self._switch_was_on:
                self._switch_operated = True
            self._switch_was_on = on

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear event history and recognize an authored initially open door."""
        super().on_reset(options)
        self._door_opened = self._position() >= self.OPEN_ANGLE_RAD - 1e-7
        self._pressed = dict.fromkeys(self.REQUIRED_BUTTONS, False)
        self._button_down = {joint: self._position(joint) >= self.PRESS_TRAVEL_M - 1e-9
                             for joint in self.REQUIRED_BUTTONS}
        self._switch_operated = False
        self._switch_was_on = self.REQUIRE_SWITCH and self._switch_on(self._position("power_switch"))
        self._invalid_interval = False

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Preserve short button events and ordering within every control interval."""
        if not self.is_sequence or self._mount_constraint_failed:
            return super().step(action)
        bounded_action = self._validated_action(action)
        targets = self.action_to_targets(bounded_action)
        self.before_step(bounded_action, targets)
        self.runtime.set_targets(targets)
        self._invalid_interval = False
        self._sample_progress()
        for _ in range(self._physics_steps_per_action):
            self.runtime.step(1)
            self._sample_progress()
        self._reset_camera_frames()
        self.after_step()
        observation = self.observe()
        reward = float(self.compute_reward(observation, bounded_action))
        if not math.isfinite(reward):
            raise ValueError("compute_reward must return a finite value")
        terminated = bool(self.is_terminated(observation))
        limit = self.gym_config.max_episode_time_sec
        truncated = bool((limit is not None and self.runtime.time >= limit - 1e-9)
                         or self.is_truncated(observation))
        return observation, reward, terminated, truncated, self._info(observation, action=bounded_action)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the door stage target and each required control's live world pose."""
        closing = self.GOAL == "close" or (self.CLOSE_AFTER_CONTROLS and self._controls_complete())
        result = {"door_joint_state": np.asarray([self._position()], dtype=np.float32),
                  "door_joint_target": np.asarray([0. if closing else self.OPEN_ANGLE_RAD], dtype=np.float32)}
        for joint_id, link_id in self._control_links.items():
            pose = self.runtime.entity_pose(self.ENTITY_ID, link_id=link_id)
            result[self.CONTROL_FIELDS[joint_id]] = frame_array(pose.position, pose.quaternion)
        return result

    def evaluate_task(self) -> TaskEvaluation:
        """Evaluate live state and sampled progress without changing event history."""
        positions = {joint: self._position(joint) for joint in self._rack_joint_limits}
        invalid = self._invalid_interval or any(
            not self._valid_position(value, joint) for joint, value in positions.items())
        position = positions["door_hinge"]
        if self.is_sequence:
            reached = self._controls_complete() and (
                not self.CLOSE_AFTER_CONTROLS or position <= self.CLOSED_TOLERANCE_RAD + 1e-7)
        elif self.GOAL == "close":
            reached = position <= self.CLOSED_TOLERANCE_RAD + 1e-7
        else:
            reached = position >= self.OPEN_ANGLE_RAD - 1e-7
        success = not invalid and reached
        metrics = {"target_joint_position": position, "target_threshold": self.threshold}
        if self.is_sequence:
            stage = "open" if not self._door_opened else "operate_controls"
            if self._controls_complete():
                stage = "close" if self.CLOSE_AFTER_CONTROLS else "complete"
            if success:
                stage = "complete"
            metrics.update(door_opened=self._door_opened, controls_complete=self._controls_complete(), stage=stage,
                           green_pressed=self._pressed.get("green_button_press", False),
                           yellow_pressed=self._pressed.get("amber_button_press", False),
                           switch_operated=self._switch_operated,
                           switch_on=self.REQUIRE_SWITCH and self._switch_on(positions["power_switch"]))
        return TaskEvaluation(
            reward=float(success and not self._success_awarded), success=success, failure=invalid, metrics=metrics,
            language_feedback="A required rack joint is non-finite or outside physical limits." if invalid else "",
        )

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Identify the selected rack and required operations alongside standard progress metrics."""
        progress = self.evaluate_task().metrics if self.is_sequence and self._evaluation is None else {}
        return {**super().get_task_info(observation, action), **progress, "task_id": self.TASK_ID,
                "rack_id": self.ENTITY_ID, "goal": self.GOAL, "joint_id": self.JOINT_ID,
                "required_buttons": self.REQUIRED_BUTTONS, "require_switch": self.REQUIRE_SWITCH,
                "close_after_controls": self.CLOSE_AFTER_CONTROLS,
                "target_joint_position": self._position(), "target_threshold": self.threshold, "joint_units": "rad"}
