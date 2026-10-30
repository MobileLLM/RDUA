"""Controller-specific state, statistics and scene integration."""

from copy import deepcopy
import json
from pathlib import Path

from utils.viewer.server import AgentViewer
from .statistics import EpisodeStatistics


class ControllerViewer(AgentViewer):
    def __init__(self, **kwargs):
        self._actor_subgoal = None
        self._actor_step = 0
        self._statistics = EpisodeStatistics()
        super().__init__(agent_assets=Path(__file__).with_name("assets"), **kwargs)

    def is_transient(self, update):
        return update["event"] in {"observation", "action", "transition", "tool_running"} or (
            update["event"] == "environment" and not any(update.get(key) for key in (
                "reason", "success", "failure", "terminated", "truncated")))

    def statistics(self):
        return self._statistics.snapshot()

    def update_domain(self, update):
        self._statistics.update(update)

    def activity(self, update):
        event = update["event"]
        activities = {
            "planner_request": "Planner is thinking", "actor_request": "Actor is thinking",
            "plan": "Plan ready", "actor_decision": "Actor decided",
            "tool_start": "Starting tool", "tool_running": "Tool is running",
            "tool_result": "Tool finished", "completed": "Controller completed",
            "episode_end": "Episode ended", "validation_error": "Validation error",
            "model_error": "Model request failed", "runner_error": "Runner failed",
        }
        if event in activities:
            self._activity = activities[event]
        if event == "environment":
            self._outcome = deepcopy(update)
        return self._activity

    def decorate_entry(self, entry, update):
        event, state = update["event"], update.get("state")
        entry["plan_revision"] = self._state.get("plan_revision", 0)
        if event == "model_request" and update.get("role") == "actor":
            payload = update.get("payload", {})
            if isinstance(payload, str):
                try:
                    payload = json.loads(payload)
                except ValueError:
                    payload = {}
            subgoal = payload.get("subgoal", {}) if isinstance(payload, dict) else {}
            index = self._state.get("subgoal_index", 0)
            key = (entry["plan_revision"], index, subgoal.get("id"))
            if key != self._actor_subgoal:
                self._actor_subgoal = key
                self._actor_step = 0
            self._actor_step += 1
            entry.update(subgoal_index=index, subgoal_step=self._actor_step)
        if state is not None:
            entry["subgoal_index"] = state["subgoal_index"]
            if event in {"tool_start", "tool_result", "episode_end"}:
                entry["tool_history"] = deepcopy(state["tool_history"])
            if event == "plan":
                entry["subgoals"] = deepcopy(state["subgoals"])
        elif "images" in update:
            entry["images"] = deepcopy(update["images"])

    def _ensure_scene(self):
        if self._scene is None:
            from .scene import ControllerScene
            self._scene = ControllerScene(host=self._host)
        return self._scene

    def configure_robot(self, urdf, *, world_from_base=None, joints=None):
        """Attach a local robot description; HTTP never exposes arbitrary files."""
        with self._lock:
            try:
                self._ensure_scene().configure_robot(urdf, world_from_base=world_from_base, joints=joints)
            except ImportError:
                self._scene_status = "3D requires the visualization extra: uv sync --extra visualization"
                self._version += 1
                return False
            self._scene_status = None
            self._version += 1
            return True

    def configure_obstacles(self, obstacles):
        """Attach registered collision geometry through the local Python API."""
        with self._lock:
            try:
                self._ensure_scene().configure_obstacles(obstacles)
            except ImportError:
                self._scene_status = "3D requires the visualization extra: uv sync --extra visualization"
                self._version += 1
                return False
            self._scene_status = None
            self._version += 1
            return True

    def _update_scene(self, scene):
        try:
            if self._scene is not None or "clouds" in scene:
                self._ensure_scene().update(scene, self._state.get("steps", 0))
        except ImportError:
            self._scene_status = "3D requires the visualization extra: uv sync --extra visualization"
