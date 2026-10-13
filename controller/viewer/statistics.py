"""Episode-wide statistics, independent of the viewer's bounded timeline."""

from collections import Counter
from copy import deepcopy


class EpisodeStatistics:
    def __init__(self):
        self.calls = {}
        self.models = {}
        self.events = Counter()
        self.timing = {}

    def update(self, event):
        kind = event["event"]
        if kind == "episode_start":
            self.__init__()
        self.events[kind] += 1
        if "timing" in event:
            self.timing = deepcopy(event["timing"])
        state = event.get("state", {})
        if kind in {"tool_start", "tool_result", "episode_end"}:
            for call in state.get("tool_history", ()):
                self.calls[call["call_id"]] = {
                    key: call[key] for key in ("tool", "status", "start_step", "end_step", "duration_seconds")
                    if key in call
                }
        if kind in {"model_request", "model_response", "model_error"}:
            role = event.get("role", "model")
            row = self.models.setdefault(role, dict(requests=0, responses=0, errors=0,
                                                   wall_seconds=0.0, input_tokens=0,
                                                   output_tokens=0, cached_tokens=0,
                                                   reasoning_tokens=0))
            row[{"model_request": "requests", "model_response": "responses",
                 "model_error": "errors"}[kind]] += 1
            row["wall_seconds"] += event.get("duration_seconds", 0) or 0
            usage = event.get("usage") or {}
            for key in ("input_tokens", "output_tokens"):
                row[key] += usage.get(key, 0) or 0
            row["cached_tokens"] += (usage.get("input_tokens_details") or {}).get("cached_tokens", 0) or 0
            row["reasoning_tokens"] += (usage.get("output_tokens_details") or {}).get("reasoning_tokens", 0) or 0

    def snapshot(self):
        tools = {}
        for call in self.calls.values():
            row = tools.setdefault(call["tool"], dict(calls=0, success=0, error=0,
                                                     interrupted=0, running=0,
                                                     wall_seconds=0.0, steps=0))
            row["calls"] += 1
            status = call["status"]
            row[status] = row.get(status, 0) + 1
            row["wall_seconds"] += call.get("duration_seconds", 0) or 0
            if call.get("end_step") is not None:
                row["steps"] += call["end_step"] - call["start_step"]
        return deepcopy(dict(timing=self.timing, tools=tools, models=self.models,
                             tool_calls=len(self.calls), plans=self.events["plan"],
                             validation_errors=self.events["validation_error"],
                             runner_errors=self.events["runner_error"]))
