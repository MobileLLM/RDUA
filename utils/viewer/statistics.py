"""Model request and token accounting independent of agent semantics."""

from copy import deepcopy


class ModelStatistics:
    def __init__(self):
        self.models = {}

    def update(self, event):
        kind = event["event"]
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
        return deepcopy({"models": self.models})
