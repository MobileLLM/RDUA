"""Compact on-disk episode evidence for unattended controller experiments."""

from dataclasses import asdict, is_dataclass
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image


class EpisodeRecorder:
    def __init__(self, directory, observer=None):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.observer = observer
        self.started = time.monotonic()
        self.images = ()
        self.stream = (self.directory / "events.jsonl").open("w")

    def close(self):
        self.stream.close()

    def __call__(self, event):
        if self.observer is not None:
            self.observer(event)
        kind = event["event"]
        if kind == "observation":
            self.images = event["images"]
            return
        if kind in {"action", "transition", "tool_running", "actor_request", "planner_request"}:
            return
        if kind == "environment" and "reason" not in event and event.get("steps", 0) % 20:
            return
        record = {key: value for key, value in event.items()
                  if key not in {"state", "images", "previews", "scene"}}
        state = event.get("state", {})
        record["elapsed_seconds"] = time.monotonic() - self.started
        record["step"] = state.get("steps", event.get("steps"))
        if kind in {"tool_start", "tool_result"}:
            record["tool_call"] = state["tool_history"][-1]
        if kind == "plan":
            record["subgoals"] = state["subgoals"]
        if kind in {"tool_result", "episode_end"}:
            for index, image in enumerate(self.images):
                Image.fromarray(image.pixels).save(
                    self.directory / f"step-{image.step:04d}-camera-{index}.png")

        def encode(value):
            if isinstance(value, np.ndarray):
                return value.tolist()
            if isinstance(value, np.generic):
                return value.item()
            if is_dataclass(value):
                return asdict(value)
            raise TypeError(f"Cannot record {type(value)}")

        self.stream.write(json.dumps(record, default=encode, allow_nan=False) + "\n")
        self.stream.flush()
