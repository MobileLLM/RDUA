"""Codesign events and persistent run log over the shared browser dashboard."""

import json
from pathlib import Path
from time import time

import numpy as np
from PIL import Image

from utils.agents.models import ImageObservation
from utils.viewer.server import AgentViewer
from utils.viewer.statistics import ModelStatistics


class DesignViewer(AgentViewer):
    def __init__(self, output: Path, host="127.0.0.1", port=8080, *, history_limit=200):
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self._camera_sequence = 0
        self._statistics = ModelStatistics()
        super().__init__(host=host, port=port, history_limit=history_limit,
                         agent_assets=Path(__file__).with_name("assets"))

    def __call__(self, update):
        # Keep persistence independent of the bounded in-memory history.
        with self._lock:
            if self._closed:
                return
            record = {key: value for key, value in update.items()
                      if key not in {"previews", "input"}}
            with (self.output / "events.jsonl").open("a") as stream:
                stream.write(json.dumps(dict(sequence=self._sequence + 1, timestamp=time(),
                                             **record), default=str) + "\n")
            super().__call__(update)

    def event(self, kind, **payload):
        previews = list(payload.pop("previews", ()))
        camera_names = payload.get("camera_names", ())
        images = list(payload.get("images", ()))
        captions = {}
        for target in payload.get("targets", ()):
            images.extend(target.get("images", ()))
            captions.update({name: f"{target['target_id']} · {target.get('status', '')}" for name in target.get("images", ())})
        for index, name in enumerate(images):
            with Image.open(self.output / name) as image:
                caption = camera_names[index] if index < len(camera_names) else captions.get(name, name)
                previews.append(ImageObservation(caption, self._camera_sequence,
                                                 np.asarray(image.convert("RGB"))))
        self(dict(event=kind, **payload, previews=tuple(previews)))

    def statistics(self):
        return self._statistics.snapshot()

    def update_domain(self, update):
        self._statistics.update(update)
        kind = update["event"]
        if kind == "task_loaded":
            context = update.get("context", {})
            language = context.get("instruction")
            instruction = language.get("canonical") if isinstance(language, dict) else language
            self._state.update(instruction=instruction or context.get("description") or context.get("task") or "Codesign",
                               status="running")
        if "turn" in update:
            self._state["steps"] = update["turn"] + 1
        if kind in {"completed", "run_error"}:
            self._state["status"] = "completed" if kind == "completed" else "error"
            self._outcome = update.copy()

    def camera(self, name, pixels):
        with self._lock:
            self._camera_sequence += 1
            super().__call__({"event": "observation", "images": (
                ImageObservation(name, self._camera_sequence, pixels),)})

    def scene(self, model, data, regions):
        with self._lock:
            if self._scene is None:
                from .scene import DesignScene
                self._scene = DesignScene(host=self._host)
            self._scene.update(model, data, regions)
            self._version += 1
