"""Durable event history and per-camera H.264 recordings."""

from dataclasses import asdict, is_dataclass
from pathlib import Path
import json
import time

import imageio.v2 as imageio
import numpy as np
from PIL import Image

from controller.viewer.statistics import EpisodeStatistics


def encode(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if is_dataclass(value):
        return asdict(value)
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"Cannot record {type(value)}")


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, default=encode, indent=4, allow_nan=False) + "\n")
    temporary.replace(path)


class EpisodeRecorder:
    def __init__(self, directory, observer=None, *, fps=20):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.observer = observer
        self.started = time.monotonic()
        self.fps = fps
        self.stream = (self.directory / "events.jsonl").open("w")
        self.conversation = (self.directory / "conversation.jsonl").open("w")
        self.frames = (self.directory / "frames.jsonl").open("w")
        self.writers = {}
        self.cameras = {}
        self.statistics = EpisodeStatistics()
        self.state = {}
        self.outcome = None
        self.errors = []
        self.sequence = 0
        self.closed = False

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            for camera, writer in self.writers.items():
                try:
                    writer.close()
                except Exception as exc:
                    self.errors.append(f"Video {camera}: {exc}")
            write_json(self.directory / "recording.json", {
                "cameras": list(self.cameras.values()), "errors": self.errors,
                "video_timebase": "simulation steps; model thinking time is excluded",
            })
            if not (self.directory / "report.json").exists():
                write_json(self.directory / "report.json", {
                    **(self.outcome or {"reason": "incomplete"}),
                    "statistics": self.statistics.snapshot(), "recording_errors": self.errors,
                })
        finally:
            for stream in (self.stream, self.conversation, self.frames):
                stream.close()

    def __enter__(self):
        return self

    def __exit__(self, kind, exc, traceback):
        if exc is not None:
            if not self.statistics.events["runner_error"]:
                self({"event": "runner_error", "error": str(exc), "error_type": kind.__name__})
            self.outcome = {**(self.outcome or {}),
                            "reason": "interrupted" if isinstance(exc, KeyboardInterrupt) else "error",
                            "error": str(exc), "error_type": kind.__name__}
        self.close()

    def _record_images(self, images):
        for image in images:
            if isinstance(image, dict):
                continue
            camera = image.camera_id
            if camera not in self.cameras:
                name = f"videos/camera-{len(self.cameras):03d}.mp4"
                (self.directory / "videos").mkdir(exist_ok=True)
                self.writers[camera] = imageio.get_writer(
                    self.directory / name, fps=self.fps, codec="libx264", macro_block_size=1,
                    ffmpeg_params=["-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-movflags", "+faststart"],
                )
                self.cameras[camera] = dict(camera_id=camera, path=name, fps=self.fps,
                                            frames=0, last_step=-1)
            meta = self.cameras[camera]
            if image.step <= meta["last_step"]:
                continue
            self.writers[camera].append_data(image.pixels)
            self.frames.write(json.dumps(dict(camera_id=camera, step=image.step,
                                               frame=meta["frames"], seconds=meta["frames"] / self.fps)) + "\n")
            self.frames.flush()
            meta.update(frames=meta["frames"] + 1, last_step=image.step)

    def __call__(self, event):
        if self.closed:
            return
        self.statistics.update(event)
        self.state = event.get("state", self.state)
        kind = event["event"]
        if kind == "environment":
            self.outcome = {key: value for key, value in event.items() if key != "event"}
        try:
            try:
                self._record_images(event.get("images", ()))
            except Exception as exc:
                self.errors.append(f"Video capture: {exc}")
            self.sequence += 1
            record = {key: value for key, value in event.items() if key not in {"images", "previews", "scene"}}
            record.update(id=self.sequence, timestamp=time.time(), elapsed_seconds=time.monotonic() - self.started,
                          step=self.state.get("steps", event.get("steps", 0)),
                          plan_revision=self.state.get("plan_revision", 0))
            if kind == "model_request":
                record["images"] = event.get("images", [])
            if kind in {"tool_start", "tool_result", "episode_end"}:
                record["tool_history"] = self.state.get("tool_history", [])
            if kind == "plan":
                record["subgoals"] = self.state.get("subgoals", [])
            for index, preview in enumerate(event.get("previews", ())):
                name = f"previews/{self.sequence}-{index}.png"
                (self.directory / "previews").mkdir(exist_ok=True)
                Image.fromarray(preview.pixels).save(self.directory / name)
                record.setdefault("previews", []).append(dict(caption=preview.camera_id, step=preview.step, path=name))
            line = json.dumps(record, default=encode, allow_nan=False) + "\n"
            self.stream.write(line)
            self.stream.flush()
            if kind.startswith("model_"):
                self.conversation.write(line)
                self.conversation.flush()
        except Exception as exc:
            self.errors.append(f"{kind}: {exc}")
            raise
        finally:
            if self.observer is not None:
                self.observer(event)
