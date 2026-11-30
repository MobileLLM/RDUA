"""Control-interval video recording for visual Gymnasium environments."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import gymnasium as gym


class CameraVideoRecorder(gym.Wrapper):
    """Write one MP4 per named task camera while an environment is stepped."""

    def __init__(self, env: gym.Env, *, camera_ids: tuple[str, ...], output_dir: str | Path) -> None:
        """Configure a recorder that writes at the environment control frequency."""
        super().__init__(env)
        if not camera_ids:
            raise ValueError("camera_ids must not be empty")
        if not getattr(env, "gym_config").enable_visual:
            raise ValueError("CameraVideoRecorder requires enable_visual=True")
        available = set(getattr(env, "runtime").camera_ids)
        missing = set(camera_ids).difference(available)
        if missing:
            raise ValueError(f"Unknown video camera IDs: {', '.join(sorted(missing))}")
        self.camera_ids = tuple(camera_ids)
        self.output_dir = Path(output_dir)
        self._writers: dict[str, Any] = {}

    def reset(self, **kwargs):
        """Reset the wrapped environment and write its initial camera frames."""
        self._finish_writers()
        observation, info = self.env.reset(**kwargs)
        self._start_writers()
        self._write_frames(observation)
        return observation, info

    def step(self, action):
        """Advance one control interval and write its post-step camera frames."""
        result = self.env.step(action)
        self._write_frames(result[0])
        if result[2] or result[3]:
            self._finish_writers()
        return result

    def close(self) -> None:
        """Finalize open MP4 files before releasing the wrapped environment."""
        self._finish_writers()
        self.env.close()

    def _start_writers(self) -> None:
        """Create one streaming FFmpeg writer for each requested camera."""
        try:
            import imageio.v2 as imageio
        except ImportError as exc:
            raise RuntimeError("CameraVideoRecorder requires imageio[ffmpeg]") from exc
        self.output_dir.mkdir(parents=True, exist_ok=True)
        fps = 1.0 / float(getattr(self.env, "control_timestep"))
        self._writers = {
            camera_id: imageio.get_writer(
                self.output_dir / f"{camera_id}.mp4", fps=fps, macro_block_size=1
            )
            for camera_id in self.camera_ids
        }

    def _write_frames(self, observation: dict[str, Any]) -> None:
        """Append current frames, reusing visual observations when available."""
        visual = observation.get("camera_rgb", {})
        for camera_id, writer in self._writers.items():
            frame = visual.get(camera_id)
            if frame is None:
                frame = getattr(self.env, "camera_frame")(camera_id)
            writer.append_data(frame)

    def _finish_writers(self) -> None:
        """Close every active writer and make completed MP4 files readable."""
        for writer in self._writers.values():
            writer.close()
        self._writers.clear()


__all__ = ["CameraVideoRecorder"]
