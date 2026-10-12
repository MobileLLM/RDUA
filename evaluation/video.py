"""Stream controller-visible RGB observations into one MP4 per camera."""

from __future__ import annotations

import math
from pathlib import Path
from urllib.parse import quote

import imageio.v2 as imageio
import numpy as np


class ObservationVideos:
    """Record reset and step frames without retaining an episode in memory."""

    def __init__(self, output, control_timestep, camera_ids):
        self.directory = Path(output) / "videos"
        self.directory.mkdir()
        self.fps = 1.0 / control_timestep
        if not math.isfinite(self.fps) or self.fps <= 0:
            raise ValueError("Video frame rate must be finite and positive")
        self.camera_ids = set(camera_ids)
        self.writers = {}
        self.metadata = {}

    def append(self, obs):
        """Encode the actual observation arrays; return compact trace references."""
        cameras = obs.get("camera_rgb", {})
        if set(cameras) != self.camera_ids:
            raise ValueError("RGB observations do not match the declared cameras")
        references = {}
        for camera_id, pixels in cameras.items():
            frame = np.asarray(pixels)
            if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
                raise ValueError(f"Camera {camera_id} must provide an HxWx3 uint8 RGB frame")
            height, width, _ = frame.shape
            if not height or not width:
                raise ValueError(f"Camera {camera_id} returned an empty frame")
            if camera_id not in self.writers:
                filename = quote(camera_id, safe="") + ".mp4"
                self.writers[camera_id] = imageio.get_writer(
                    self.directory / filename, format="FFMPEG", mode="I",
                    fps=self.fps, codec="libx264", pixelformat="yuv420p",
                    macro_block_size=1, ffmpeg_log_level="error",
                    output_params=["-preset", "veryfast", "-threads", "1",
                                   "-movflags", "+frag_keyframe+empty_moov+default_base_moof"],
                )
                self.metadata[camera_id] = {
                    "path": f"videos/{filename}", "fps": self.fps,
                    "width": width, "height": height,
                    "encoded_width": width + width % 2, "encoded_height": height + height % 2,
                    "frame_count": 0, "finalized": False,
                }
            entry = self.metadata[camera_id]
            if (height, width) != (entry["height"], entry["width"]):
                raise ValueError(f"Camera {camera_id} changed resolution during the episode")
            # H.264 4:2:0 needs even dimensions. Pad only the final row/column.
            encoded = (np.pad(frame, ((0, height % 2), (0, width % 2), (0, 0)), mode="edge")
                       if height % 2 or width % 2 else frame)
            self.writers[camera_id].append_data(encoded)
            references[camera_id] = {
                "video": entry["path"], "frame_index": entry["frame_count"],
                "shape": list(frame.shape), "dtype": str(frame.dtype),
            }
            entry["frame_count"] += 1
        return dict(obs, camera_rgb=references) if "camera_rgb" in obs else dict(obs)

    def close(self):
        """Finalize every opened writer, even if another writer fails to close."""
        errors = []
        for camera_id, writer in self.writers.items():
            try:
                writer.close()
                path = self.directory.parent / self.metadata[camera_id]["path"]
                if not path.is_file() or path.stat().st_size == 0:
                    raise RuntimeError(f"No MP4 was written for camera {camera_id}")
                self.metadata[camera_id]["finalized"] = True
            except Exception as exc:
                errors.append(f"{camera_id}: {exc}")
        self.writers.clear()
        if errors:
            raise RuntimeError("Video finalization failed: " + "; ".join(errors))
