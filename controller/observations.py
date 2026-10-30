"""Copy and validate public camera observations for VLM contexts."""

from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from utils.agents.models import ImageObservation


class ObservationAdapter:
    def __init__(self, camera_ids: Sequence[str]) -> None:
        self.camera_ids = tuple(camera_ids)
        if not self.camera_ids or len(set(self.camera_ids)) != len(self.camera_ids):
            raise ValueError("VLMController requires distinct camera_ids")

    def images(self, obs: Mapping[str, Any], step: int) -> tuple[ImageObservation, ...]:
        cameras = obs.get("camera_rgb", {})
        images = []
        for camera_id in self.camera_ids:
            if camera_id not in cameras:
                raise ValueError(f"Missing RGB observation for camera {camera_id}")
            pixels = np.asarray(cameras[camera_id])
            if (
                pixels.dtype != np.uint8 or pixels.ndim != 3 or pixels.shape[2] != 3
                or not pixels.shape[0] or not pixels.shape[1]
            ):
                raise ValueError(f"Camera {camera_id} must provide nonempty HxWx3 uint8 RGB")
            snapshot = pixels.copy()
            snapshot.flags.writeable = False
            images.append(ImageObservation(camera_id, step, snapshot))
        return tuple(images)
