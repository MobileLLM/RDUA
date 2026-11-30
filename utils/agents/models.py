"""Domain-independent response errors and image observations."""

from dataclasses import dataclass
import numpy as np


class AgentResponseError(ValueError):
    """A recoverable model response or decision validation error."""


@dataclass(frozen=True)
class ImageObservation:
    camera_id: str
    step: int
    pixels: np.ndarray


