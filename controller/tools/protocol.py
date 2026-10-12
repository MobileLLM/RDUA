"""Observation-only tool registration and incremental execution primitives."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from copy import deepcopy
from dataclasses import dataclass
import json
from typing import Any, Literal, Protocol

import numpy as np


class ToolError(RuntimeError):
    """A recoverable tool failure, exposed to the actor as a tool result."""


@dataclass(frozen=True)
class ToolImage:
    """A derived RGB observation, separate from the JSON tool output."""

    caption: str
    pixels: np.ndarray

    def __post_init__(self) -> None:
        pixels = np.asarray(self.pixels)
        if not self.caption or pixels.dtype != np.uint8 or pixels.ndim != 3 or pixels.shape[2] != 3 or not pixels.size:
            raise ValueError("Tool images require a caption and nonempty HxWx3 uint8 RGB")
        snapshot = pixels.copy()
        snapshot.flags.writeable = False
        object.__setattr__(self, "pixels", snapshot)


@dataclass(frozen=True)
class ToolResult:
    status: Literal["success", "error"]
    output: Any = None
    error: str | None = None
    images: tuple[ToolImage, ...] = ()
    # Viewer-only geometry; never included in the model tool history.
    scene: dict[str, Any] | None = None

    def __post_init__(self) -> None:
        if self.status not in {"success", "error"}:
            raise ValueError("Unknown tool result status")
        if self.status == "error" and not self.error:
            raise ValueError("Failed tools must provide an error")
        if self.status == "success" and self.error is not None:
            raise ValueError("Successful tools cannot provide an error")
        json.dumps(self.output, allow_nan=False)
        if len(self.images) > 4 or any(not isinstance(image, ToolImage) for image in self.images):
            raise ValueError("Tool results support at most four ToolImage previews")


@dataclass(frozen=True)
class ToolTick:
    action: Mapping[str, np.ndarray] | None = None
    result: ToolResult | None = None
    joint_targets: Mapping[str, float] | None = None

    def __post_init__(self) -> None:
        if sum(value is not None for value in (self.action, self.result, self.joint_targets)) != 1:
            raise ValueError("A tool tick must contain exactly one action, joint_targets, or result")


class ToolExecution(Protocol):
    def advance(self, obs: Mapping[str, Any]) -> ToolTick: ...


@dataclass(frozen=True)
class ToolDefinition:
    name: str
    description: str
    parameters: dict[str, Any]
    factory: Callable[[dict[str, Any], Mapping[str, Any]], ToolExecution]


class PerceptionExecution:
    """Adapt a synchronous observation-only operation into a tool execution."""

    def __init__(self, operation: Callable[[Mapping[str, Any]], ToolResult]) -> None:
        self.operation = operation

    def advance(self, obs: Mapping[str, Any]) -> ToolTick:
        return ToolTick(result=self.operation(obs))


class ActionSequence:
    """Yield action targets, then assess the observation after the final step."""

    def __init__(
        self, actions: Sequence[Mapping[str, np.ndarray]],
        assess: Callable[[Mapping[str, Any]], ToolResult],
    ) -> None:
        self._actions = iter(deepcopy(actions))
        self._assess = assess

    def advance(self, obs: Mapping[str, Any]) -> ToolTick:
        action = next(self._actions, None)
        if action is not None:
            return ToolTick(action=action)
        return ToolTick(result=self._assess(obs))
