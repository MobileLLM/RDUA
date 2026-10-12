"""Public, GPU-independent tool registration and execution API."""

from .protocol import (
    ActionSequence,
    PerceptionExecution,
    ToolDefinition,
    ToolError,
    ToolExecution,
    ToolImage,
    ToolResult,
    ToolTick,
)

__all__ = [
    "ActionSequence", "PerceptionExecution", "ToolDefinition", "ToolError",
    "ToolExecution", "ToolImage", "ToolRegistry", "ToolResult", "ToolTick",
]


def __getattr__(name):
    if name == "ToolRegistry":
        from .registry import ToolRegistry
        globals()[name] = ToolRegistry
        return ToolRegistry
    raise AttributeError(name)
