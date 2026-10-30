"""Tool registration, actor descriptions, and input validation."""

from collections.abc import Mapping, Sequence
from copy import deepcopy
import json
from typing import Any

from jsonschema import Draft202012Validator, ValidationError

from utils.agents.models import AgentResponseError
from .protocol import ToolDefinition, ToolExecution


class ToolRegistry:
    def __init__(self, tools: Sequence[ToolDefinition] = ()) -> None:
        self._tools: dict[str, ToolDefinition] = {}
        for tool in tools:
            self.register(tool)

    def register(self, tool: ToolDefinition) -> None:
        if not tool.name.strip() or not tool.description.strip():
            raise ValueError("Tools require a name and description")
        if tool.name in self._tools:
            raise ValueError(f"Duplicate tool: {tool.name}")
        if tool.parameters.get("type") != "object":
            raise ValueError("Tool parameters must describe a JSON object")
        Draft202012Validator.check_schema(tool.parameters)
        self._tools[tool.name] = ToolDefinition(
            tool.name, tool.description, deepcopy(tool.parameters), tool.factory,
        )

    def descriptions(self) -> tuple[dict[str, Any], ...]:
        return tuple({
            "name": tool.name, "description": tool.description,
            "parameters": deepcopy(tool.parameters),
        } for tool in self._tools.values())

    def validate(self, name: str, args: dict[str, Any]) -> None:
        if name not in self._tools:
            raise AgentResponseError(f"Unknown tool: {name}")
        try:
            json.dumps(args, allow_nan=False)
            Draft202012Validator(self._tools[name].parameters).validate(args)
        except (TypeError, ValueError, ValidationError) as exc:
            raise AgentResponseError(f"Invalid arguments for {name}: {exc}") from exc

    def start(self, name: str, args: dict[str, Any], context: Mapping[str, Any]) -> ToolExecution:
        self.validate(name, args)
        execution = self._tools[name].factory(deepcopy(args), deepcopy(context))
        if not callable(getattr(execution, "advance", None)):
            raise TypeError(f"Tool {name} must return a ToolExecution")
        return execution
