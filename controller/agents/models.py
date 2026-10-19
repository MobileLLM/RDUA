"""Provider-independent agent contexts and validated response contracts."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import asdict, dataclass, field
import json
from typing import Any, Literal, Protocol

from jsonschema import Draft202012Validator, ValidationError
import numpy as np


class AgentResponseError(ValueError):
    """A recoverable model response or decision validation error."""


def object_schema(properties: dict[str, Any]) -> dict[str, Any]:
    return {
        "type": "object", "properties": properties,
        "required": list(properties), "additionalProperties": False,
    }


TEXT_SCHEMA = {"type": "string", "minLength": 1, "pattern": r"\S"}
SUBGOAL_SCHEMA = object_schema({
    "id": TEXT_SCHEMA, "detail": TEXT_SCHEMA, "success_criteria": TEXT_SCHEMA,
})
PLAN_SCHEMA = object_schema({
    "subgoals": {"type": "array", "minItems": 1, "items": SUBGOAL_SCHEMA},
})
DECISION_SCHEMA = {
    "oneOf": [
        object_schema({
            "action": {"const": "tool"}, "tool": TEXT_SCHEMA,
            "args": {"type": "object"},
        }),
        object_schema({"action": {"const": "finish"}, "reason": TEXT_SCHEMA}),
        object_schema({"action": {"const": "replan"}, "reason": TEXT_SCHEMA}),
        object_schema({"action": {"const": "abort"}, "reason": TEXT_SCHEMA}),
    ],
}


def validate_response(value: Any, schema: dict[str, Any]) -> None:
    try:
        json.dumps(value, allow_nan=False)
        Draft202012Validator(schema).validate(value)
    except (TypeError, ValueError, ValidationError) as exc:
        raise AgentResponseError(str(exc)) from exc


@dataclass(frozen=True)
class Subgoal:
    id: str
    detail: str
    success_criteria: str


@dataclass(frozen=True)
class Plan:
    subgoals: list[Subgoal]

    @classmethod
    def parse(cls, value: Any) -> Plan:
        payload = asdict(value) if isinstance(value, cls) else value
        validate_response(payload, PLAN_SCHEMA)
        subgoals = [Subgoal(**item) for item in payload["subgoals"]]
        if len({item.id for item in subgoals}) != len(subgoals):
            raise AgentResponseError("Subgoal IDs must be unique within a plan")
        return cls(subgoals)


@dataclass(frozen=True)
class ToolDecision:
    tool: str
    args: dict[str, Any]
    action: Literal["tool"] = field(default="tool", init=False)


@dataclass(frozen=True)
class FinishDecision:
    reason: str
    action: Literal["finish"] = field(default="finish", init=False)


@dataclass(frozen=True)
class ReplanDecision:
    reason: str
    action: Literal["replan"] = field(default="replan", init=False)


@dataclass(frozen=True)
class AbortDecision:
    reason: str
    action: Literal["abort"] = field(default="abort", init=False)


ActorDecision = ToolDecision | FinishDecision | ReplanDecision | AbortDecision


def parse_decision(value: Any) -> ActorDecision:
    payload = asdict(value) if isinstance(value, (ToolDecision, FinishDecision, ReplanDecision, AbortDecision)) else value
    validate_response(payload, DECISION_SCHEMA)
    if payload["action"] == "tool":
        return ToolDecision(payload["tool"], payload["args"])
    if payload["action"] == "finish":
        return FinishDecision(payload["reason"])
    if payload["action"] == "abort":
        return AbortDecision(payload["reason"])
    return ReplanDecision(payload["reason"])


@dataclass(frozen=True)
class ImageObservation:
    camera_id: str
    step: int
    pixels: np.ndarray


@dataclass(frozen=True)
class PlannerContext:
    instruction: str
    images: tuple[ImageObservation, ...]
    replan_reason: str | None = None
    completed_subgoals: tuple[dict[str, Any], ...] = ()
    feedback: str | None = None


@dataclass(frozen=True)
class ActorContext:
    instruction: str
    start_images: tuple[ImageObservation, ...]
    current_images: tuple[ImageObservation, ...]
    subgoal: Subgoal
    tool_history: tuple[dict[str, Any], ...]
    tools: tuple[dict[str, Any], ...]
    remaining_steps: int | None = None
    feedback: str | None = None
    tool_images: tuple[ImageObservation, ...] = ()
    previous_tool_history: tuple[dict[str, Any], ...] = ()
    robot_state: dict[str, Any] = field(default_factory=dict)


class Planner(Protocol):
    def plan(self, context: PlannerContext) -> Plan | Mapping[str, Any]: ...


class Actor(Protocol):
    def decide(self, context: ActorContext) -> ActorDecision | Mapping[str, Any]: ...
