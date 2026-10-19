"""OpenAI Responses client and separate planner/actor roles."""

from __future__ import annotations

import base64
from io import BytesIO
import json
import math
import time
from typing import Any

from openai import OpenAI
from PIL import Image

from ..viewer.events import Observer, publish

from .models import (
    ActorContext, ActorDecision, AgentResponseError, ImageObservation,
    Plan, PlannerContext, parse_decision,
)
from .prompts import ACTOR_PROMPT, PLANNER_PROMPT, actor_payload, planner_payload


def parse_json_object(text: str) -> dict[str, Any]:
    """Parse one JSON object and recover a provider duplicated it verbatim."""
    if not isinstance(text, str):
        raise AgentResponseError("Model did not return valid JSON")
    decoder = json.JSONDecoder()
    try:
        value, end = decoder.raw_decode(text.lstrip())
    except (TypeError, ValueError) as exc:
        raise AgentResponseError("Model did not return valid JSON") from exc
    if not isinstance(value, dict):
        raise AgentResponseError("Model must return a JSON object")
    remainder = text.lstrip()[end:].strip()
    if remainder:
        # A few Responses-compatible gateways have emitted the same complete
        # json_object twice. Accept only an exact duplicate; never ignore
        # arbitrary trailing prose or a second conflicting object.
        try:
            duplicate, duplicate_end = decoder.raw_decode(remainder)
        except (TypeError, ValueError) as exc:
            raise AgentResponseError("Model did not return valid JSON") from exc
        if duplicate != value or remainder[duplicate_end:].strip():
            raise AgentResponseError("Model did not return valid JSON")
    return value


class OpenAIAgentClient:
    """Use an explicitly selected vision model, finite timeout, and JSON output."""

    def __init__(
        self, model: str, *, client: OpenAI | None = None,
        timeout: float = 60.0, max_retries: int = 0,
        max_output_tokens: int = 4096,
        reasoning_effort: str | None = None,
        image_max_side: int = 1024,
        observer: Observer | None = None, role: str = "model",
    ) -> None:
        if not isinstance(model, str) or not model.strip():
            raise ValueError("A vision-capable OpenAI model is required")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        if type(max_retries) is not int or max_retries < 0:
            raise ValueError("max_retries must be a nonnegative integer")
        if type(max_output_tokens) is not int or max_output_tokens <= 0:
            raise ValueError("max_output_tokens must be a positive integer")
        if reasoning_effort not in {None, "none", "minimal", "low", "medium", "high", "xhigh"}:
            raise ValueError("Unsupported reasoning_effort")
        if type(image_max_side) is not int or image_max_side < 64:
            raise ValueError("image_max_side must be an integer of at least 64")
        self.model = model
        self.observer = observer
        self.role = role
        self._request_id = 0
        self.max_output_tokens = max_output_tokens
        self.reasoning_effort = reasoning_effort
        self.image_max_side = image_max_side
        self._owns_client = client is None
        self.client = (
            OpenAI(timeout=timeout, max_retries=max_retries) if client is None
            else client.with_options(timeout=timeout, max_retries=max_retries)
        )

    def close(self) -> None:
        if self._owns_client:
            self.client.close()

    def complete(
        self, instructions: str, payload: str,
        image_groups: tuple[tuple[str, tuple[ImageObservation, ...]], ...],
    ) -> dict[str, Any]:
        content = [{"type": "input_text", "text": payload}]
        for label, observations in image_groups:
            if not observations:
                raise ValueError(f"Missing {label} images")
            for observation in observations:
                buffer = BytesIO()
                image = Image.fromarray(observation.pixels)
                image.thumbnail((self.image_max_side, self.image_max_side))
                image.save(buffer, format="PNG")
                encoded = base64.b64encode(buffer.getvalue()).decode("ascii")
                content.extend([
                    {"type": "input_text", "text": json.dumps({
                        "image_group": label, "camera_id": observation.camera_id,
                        "observation_step": observation.step,
                    })},
                    {"type": "input_image", "image_url": f"data:image/png;base64,{encoded}"},
                ])
        # Some Responses gateways check only input messages (not instructions)
        # for the explicit JSON request required by json_object mode.
        content.append({"type": "input_text", "text": "Return only the requested JSON object."})
        self._request_id += 1
        metadata = {"role": self.role, "model": self.model, "request_id": self._request_id}
        publish(self.observer, "model_request", **metadata, instructions=instructions,
                payload=payload, input=[{"role": "user", "content": content}], images=[
                    {"group": label, "camera_id": observation.camera_id, "step": observation.step}
                    for label, observations in image_groups for observation in observations
                ], previews=tuple(
                    ImageObservation(f"{label}/{observation.camera_id}", observation.step, observation.pixels)
                    for label, observations in image_groups for observation in observations
                ) if self.observer is not None else ())
        started = time.monotonic()
        try:
            response = self.client.responses.create(
                model=self.model, instructions=instructions,
                input=[{"role": "user", "content": content}],
                text={"format": {"type": "json_object"}},
                max_output_tokens=self.max_output_tokens, store=False, stream=False,
                **({"reasoning": {"effort": self.reasoning_effort}}
                   if self.reasoning_effort is not None else {}),
            )
        except Exception as exc:
            publish(self.observer, "model_error", **metadata, error=str(exc),
                    duration_seconds=time.monotonic() - started)
            raise
        publish(self.observer, "model_response", **metadata,
                duration_seconds=time.monotonic() - started,
                usage=response.usage.model_dump() if response.usage is not None else None,
                status=response.status, text=response.output_text,
                response=response.model_dump() if hasattr(response, "model_dump") else None, refusals=[
                    part.refusal for output in response.output
                    for part in getattr(output, "content", ())
                    if getattr(part, "type", None) == "refusal"
                ])
        if response.status != "completed":
            raise AgentResponseError(f"Model response was {response.status}")
        for output in response.output:
            for part in getattr(output, "content", ()):
                if getattr(part, "type", None) == "refusal":
                    raise AgentResponseError(f"Model refused: {part.refusal}")
        return parse_json_object(response.output_text)


class PlannerAgent:
    def __init__(self, client: OpenAIAgentClient, *, instructions: str = PLANNER_PROMPT) -> None:
        self.client = client
        self.instructions = instructions

    def plan(self, context: PlannerContext) -> Plan:
        return Plan.parse(self.client.complete(
            self.instructions, planner_payload(context), (("current", context.images),),
        ))


class ActorAgent:
    def __init__(
        self, client: OpenAIAgentClient, *, instructions: str = ACTOR_PROMPT,
        send_subgoal_start_images: bool = False,
    ) -> None:
        self.client = client
        self.instructions = instructions
        self.send_subgoal_start_images = send_subgoal_start_images

    def decide(self, context: ActorContext) -> ActorDecision:
        groups = (("current", context.current_images),)
        if self.send_subgoal_start_images:
            groups = (("subgoal_start", context.start_images),) + groups
        if context.tool_images:
            groups += (("tool_history", context.tool_images),)
        return parse_decision(self.client.complete(
            self.instructions, actor_payload(context), groups,
        ))
