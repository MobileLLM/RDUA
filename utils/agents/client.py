"""Shared OpenAI Responses transport for JSON decisions and native tool calls."""

from __future__ import annotations

import base64
from datetime import datetime, timezone
from email.utils import parsedate_to_datetime
from io import BytesIO
import json
import math
import time
from typing import Any

import httpx
from openai import APIConnectionError, APIStatusError, OpenAI
from PIL import Image

from utils.viewer.events import Observer, publish
from .models import AgentResponseError, ImageObservation


DEFAULT_MAX_RETRIES = 3


def _response_text(response) -> str:
    """Read text even when a Responses gateway returns null message content."""
    return ''.join(
        part.text for output in (response.output or ())
        for part in (getattr(output, 'content', None) or ())
        if getattr(part, 'type', None) == 'output_text'
    )


class _RetryableGenerationError(AgentResponseError):
    """A response or stream failed before a usable generation was returned."""


def _retry_delay(error: Exception, retry: int) -> float | None:
    """Choose a backoff, honoring server delays up to two minutes."""
    if isinstance(error, APIStatusError):
        if error.status_code not in {408, 409, 429} and error.status_code < 500:
            return None
        headers = error.response.headers
        value = headers.get('retry-after-ms')
        divisor = 1000.0
        if value is None:
            value = headers.get('retry-after')
            divisor = 1.0
        if value is None and isinstance(error.body, dict):
            value = error.body.get('retry_after')
        if value is not None:
            try:
                delay = float(value) / divisor
            except (TypeError, ValueError):
                try:
                    date = parsedate_to_datetime(str(value))
                    delay = (date - datetime.now(timezone.utc)).total_seconds()
                except (TypeError, ValueError, OverflowError):
                    delay = -1.0
            if math.isfinite(delay) and delay >= 0:
                # Do not retry earlier than a valid server-requested delay.
                return delay if delay <= 120 else None
    elif not isinstance(error, (APIConnectionError, httpx.TransportError, _RetryableGenerationError)):
        return None
    return min(2.0 ** min(retry, 6), 60.0)


def image_content(label: str, png: bytes) -> list[dict[str, str]]:
    """Encode a labelled PNG without altering its pixels."""
    encoded = base64.b64encode(png).decode("ascii")
    return [{"type": "input_text", "text": label},
            {"type": "input_image", "image_url": f"data:image/png;base64,{encoded}"}]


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
    """Use an explicitly selected vision model, finite timeout, and observable responses."""

    def __init__(
        self, model: str, *, client: OpenAI | None = None,
        timeout: float = 60.0, max_retries: int = DEFAULT_MAX_RETRIES,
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
        self.max_retries = max_retries
        self.max_output_tokens = max_output_tokens
        self.reasoning_effort = reasoning_effort
        self.image_max_side = image_max_side
        self._owns_client = client is None
        self.client = (
            OpenAI(timeout=timeout, max_retries=0) if client is None
            else client.with_options(timeout=timeout, max_retries=0)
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
                content.extend(image_content(json.dumps({
                    "image_group": label, "camera_id": observation.camera_id,
                    "observation_step": observation.step,
                }), buffer.getvalue()))
        # Some Responses gateways check only input messages (not instructions)
        # for the explicit JSON request required by json_object mode.
        content.append({"type": "input_text", "text": "Return only the requested JSON object."})
        return self._request_with_retries(
            instructions, [{"role": "user", "content": content}],
            parse_json=True, options=dict(text={"format": {"type": "json_object"}}),
            event_payload=dict(input=[{"role": "user", "content": content}], payload=payload, images=[
                {"group": label, "camera_id": observation.camera_id, "step": observation.step}
                for label, observations in image_groups for observation in observations
            ], previews=tuple(
                ImageObservation(f"{label}/{observation.camera_id}", observation.step, observation.pixels)
                for label, observations in image_groups for observation in observations
            ) if self.observer is not None else ()),
        )

    def build_request(self, instructions, messages, **options):
        """Build the exact wire request, also usable for persistent recordings."""
        return dict(
            model=self.model, instructions=instructions, input=messages, **options,
            max_output_tokens=self.max_output_tokens, store=False, stream=True,
            **({"reasoning": {"effort": self.reasoning_effort}}
               if self.reasoning_effort is not None else {}),
        )

    def request(self, instructions, messages, *, event_payload=None, **options):
        """Generate a complete response, retrying recoverable failures within one budget."""
        return self._request_with_retries(instructions, messages, event_payload=event_payload, options=options)

    def _request_with_retries(self, instructions, messages, *, event_payload=None, options, parse_json=False):
        """Share one retry budget across transport, streaming, and JSON validation."""
        first_request = self._request_id + 1
        for attempt in range(self.max_retries + 1):
            try:
                response = self._request_once(
                    instructions, messages, event_payload=event_payload, options=options,
                    attempt=attempt + 1, retry_of=first_request if attempt else None,
                )
                if not parse_json:
                    return response
                try:
                    return parse_json_object(_response_text(response))
                except AgentResponseError as exc:
                    raise _RetryableGenerationError(str(exc)) from exc
            except (APIConnectionError, APIStatusError, httpx.TransportError, _RetryableGenerationError) as exc:
                if attempt >= self.max_retries:
                    raise
                delay = _retry_delay(exc, attempt)
                if delay is None:
                    raise
                publish(self.observer, 'model_retry', role=self.role, model=self.model,
                        request_id=self._request_id, attempt=attempt + 1, next_attempt=attempt + 2,
                        max_attempts=self.max_retries + 1, delay_seconds=delay, error=str(exc))
                while delay > 0:
                    interval = min(30.0, delay)
                    time.sleep(interval)
                    delay -= interval

    def _request_once(self, instructions, messages, *, event_payload, options, attempt, retry_of):
        """Send a Responses request with shared limits, lifecycle events and validation.

        Domain agents retain ownership of their prompts, tools and conversation.
        Event metadata may reference a saved request instead of retaining its input.
        """
        self._request_id += 1
        metadata = dict(role=self.role, model=self.model, request_id=self._request_id,
                        attempt=attempt, max_attempts=self.max_retries + 1, retry_of=retry_of)
        details = {"input": messages} if event_payload is None else dict(event_payload)
        publish(self.observer, "model_request", **metadata, instructions=instructions, **details)
        started = time.monotonic()
        try:
            response = None
            # Terminal events contain the full Response, including tool calls,
            # usage and refusals. Never parse partial text as a completed program.
            with self.client.responses.create(**self.build_request(instructions, messages, **options)) as stream:
                for event in stream:
                    if event.type in {'response.completed', 'response.incomplete', 'response.failed'}:
                        response = event.response
                        break
                    if event.type == 'error':
                        code = getattr(event, 'code', None)
                        error_type = (AgentResponseError if code in {
                            'invalid_request_error', 'invalid_api_key', 'permission_denied',
                            'context_length_exceeded', 'content_filter',
                        } else _RetryableGenerationError)
                        raise error_type(f'Model stream error: {event.message}')
            if response is None:
                raise _RetryableGenerationError('Model stream ended without a terminal response')
        except Exception as exc:
            publish(self.observer, "model_error", **metadata, error=str(exc),
                    duration_seconds=time.monotonic() - started)
            raise
        # Reasoning and other non-message output items may have null content.
        refusals = [
            part.refusal for output in (response.output or ())
            for part in (getattr(output, "content", None) or ())
            if getattr(part, "type", None) == "refusal"
        ]
        publish(self.observer, "model_response", **metadata,
                duration_seconds=time.monotonic() - started,
                usage=response.usage.model_dump() if getattr(response, "usage", None) is not None else None,
                status=response.status, text=_response_text(response),
                response=response.model_dump() if hasattr(response, "model_dump") else None,
                refusals=refusals)
        if refusals:
            raise AgentResponseError(f"Model refused: {refusals[0]}")
        if response.status != "completed":
            raise _RetryableGenerationError(f"Model response was {response.status}")
        return response
