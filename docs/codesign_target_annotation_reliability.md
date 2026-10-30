# Target annotation reliability and representative evaluation

Run the ten-task regression from the repository root:

```bash
uv run python -m codesign.target_annotation.evaluate --workers 2 --replay
```

This runs five tasks from each assistant suite, each with at most five complete
program attempts. Success stops repair early. Replay is a separate reset and
execution of the accepted program, not a sixth repair attempt. Each task runs in
its own process. `summary.json` records completed outcomes incrementally; each
task directory retains model events, programs, reports, traces, and videos.
Use `--output` to choose a new output directory and `--model` / `--critic-model`
to override the configured models. Existing output directories are not reused.

| Suite | Representative tasks |
| --- | --- |
| workstation_assistant | Open top drawer; throw bottle to trash; turn off lamp; eraser from drawer to desk; stapler from desk to drawer |
| pantry_assistant | Open top drawer; open microwave; open fridge; snack box from drawer to counter; mug from counter to coffee machine |

For a single task or a custom subset:

```bash
uv run python -m codesign.target_annotation.runner --suite pantry_assistant \
  --tasks pantry_open_top_drawer open_microwave_door --replay
```

## Recovery and physical execution

The shared Responses client uses `stream=True`, consumes server-sent events, and
accepts output only after a terminal response event. The complete response retains
JSON output, native tool calls, usage, and refusal information. Streams are closed
on every exit path, including before a retry.
See the [official streaming guide](https://developers.openai.com/api/docs/guides/streaming-responses).

The shared client retries recoverable failures three times after the initial
request (four attempts total). A single budget covers connection/read timeouts,
HTTP 408/409/429/5xx errors, truncated or failed streams, incomplete/failed
responses, and malformed JSON. Default delays are 1, 2, and 4 seconds. Valid
`Retry-After`, `retry-after-ms`, or gateway-body `retry_after` delays up to 120
seconds take precedence; longer server delays stop retries instead of retrying
earlier. Authentication errors, other permanent HTTP errors, refusals, and user
cancellation are not retried. `max_retries=0` disables retries.

Critic failure no longer ends an otherwise usable execution loop. After the
client's retries and one domain-schema correction, an invalid
or unavailable critic produces a saved fallback repair plan containing the actual
execution failure and `critic_error`. The next code generation uses that evidence
directly. SDK-internal retries and the code agent's former outer transport loop
are disabled so they cannot multiply the shared budget. Generation retries do not
consume a program attempt or step the simulator. Persistent code-service and
simulator infrastructure failures remain visible terminal failures. Neither
fallback nor critic advice can override acceptance.

The critic receives the latest six primitive boundary measurements, including
finger openings and contacts, alongside the existing synchronized images and
events. Capture IDs, individual camera-frame IDs, and stable `boundary_N` measurement IDs
are valid evidence references. The critic receives the explicit valid-ID list;
boundary-index spellings are normalized only when the referenced measurement exists.
The shared client handles JSON parse retries; the critic's format correction is
reserved for domain-schema errors.

Free transfers validate their start and goal before searching. A colliding endpoint
is reported separately, including the colliding bodies. Fully checked elevated
routes are tried before the existing sampled search. A held object must be lifted
or extracted from its support with a prescribed contact path before free transfer.
The planner does not disable furniture collisions to find a route.

`run` defaults to at most 0.08 m/s. Both motion calls accept `linear_speed`, bounded
by the configured transfer speed; use approximately 0.03 m/s for delicate final
approaches. Requested speeds are retained in exported constraints. The carry-loss
check applies to free objects, not articulated handles; articulation motion still
has tracking, contact, penetration, budget, and canonical evaluator checks.

Role prompts contain instructions, output contracts, evidence rules, and general
physical-execution guidelines. They do not prescribe task-specific poses,
quaternions, grasp offsets, correction increments, or recovery recipes. The API
text supplies factual coordinate conventions and execution limits. Context includes
resolved initial link poses, named handle/control collision geometry in world
coordinates, and initial task metrics. These are explicitly privileged simulator
measurements, not inferred vision. Initial geometry must be refreshed through link
queries after moving an articulation.

API v2 also exposes current collision geometry, Piper pad geometry, read-only
pose/path/grasp preflight, and bounded grasp candidate generation. See
[Geometry and preflight API](codesign_target_annotation_geometry.md) for contracts,
limits, and examples. The checks run on copied data and retain the live simulator's
physics and independent acceptance rules. Geometric feasibility does not predict
grasp retention or articulation progress.

## Per-request token usage

Each task run using an LLM writes `token_usage.json` beside `model_events.jsonl`.
The ledger contains one entry in `requests` per code or critic client request,
identified by `role` and `request_id`. Entries are written before sending the
request, then updated when the response or error arrives, so an interrupted
request remains visible with `status: "pending"`.

Each entry records the model, timestamps, status, duration, and `input_tokens`,
`output_tokens`, and `total_tokens`. The original provider `usage` object is also
retained, including cached-input and reasoning-output details when supplied.
`totals` and `by_role` sum reported counts and count requests with missing usage
separately. Missing counts remain `null`; they are not estimates or zero-token
requests. Incomplete responses and invalid generated JSON still retain any
provider-reported usage.

Each retry and critic format-correction request gets a separate entry. Records
include `attempt`, `max_attempts`, and `retry_of` to associate retries with the
initial request. SDK-internal retries are disabled. `model_events.jsonl` retains
the sanitized request/response/error events and `model_retry` events describing
the failure, next attempt, and backoff. No model calls are made by `--program`
execution or simulation replay.

## Regression checks

```bash
uv run python -m unittest tests.test_target_annotation \
  tests.test_target_annotation_geometry \
  tests.test_target_annotation_evidence tests.test_target_annotation_hand \
  tests.test_target_annotation_model_recording tests.test_agent_client_retries -q
```

Checks cover five-attempt continuation with an unavailable critic, no sixth
attempt, pantry CLI selection, collision endpoint diagnosis and checked clearance
routes, bounded contact speeds, articulated versus carried objects, measured
boundary evidence, malformed critic JSON recovery, and ten-task aggregation.

## Continuing a failed task in a fresh run

Use `--repair-from /absolute/path/to/prior/run` with one task to seed a new
agent run with completed prior programs, reports, and repair plans. For a final
attempt without a critic plan, the agent also receives the recent events and
boundary measurements. The source task, layout, style, seed, and initial-state
identity must match. The new run resets the simulator and retains its own
five-attempt limit, logs, and acceptance checks; source artifacts are untouched.
`repair_source.json` records the imported evidence. Within a run, the history
also retains prior program sources so repairs can recover previously working
behavior after an unsuccessful revision.

Grasp search returns `rejection_examples`, containing one measured rejection per
reason, alongside aggregate counts. These examples identify actual blocking
geometry and tested poses without treating an unsuccessful bounded search as
proof that no feasible grasp exists.

`--reference-run /absolute/path/to/successful/run` supplies an accepted program
from another task as labeled evidence. Repeat the option to include several
references. The current context records each reference's task, scene selection,
program, and acceptance manifest. The agent must adapt it to current measurements
and satisfy the current evaluator independently; references do not bypass reset,
execution, collision checks, or acceptance. This supports reuse across related
tasks without adding task-specific recipes to role prompts.
