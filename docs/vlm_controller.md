# VLMController scaffold

For a runnable real Gymnasium example with live conversation, subgoals, and
camera observations, see [Cube stack with Viser](cube_stack_vlm.md).

`VLMController` in `controller/vlm.py` extends `BaseController` in
`controller/base.py`. A planner
produces ordered subgoals, an actor selects tools or declares a transition,
and the controller owns execution and episode state.

## Existing interface and integration boundary

Keep the existing interface:

```python
class VLMController(BaseController):
    def __init__(self, context, *, planner, actor, tools):
        super().__init__(context)
        ...

    def control(self, obs):
        ...
```

`control(obs)` returns a mapping from robot IDs to bounded NumPy action vectors.
The controller and its tools consume public observations and metadata. They do
not receive the environment, simulator, evaluator, or callbacks that step the
world. Only the runner calls `env.step(action)`.

The current runner in `evaluation/worker.py` supplies the language instruction
as `context["description"]`, constructs `Controller(context)` once per episode,
and owns the environment step budget. A small concrete `Controller` wrapper can
construct configured planner, actor, and tool dependencies before calling the
constructor above. Dependency objects should not be stored in `context`.

The evaluation runner integrates the controller lifecycle:

- Supplies the public `max_steps` budget in context, and tracks actual environment
  steps in the runner. Do not equate model calls or tool calls with world steps.
- Inspects the controller's `done` and `stop_reason` after `control`, before
  applying another action. Calls optional `on_step(obs)` after each actual
  environment step and `on_episode_end(reason, final_obs)` when the runner stops.

The base action API is unchanged. Existing controllers need not implement the
optional hooks. Custom runners using `VLMController` must acknowledge each
applied action with `on_step` before asking for another action. This prevents a
motion execution from consuming the same observation twice as if time advanced.

## Object structure

| Object | Responsibility |
| --- | --- |
| `VLMController` | Own state, invoke agents, validate decisions, dispatch tools, advance subgoals, expose completion. |
| `PlannerAgent` | `plan(PlannerContext) -> Plan`; produce an ordered, nonempty list of subgoals. |
| `ActorAgent` | `decide(ActorContext) -> ActorDecision`; select exactly one `tool`, `finish`, `replan`, or `abort`. |
| `ToolRegistry` | Expose tool descriptions and argument schemas; validate names and arguments; construct executions. |
| `ToolExecution` | Run perception or advance a motion primitive from observations, yielding an action or a final result. |
| `ObservationAdapter` | Extract labeled camera images and public measurements; copy subgoal-start images. |
| `ControllerState` | Store the active plan, subgoal position, image snapshot, history, active tool, and lifecycle status. |

Planner and actor are distinct roles with separate prompts and response contracts.
They may use the same VLM backend. Keep provider-specific model calls behind
these interfaces so the controller can be exercised with fake agents and tools.

## Data contracts

### Subgoals and planner context

`Subgoal` contains `id`, `detail`, and `success_criteria`. Criteria should describe
observable evidence the actor can use to decide whether the subgoal is achieved.
`Plan` contains `subgoals: list[Subgoal]` in execution order.

`PlannerContext` contains:

- Current image observation(s), labeled by camera and observation step.
- The original language instruction, retained for every replan.
- Optionally, the replan reason and a compact record of completed work to avoid
  repeating already completed actions.

Initial planning uses the first observations received by `control`, not the
constructor, because the constructor only has static metadata. Replanning uses
fresh current observations. The replacement plan describes remaining work from
the current world state.

Example planner response:

```json
{
    "subgoals": [
        {
            "id": "grasp_object",
            "detail": "Grasp the requested object.",
            "success_criteria": "The object is held securely by the gripper."
        },
        {
            "id": "place_object",
            "detail": "Place the object at the requested destination.",
            "success_criteria": "The released object rests at the destination."
        }
    ]
}
```

### Actor context and decisions

`ActorContext` contains:

1. Image observation(s) copied when the current subgoal started.
2. Current image observation(s), with matching camera labels where available.
3. The current subgoal, including its success criteria.
4. Ordered tool calls and their outputs for this subgoal.

Also provide available tool names, descriptions, and argument schemas. The
original instruction and remaining budget may be included as supporting context.
On the first actor call for a subgoal, start and current images are identical
and the subgoal's tool history is empty.

`ActorAgent` sends current images and available tool preview images by default.
Set `ActorAgent(client, send_subgoal_start_images=True)` to also send the fixed
subgoal start images. In `evaluation/runner.py` and the experiment runners, enable this
with `--actor-send-subgoal-start-images`; it is disabled by default.

The actor returns exactly one of these mutually exclusive response shapes:

```json
{"action": "tool", "tool": "tool_name", "args": {}}
```

```json
{"action": "finish", "reason": "Observed evidence that the subgoal is achieved."}
```

```json
{"action": "replan", "reason": "The current state no longer fits this plan."}
```

`finish` applies only to the current subgoal. `replan` invalidates the entire
remaining plan. A tool completing successfully does not itself finish a subgoal;
the actor must assess the result and observations, then explicitly return
`finish`.

`{"action": "abort", "reason": "Observed blocker or insufficient remaining budget."}`
stops the controller with `status = failed`. It preserves the unfinished subgoal
and history, emits no additional action, and never claims task success. Replanning
cannot replenish the physical step budget; use abort when no supported recovery
can fit, rather than repeatedly asking for the same infeasible remaining plan.

### Controller state

| Field | Initial value / meaning |
| --- | --- |
| `instruction` | Original language instruction. |
| `subgoals` | `[]`; the latest accepted planner output. |
| `subgoal_index` | `0`; zero-based position in that plan. |
| `plan_revision` | `0`; increment when a new plan is accepted. |
| `subgoal_start_images` | `None`; immutable copies captured on subgoal entry. |
| `tool_history` | `[]`; ordered calls and results for the current subgoal. |
| `active_tool` | `None`; an execution awaiting further observations/actions. |
| `episode_history` | Archived plans, subgoal histories, transitions, and reasons. |
| `replan_reason` | `None`; retained until the replacement plan is accepted. |
| `status` | `running`, `completed`, `budget_exhausted`, or `stopped` for an external episode outcome. |
| `stop_reason` | `None`, then the terminal explanation. |
| `steps` | Actual environment steps acknowledged through `on_step`. |
| `feedback` | Latest recoverable response/argument validation error. |
| `external_stop_reason` | Authoritative runner outcome, separate from the actor's claim. |

Expose `current_subgoal` as a derived property and `done` as
`status != "running"`. Avoid storing a second copy of the current subgoal.
After the last `finish`, preserve the final plan and set the index to its length.
Check terminal status before checking for an empty plan so completion never
accidentally triggers planning.

A tool history entry records a call ID, plan revision, subgoal ID, tool name,
arguments, start/end observation steps, status, and output or error. Tool outputs
may reference image artifacts or large geometry rather than embedding them in
every prompt. Preserve ordering and make outputs available to subsequent calls.

## Tool execution across environment steps

Provide two execution paths behind the same registry:

- Perception tools operate on current observations and return results without
  advancing the environment.
- Motion primitives create an execution that yields one bounded robot action
  per `control(obs)` call. They inspect subsequent observations to determine
  progress, completion, or failure.

A tool implements `ToolExecution.advance(obs) -> ToolTick`, where
`ToolTick` contains exactly one of `action` with normalized robot actions,
`joint_targets` with physical joint targets, or `result` with a `ToolResult`.
The controller normalizes physical targets while preserving other joint and
gripper hold commands. Results contain a success/error status and structured output.
Only one execution is active at a time. Do not invoke the actor again while a
motion execution is still running.

After yielding the final motion action, wait for the resulting observation
before reporting execution completion. Submitting a target is not evidence
that the robot reached it. Trajectory chunks likewise need explicit results
indicating whether the requested motion is complete or further motion is needed.

Tool adapters can use public measurements and external perception/motion
services, but must not advance the environment internally. Convert physical
joint targets using `joint_targets_to_action` where applicable; logical gripper
actions need their own adapter, as the base helper rejects them.

Validate action keys, shapes, finite values, declared bounds, and dtype before
returning. A hold action must preserve appropriate joint/gripper targets;
an all-zero vector is not generally a hold for absolute-joint actions.

## Control mechanism

Each `control(obs)` call runs a bounded amount of reasoning and returns at most
one environment action:

1. If terminal, return a valid hold action without invoking models or tools.
   The integrated runner detects `done` and does not apply that placeholder.
2. If a motion tool is active, advance it with `obs`. Return immediately if it
   yields an action. Otherwise record its result and clear `active_tool`.
3. If `subgoals` is empty, invoke the planner with current images and the original
   instruction. Validate and store its plan, increment `plan_revision`, set the
   index to zero, and enter the first subgoal.
4. Entering a subgoal copies the current images and initializes an empty local
   tool history. Keep this snapshot fixed until the next subgoal or replan.
5. Invoke the actor with the current subgoal context and validate its decision.
6. Dispatch the decision according to the transition table below.
7. Continue reasoning with the same observations for immediate tool results or
   transitions, until an action is ready, completion occurs, or the per-call
   reasoning limit is reached. At that limit, yield a valid hold action so the
   runner can advance the environment and enforce its step budget.

| Decision | State change | Next operation |
| --- | --- | --- |
| `tool` | Record call; start validated tool execution. | Return its next motion action, or record an immediate result and invoke actor again. |
| `finish`, more subgoals | Archive current history and reason; increment index; capture new start images; clear local history. | Invoke actor for the next subgoal. |
| `finish`, last subgoal | Archive history and reason; set index to plan length; set `status = completed`. | Stop controller reasoning and signal `done`. |
| `replan` | Archive old plan/history and reason; clear subgoals, local history, and start images; reset index to zero. | Invoke planner with current images and original instruction. |
| `abort` | Archive unfinished history and reason; set `status = failed`. | Stop reasoning without another robot action. |

The actor only decides between tool executions, so no motion is in flight when
it requests a replan. If asynchronous interruption is added later, cancel any
active execution and invalidate its pending actions before replacing the plan.

On environment budget exhaustion, stop issuing actions or model requests, mark
any active tool interrupted, and record `status = budget_exhausted`. Exhaustion
is not successful completion. The runner supplies the final observation through
the lifecycle notification; no extra environment step is allowed.
Existing environment termination, failure, and evaluator success signals remain
authoritative runner stop conditions. Record them as external episode outcomes.
An actor's completion claim must not overwrite evaluator success.

## Validation and bounded progress

- Reject empty planner output and malformed subgoals. An empty list means
  planning is required, never successful completion. If the instruction is
  already satisfied, the planner can emit one verification subgoal that the
  actor immediately finishes based on evidence.
- Reject unknown actions, unknown tools, invalid arguments, and missing reasons
  before execution. Feed structured validation feedback into the next model
  attempt without advancing the subgoal.
- Record recoverable tool failures as outputs so the actor can retry, choose a
  different tool, or request a replan. Never silently treat failure as success.
- Bound model retries and reasoning operations per `control` call, including
  planner retries, perception calls, and repeated replans. Use finite request
  timeouts; otherwise the runner cannot regain control to enforce its budget.
- When a recoverable limit is reached, preserve state and return a hold action.
  Nonrecoverable configuration or infrastructure errors should surface to the
  runner as errors, not as `finish` decisions.
- Missing required camera images should produce explicit input feedback or an
  error; do not manufacture observations or silently use stale images.

## Implementation layout

```text
controller/
    base.py
    vlm.py                  VLMController and ControllerState
    observations.py         Validated camera snapshots
    tools/
        protocol.py         Tool definitions, results, and execution adapters
        registry.py         Registration and argument validation
        artifacts.py        Episode-local masks, clouds, and service outputs
        geometry.py         Frame transforms and calibrated depth projection
        schemas.py          Shared argument schema primitives
        perception/         SAM3 segmentation and point-cloud extraction
        grasping/           Grasp prediction and candidate frame conversion
        motion/             move_to planning/execution and joint tools
        manipulation/       Service configuration and registry assembly
    agents/
        __init__.py         Public agent/client imports
        client.py           OpenAI Responses client, PlannerAgent, ActorAgent
        models.py           Contexts, response types, schemas, and protocols
        prompts.py          Role prompts and textual context serialization
```

State is available through `controller.state`; `current_subgoal`, `done`,
`stop_reason`, and `remaining_steps` are derived controller properties. Each
episode gets a fresh controller instance.

## Configuring agents and tools

Install the project dependencies with `uv sync --locked`. Set `OPENAI_API_KEY`
and choose a vision-capable model supporting Responses JSON mode through your
configuration, such as `OPENAI_MODEL`. No model or credentials are hardcoded.

```python
import os

from controller.agents import ActorAgent, PlannerAgent
from utils.agents.client import OpenAIAgentClient
from controller.vlm import VLMController
from controller.tools import ToolRegistry


def build_controller(context, tool_definitions, initial_logical_actions):
    client = OpenAIAgentClient(os.environ["OPENAI_MODEL"], timeout=60)
    controller = VLMController(
        context,
        planner=PlannerAgent(client),
        actor=ActorAgent(client),
        tools=ToolRegistry(tool_definitions),
        initial_logical_actions=initial_logical_actions,
        max_reasoning_steps=16,
    )
    return controller, client
```

The caller closes an owned model client with `client.close()` after the episode,
preferably in `finally`. Alternatively inject an existing `OpenAI` instance
through `OpenAIAgentClient(..., client=sdk_client)` and manage its lifetime in
the caller. Planner and actor can use separate clients and model names.
For the evaluation loader, provide a candidate `Controller(context)` wrapper
that constructs these dependencies and your robot-specific tool registry.

`initial_logical_actions` maps logical action IDs to normalized initial hold
values. Supply them explicitly for grippers: their state cannot be inferred from
the physical joint-target ranges. Subsequent holds preserve the last logical
command and hold measured physical joint positions.

The OpenAI client sends labeled PNG camera images as data URLs, disables server
storage, and requests JSON output. Response schemas are included in the prompts
and validated locally. JSON mode allows arbitrary registered tool argument
schemas; it does not promise server-side schema enforcement. Invalid responses,
refusals, and incomplete output become bounded validation feedback. API errors
such as authentication failures surface to the runner. Model requests use a
finite timeout and three shared-client retries by default (four attempts total),
covering transient transport failures, interrupted streams, incomplete responses,
and malformed JSON. SDK-internal retries are disabled so these limits do not
multiply. Set `max_retries=0` to disable shared-client retries.

The four manipulation service tools are implemented in `controller/tools/manipulation`.
See [Manipulation tool integration](vlm_manipulation_tools.md) for registry setup,
robot/frame configuration, and the SAM3 → grasp → move_to flow.

Tool definitions supply a name, description, JSON object argument schema, and
`factory(args, context) -> ToolExecution`. Register your perception and motion
service adapters here, or use the supplied manipulation registry.
Factories receive copies of arguments and public metadata. Executions receive
copies of observations. Tool outputs must be JSON serializable, with finite
numbers; use references for large artifacts. Raise `ToolError` for recoverable
failures, or return `ToolResult("error", error="...")`.

For example, this perception tool reports which camera images are available:

```python
from controller.tools import PerceptionExecution, ToolDefinition, ToolResult


def camera_inventory(obs):
    return ToolResult("success", {
        camera_id: {"height": frame.shape[0], "width": frame.shape[1]}
        for camera_id, frame in obs["camera_rgb"].items()
    })


camera_tool = ToolDefinition(
    name="camera_inventory",
    description="Report the sizes of the currently available camera images.",
    parameters={"type": "object", "properties": {}, "additionalProperties": False},
    factory=lambda args, context: PerceptionExecution(camera_inventory),
)
```

`ActionSequence(actions, assess)` adapts a sequence of normalized robot action
mappings. Its `assess(final_obs) -> ToolResult` callback runs only after the last
action has been applied and a new observation arrives. Implement `ToolExecution`
directly for closed-loop primitives that choose each action from measurements.
Tools must return promptly or use finite service timeouts. No tool may hold an
environment reference or call `env.step`.

## Custom runner lifecycle

```python
reason = "step_limit"
for step in range(context["max_steps"]):
    action = controller.control(obs)
    if controller.done:
        reason = "controller_done"
        break
    obs, reward, terminated, truncated, info = env.step(action)
    controller.on_step(obs)
    if terminated or truncated:
        reason = "time_limit" if truncated else "terminated"
        break
controller.on_episode_end(reason, obs)
```

The evaluation runner additionally checks its evaluator's success/failure
signals. Keep these separate from an actor's completion claim. Environment
budget exhaustion interrupts active tools without another inference request.

## Verification

```bash
uv run --locked python -m unittest tests.test_vlm_controller tests.test_vlm_agents tests.test_vlm_runner
```

These tests use deterministic agents/tools, the real OpenAI SDK with a fake HTTP
transport, and the actual evaluation worker with a fake simulator. They cover
planning, tool history, image snapshots, motion across steps, replanning,
completion, validation feedback, bounded reasoning, and budget exhaustion.
No API key, paid requests, or robot simulation is needed for these tests.

API references:
[image inputs](https://developers.openai.com/api/docs/guides/images-vision) and
[JSON mode](https://developers.openai.com/api/docs/guides/structured-outputs).

## Efficient manipulation

The standard prompts prefer direct `move_to` execution: motion planning already
checks IK and path collision. Use `execute=false` to screen candidates when
feasibility is uncertain or to diagnose a planning failure. Actor requests include fresh public robot
proprioception (`current_robot_state`) and names of calibrated depth cameras.
Ordinary gripper commands no longer require a separate `inspect_joints` call.

`move_to(from_current=true, offset_world=[dx, dy, dz], cartesian=true)` resolves
one target from the measured tool pose when execution begins, preserving orientation.
The target stays fixed across truncated chunks; offsets are not reapplied each step.
This supports lifts, drawer pulls, and retreats without model-side pose arithmetic.
An endpoint with less than 0.0001 rad (or metres for linear joints) error variation over at least one second
(and ten observations) returns a stalled error early. Success still requires all
configured joint and Cartesian tolerances.

Grasp results expose `pad_contact_center_world`. For upright regular bottles,
`strategy=body_center` places calibrated pads at the observed body midpoint with
tilted approaches. It assumes visible sides and does not reconstruct hidden geometry
or guarantee contact stability. Use fused views, inspect masks, and verify a short
lift before carrying. Drawer guidance requires actual observed opening sufficient
for both object and fingers; a short retention pull is not a completed opening.

`python -m evaluation --reasoning-effort low` is the default. Use `--reasoning-effort default`
for models that do not accept a reasoning setting. Model images are bounded to
1024 pixels on their longest side; old tool previews are omitted after the world
advances. Original perception images and depth calibration are unchanged. Model
requests have a 90-second timeout per attempt (`--model-timeout`) and up to three
shared-client retries with backoff.
Model events record request duration and usage, and episode reports
include wall time, model-call counts, and tool-call counts.
