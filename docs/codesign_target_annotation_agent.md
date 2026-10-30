# Annotation agent: code execution and visual repair

## Scope and loop

Implement Stage 1 of the [annotation workflow](../codesign/target_annotation/plan.md)
on the floating-hand environment described in the
[integration plan](codesign_target_annotation_integration.md).

The orchestrator runs at most **five complete program attempts**: one initial
generation and up to four repaired versions. Each attempt starts from the same
initial task instance. A turn is a program attempt, not an individual primitive
call or model request.

```mermaid
flowchart TD
    C[Task context and initial images] --> A[Code agent]
    A --> P[Complete Python program]
    P --> E[Reset and execute]
    E --> L[Execution report and video]
    L --> S{Accepted by simulator checks?}
    S -->|Yes| D[Store successful annotation]
    S -->|No, attempts remain| V[VLM critic]
    C --> V
    V --> R[Structured repair plan]
    R --> A
    S -->|No, attempt 5| F[Store failed run and stop]
```

The code agent produces code; the critic diagnoses failures and proposes repairs;
the executor owns physics and success evaluation. The critic cannot mark an
unsuccessful simulation as successful. Save failed-attempt artifacts as well as
successful annotations, but only export accepted annotations to codesign.

## Agent inputs and outputs

### Immutable task context

Build `TaskContext` once per run, before calling either agent:

- Task ID, suite, instruction, canonical task YAML, and resolved workspace YAML.
- Layout, style, seed, asset identities, simulator/controller configuration, and
  an initial-state identifier used to verify consistent resets.
- Initial camera images, camera names and calibration, and initial measured TCP
  pose and gripper opening.
- Hand identity, TCP convention, opening limits, units, coordinate frames, and
  versioned primitive API documentation with short examples.
- Registered entity/link/region IDs available to predicates and pose references.
- Position/orientation tolerances, contact rules, execution budgets, and the
  canonical success condition. These acceptance settings are executor-owned.

Clearly distinguish geometry provided by workspace/task documents from camera
observations and any privileged simulator measurements. Neither agent should
assume a world pose is known merely because an object name is available.

### Code agent

On attempt 1, supply `TaskContext` and initial images. On later attempts, also
supply the previous complete program, its execution summary, the latest repair
plan, and a compact ledger of earlier failed changes. Include critic-selected
evidence frames if they are needed to understand the proposed correction.

Return a validated `ProgramCandidate` JSON object:

```json
{
  "program_source": "def main(api):\n    ...\n",
  "summary": "Open the drawer, extract the book, insert and release it.",
  "changes": []
}
```

Always return the complete executable program; the orchestrator saves a diff for
review. This avoids ambiguous patch application and makes each attempt replayable.
Use stable semantic step labels across revisions, such as `book_approach` and
`book_extraction`, to align logs and critic advice with code.

The code agent must preserve the task goal and API contracts. It may change grasp
candidates, poses, paths, ordering, speeds within configured limits, and useful
intermediate assertions. It cannot change the canonical evaluator, collision
policy, tracking acceptance limits, or scene assets to obtain success.

### VLM critic

After a failed attempt with remaining budget, provide:

- Task context and the exact executed program, with line numbers and source hash.
- Structured execution summary, failed primitive/assertion, exception traceback,
  relevant measured state, task metrics, and recent event details.
- Timestamped temporal observations from all selected camera videos, emphasizing
  the failed action and its lead-up. Include initial and final views.
- Earlier repair summaries, so the critic can identify repeated failures.

Return a validated `RepairPlan`, for example:

```json
{
  "failure_category": "grasp_lost",
  "failed_step": "book_extraction",
  "observations": [
    {"evidence_ids": ["event_42", "cam_front_frame_87"],
     "description": "The book remains on the shelf as the fingers lift away."}
  ],
  "hypotheses": [
    {"description": "The fingers closed above the book edge.", "confidence": "medium"}
  ],
  "edits": [
    {"step_id": "book_approach",
     "instruction": "Recompute the grasp height from the book frame and TCP offset."},
    {"step_id": "book_extraction",
     "instruction": "Verify sustained finger contact before starting extraction."}
  ],
  "preserve_steps": ["drawer_opening", "handle_retreat"],
  "checks_next_attempt": ["The book moves with the hand during extraction."]
}
```

Separate visible/measured observations from causal hypotheses. Reference actual
frame and event IDs; validate those references. Prefer concrete, localized repairs
and preserve portions that worked. Do not invent precise metric corrections from
uncalibrated images. If evidence is occluded or incomplete, state that uncertainty
and propose an observation or geometry calculation to resolve it.

## Executable program interface

Provide one entry point, `main(api)`, through a dedicated worker. Proposed calls:

```python
def main(api):
    api.move_to(pregrasp_book, step_id="book_pregrasp")
    api.run(book_approach, step_id="book_approach")
    api.gripper.close(step_id="book_close")
    assert api.is_grasped("book"), "Book grasp failed"
    api.run(book_extraction, step_id="book_extraction")
    api.move_to(preplace_book, step_id="book_transfer")
    api.run(book_insertion, step_id="book_insertion")
    api.gripper.open(step_id="book_release")
    api.run(book_retreat, step_id="book_retreat")
    api.wait(0.5, step_id="settle")
    assert api.task_success(), "Book placement incomplete"
```

This snippet illustrates the interface; the complete generated program must
define its poses and trajectories and include any necessary drawer-opening phase.
`wait` advances simulation through the task control loop, not wall-clock sleep.
All actions are synchronous from the program's perspective. Record their actual
execution in the host process through the narrow RPC interface described in the
integration plan. No additional model calls occur inside a program attempt.

Log predicate queries with their arguments and measured results. Instrument
Python assertion statements in the worker to record source locations and outcomes,
including expressions such as `joint_fraction(...) >= threshold`. Ensure assertions
are not removed by Python optimization. The host latches failed assertions and
failed primitive calls: catching their exceptions in generated code cannot turn
the attempt into an accepted annotation. A false predicate query alone is not a
failure unless asserted; programs may use queries to branch.

Compile and validate the candidate before advancing physics. Syntax errors,
unsupported API calls, and invalid numeric inputs become structured failed
attempts. Bound Python wall time, simulation duration, primitive count, trajectory
size, and captured output. The worker gets API proxies and numerical helpers,
not mutable simulator state. Reuse the existing isolated-worker pattern; retain
the calculation-only contract of `controller/tools/python_tool.py`.

## Execution report and synchronized visual evidence

The host owns an `ExecutionReport` with at least:

| Field | Contents |
| --- | --- |
| Identity | Run ID, attempt number, program hash, task/scene identity |
| Outcome | `accepted`, `failed`, or `infrastructure_error`; specific reason |
| Progress | Last completed step, active/failed step, source location |
| Error | Exception type/message/traceback or structured primitive failure |
| Measurements | Requested/measured TCP, tracking error, finger opening, contacts, object/articulation state |
| Assertions | Predicate arguments, values, expected condition, pass/fail |
| Task evaluation | Canonical success, failure, termination/truncation, metrics |
| Budgets | Simulation time, wall time, steps, primitive calls |
| Evidence | Event log, frame index, videos, traces, boundary-state references |

Use an append-only event log with stable event IDs. Every event includes attempt,
simulation time, control step, primitive ID, and source location when available.
Keep physics samples in a separate trace rather than inserting large arrays into
model context. Preserve raw logs; prepare a bounded summary plus the failure
window for the critic.

Record videos in simulation time, excluding model thinking time. Capture the
reset frame and each configured recording interval while executing. A frame
manifest maps `(camera_id, frame_index)` to simulation time, control step, active
primitive, and nearby events. Finalize writers in `finally`, including on worker
exceptions and timeouts, before constructing critic input.

The current shared agent client accepts labeled images, not native video input.
Retain full MP4s and hold the latest eleven synchronized camera sets in memory.
Send three images, newest first: the final capture, five captures before it, and
ten captures before it. Each image combines the three camera views side by side
with camera labels; include capture IDs, timestamps and primitive labels in the
request. Offsets count captured sets, including primitive-boundary captures.
Omit unavailable offsets for short recordings rather than duplicating images.
Initial views and execution frames stay in memory; do not save individual or
merged frame image files. Save selection metadata in `critic_input.json` and
camera-to-video indices in `frames.jsonl`. Omit image payloads and previews from
model event logs. This supplies recent visual evidence rather than uniform
coverage of the whole attempt. A native-video provider adapter can be added later.

For errors before simulation starts, provide one merged initial view and traceback with
`execution_video_available=false`. Do not fabricate execution footage. A recording
failure is an infrastructure issue and must be visible in the report.

## Orchestrator and acceptance

Proposed control flow (helper names describe interfaces to implement):

```python
def run_annotation(config):
    context = prepare_context(config)
    previous = None
    repair = None
    history = []

    for attempt in range(1, 6):
        candidate = code_agent.generate(context, previous, repair, history)
        # Saves raw output; converts invalid model output/code into a failed report.
        report = executor.validate_reset_execute(candidate, context, attempt)
        store_attempt(candidate, report)

        if report.status == "infrastructure_error":
            return finalize_run("infrastructure_error", history, report)
        if report.accepted:
            export_annotation(candidate, report)
            return finalize_run("success", history, report)
        if attempt == 5:
            return finalize_run("attempts_exhausted", history, report)

        repair = critic.diagnose(context, candidate, report, history)
        store_repair(attempt, repair)
        history.append(compact_attempt(candidate, report, repair))
        previous = candidate
```

Each reset uses the original scene configuration and seed, with no carried-over
book poses, open drawers, velocities, controller targets, or task evaluator state.
Do not reset to the failed action's checkpoint during full-attempt validation.
The code agent receives the failure evidence as history, but generates a program
that starts from the original initial state.

The host accepts an attempt only when all of the following hold:

1. The program completes, or the executor observes canonical task success at a
   terminal task boundary with no pending required program actions.
2. No latched assertion, motion, invalid-physics, or execution-budget failure
   occurred, and the episode did not terminate with failure or timeout.
3. The registered task evaluator reports success after its required settling
   interval. An explicit generated `assert task_success()` is useful but optional
   for acceptance because the host always checks the evaluator independently.
4. Required program, constraint, trace, and evidence artifacts were saved intact.

Do not keep stepping a Gym episode after termination. If success terminates an
episode before required retreat actions can execute, report that lifecycle
conflict and revise sequencing or the annotation adapter's explicitly defined
termination policy. Do not silently skip code and claim full program execution.

Maximum normal model workload is five code generations and four critic calls.
No critic call is needed after success or the final failed attempt. Malformed
code-agent output consumes an attempt and is available to the critic as a
generation error. Allow one bounded format-correction request for an invalid
critic schema; if it remains invalid, save the critic error and continue with an execution-report-based
repair plan. Critic transport failures use the same fallback after transport retries.
The next code generation diagnoses the recorded failure directly; acceptance remains
owned by the executor. The shared client permits three retries after the initial
request across transport, streaming, and JSON failures. These retries never advance simulation or
reset the five-attempt counter. Missing assets, simulator startup failures, and
unrecoverable service failures stop as infrastructure errors rather than asking
the code agent to repair task motion.

## Files and interfaces to implement

Group modules by responsibility. This is the planned source layout; create each
module when its implementation is added rather than adding empty placeholders.
Python package directories include `__init__.py` (omitted below for readability).

```text
codesign/target_annotation/
  plan.md
  runner.py                    # CLI, configuration, dependency construction
  loop.py                      # Five-attempt orchestration and stop conditions
  models.py                    # Shared typed contracts and run configuration
  context.py                   # Task documents, initial observations, API context
  agents/
    code.py                    # CodeAgent.generate(...)
    critic.py                  # CriticAgent.diagnose(...)
    prompts.py                 # Code and critic instructions
  execution/
    executor.py                # Validate/reset/execute and acceptance checks
    worker.py                  # Isolated program process and assertion instrumentation
    api.py                     # Worker-facing API proxies and RPC contracts
  primitives/
    move_to.py                 # Collision-planned floating-hand transfer
    run.py                     # Prescribed TCP path execution and tracking checks
    gripper.py                 # Open/close commands and completion checks
    predicates.py              # Grasp, articulation, containment, task predicates
    wait.py                    # Bounded simulation stepping for settling
  simulation/
    hand.py                    # HandSpec, URDF import, gripper/TCP configuration
    environment.py             # Existing task-class adapter, scene setup and reset
    mujoco/
      engine.py                # Scene artifact augmentation and runtime ownership
      runtime.py               # Free-root mocap control and measured TCP state
  recording/
    recorder.py                # Events, traces, boundary states, synchronized video
    evidence.py                # Critic log summaries and timestamped frame selection
    artifacts.py               # Attempt directories, atomic reports, annotation export
```

`models.py` owns the shared `TaskContext`, `ProgramCandidate`, `ExecutionReport`,
and `RepairPlan` contracts. Keep implementation-specific records local to their
own modules. `runner.py` creates dependencies and delegates to `loop.py`; the
loop takes injected code-agent, critic, executor, and artifact-store interfaces
so it can be exercised without model calls or physics.

`agents/` consumes context and evidence and returns validated records. It does
not step the simulator. `execution/` owns the attempt lifecycle and dispatches
proxy calls to `primitives/`. Primitives operate on the `simulation/` adapter and
emit events to a recorder. `recording/` persists those events and builds critic
inputs; it does not decide task success. Keep MuJoCo-specific imports within the
simulation backend wherever possible, and keep physics access out of agent code.

The simulation package implements the separate integration plan. Accepted
annotation consumption and candidate-arm scoring remain under `codesign/tools/`;
they use the exported constraint format rather than importing the annotation
agent loop. Runtime outputs follow the durable-output layout below and default to
`.log/target_annotations/workstation_assistant/<UTC-datetime>-<uuid>/` under the
repository root. `--output` overrides this run directory. Suite runs put each
task's artifacts in a task-ID subdirectory and incrementally save
`suite_result.json` at the run root, including on interruption.

Reuse `utils/agents/client.py` and `ImageObservation` for model transport and
images. Use separate role labels, `annotation_code` and `annotation_critic`, with
separately configurable models. Reuse camera capture and recording patterns from
`CameraVideoRecorder` and `evaluation/logger/recording.py`; add precise simulation
timestamps instead of assuming wall time or image count always matches physics.
Avoid coupling the new recorder to controller-specific statistics.

## Durable output

```text
run/
  config.json
  context.json
  attempts/
    001/
      candidate.json
      program.py
      events.jsonl
      frames.jsonl
      trace.npz
      boundary_states.json
      videos/
      report.json
      critic_input.json
      repair_plan.json
    002/ ...
  model_events.jsonl
  token_usage.json          # per-request input/output tokens and totals by role
  accepted/                 # created only on success
    program.py
    constraints.json
    manifest.json           # source attempt, hashes, and evidence references
  result.json
```

Write attempt outputs before starting the next generation; never overwrite an
earlier candidate. Terminal status is `success`, `attempts_exhausted`,
`infrastructure_error`, or `interrupted`. Critic errors are recorded per attempt
and do not terminate the repair loop. On restart, preserve the
attempt count, finalized artifacts, and initial-state identity. An interrupted
execution is not an accepted attempt; initial implementation may require a new
run rather than automatic resume. Persist model requests/responses and the exact
evidence selection so the diagnosis can be reviewed.

`constraints.json` contains calls that actually executed: target poses for
`move_to`, prescribed paths for `run`, tolerances, reference frames, gripper
commands, contact context, and boundary states. Keep `move_to`'s observed path as
trace evidence, not a strict constraint. Existing Stage 2 scoring remains unchanged.

## Implementation sequence and completion criteria

1. **Contracts and orchestration:** implement models, prompts, artifacts, and a
   runner against injected fake agent/executor interfaces. Check first-attempt
   success, success after repair, five failures, invalid code, critic failure, and
   infrastructure errors. Verify no sixth program execution is possible.
2. **Executor integration:** wire the floating-hand environment to the worker and
   primitives. Run a hand-authored program with assertions; verify reset restores
   the same state and errors finalize logs/videos.
3. **Visual evidence:** verify frame/event timestamps align, the failure window is
   retained within the frame budget, and the critic sees the actual executed code.
4. **Two-agent loop:** connect the shared client and run a task with a deliberately
   bad initial grasp. Verify the critic cites evidence and the next complete
   program incorporates a relevant repair. Success itself is not guaranteed.
5. **Export and replay:** replay an accepted program from reset and compare task
   outcome and primitive constraints. Record replay as separate verification
   evidence; it is not a sixth repair attempt or a claim of cross-scene robustness.
   Verify codesign loads the accepted annotation with its primitive types intact.

Proposed CLI configuration includes suite/task/layout/style/seed, hand profile,
code model, critic model, `max_attempts=5`, selected cameras, critic frame budget,
per-model timeout/token limits, per-attempt simulation/wall-time budgets, and
output directory. Initial scope is headless execution with optional viewer;
implement the reliable record/repair loop before adding dashboard controls.
