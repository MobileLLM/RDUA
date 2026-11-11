# VLM-guided evolutionary robot codesign

Status: implementation plan, 2026-11-07. No implementation or live model runs
are included in this change. This plan lives beside the future code at the
user's explicit request; subsequent usage documentation belongs in
`docs/vlm_es/`.

## Goal and experiment boundary

Implement `uv run python -m codesign.vlm_es` in the main MobilizeAnything
repository. One invocation designs shared modular robot hardware and mounts,
plus task-specific controllers, for every task in one byorobotsim suite at one
layout/style combination. Use MuJoCo and the existing benchmark evaluation
contract. The first implementation targets modular robot schema 6.0 and mount
schema 1.0; imported Franka hardware can be added separately.

Keep the VLMgineer algorithm: parallel VLM proposals, several hardware designs
per proposal, several controller variants per hardware design, simulation-based
selection, and VLM-authored mutation/crossover. Model weights remain fixed.
The VLM chooses and performs mutations and crossovers from a supplied parent
pool. There is no numerical ES gradient estimator or learned proposal model.

All implementation belongs in the main repository. Treat
`codesign/vlm_es/.tmp/vlmgineer/` as reference material, never as a runtime
dependency. Use the installed editable `byorobotsim` dependency; this work
requires no benchmark source changes or submodule commits. Preserve unrelated
work already present in the checkout.

## Algorithm correspondence

| VLMgineer | Robot codesign implementation |
| --- | --- |
| Task/environment descriptions and screenshot | Suite/task YAML, layout/style, geometry, schemas, physics/tool specifications, authored task previews |
| Tool URDF | Complete modular robot YAML files and one shared mount YAML |
| Several action sets for each tool | Several complete controller bundles for each hardware design |
| Tool/action-set rollout | One hardware/controller-bundle evaluation across all suite tasks and search seeds |
| Highest-reward action set per tool | Highest-fitness controller bundle per hardware design |
| Top distinct tool IDs above threshold | Top distinct hardware designs above the configured fitness threshold |
| Previous tool descriptions and URDFs | Previous hardware descriptions, robot YAML, and mount YAML |
| VLM mutation/crossover and new actions | VLM mutation/crossover of robots/mounts and newly generated controller bundles |
| Best metrics across generations | Best complete candidate snapshot and its measured results across generations |

Preserve these details of the reference algorithm explicitly:

- Parents come from the latest generation. The best-ever candidate is saved for
  final delivery, but is not automatically reinserted into the next parent pool.
- Evolution prompts contain selected hardware and descriptions. They omit
  scores, successful controllers, failure diagnostics, and rollout videos, as
  the reference `get_previous_designs()` does. Richer feedback is a separate
  future experiment, not an implicit change to this baseline.
- Each offspring includes fresh controllers adapted to its hardware. Mutation
  and crossover are prompt instructions; lineage records the model's declared
  operation and parent IDs without claiming a mechanically verified edit.
- An empty eligible parent pool triggers fresh initial sampling for the next
  scheduled generation, matching VLMgineer's empty-list fallback. Log this as
  a restart and do not silently relax thresholds.
- Early stopping checks the best-ever search fitness. `n_evolution` means
  additional rounds after generation zero.

Reference code: [task runner](.tmp/vlmgineer/src/vlmgineer/runners/task_runner.py),
[sampling manager](.tmp/vlmgineer/src/vlmgineer/samplers/sampling_manager.py),
[prompts](.tmp/vlmgineer/src/vlmgineer/prompts/prompt_composer.py), and
[selection](.tmp/vlmgineer/src/vlmgineer/evaluator/evaluation_manager.py).

## Candidate and response contracts

One VLM request returns a JSON object containing scene/task analysis and exactly
`n_designs_per_request` strategies. Each strategy contains:

```text
strategy_name, strategy_description, hardware_description
operation: initial | mutation | crossover
parent_ids: [] | [parent] | [parent_a, parent_b]
robots: {robot_1.yaml: YAML text, ..., robot_n.yaml: YAML text}
mount_yaml: YAML text
controller_variants: [
    {description, controllers: {task_id: standalone Python source, ...}}, ...
]
```

Require exactly `n_controller_variants` bundles and every selected task in each
bundle. Variant j is a complete suite controller bundle; it is evaluated as a
unit. Do not enumerate the Cartesian product of per-task controllers or choose
different variants on different evaluation seeds.

The host assigns stable generation/request/design/variant IDs. The model only
refers to supplied parent IDs. Keep request IDs attached to responses even when
earlier concurrent requests fail; never reindex successful responses against a
different request's settings.

Validate JSON structure, counts, string/file limits, unique identifiers, task
coverage, operation/parent consistency, and finite numbers. Materialize only
host-selected filenames. Parse YAML and validate robot/mount schemas before
simulation. Reuse `codesign.coding.services.hardware.HardwarePolicy` for the
existing modular resource limits, required tool profile, and mount references;
environment construction remains responsible for full assembly/physics checks.
Use canonical parsed YAML to fingerprint hardware plus mount. Deduplicate
identical hardware for parent selection, with the best complete variant as its
representative. This adds exact-duplicate handling to the reference's ID check;
it does not claim geometric equivalence detection.

Robot topology, arm cube counts, joint profiles/axes, attachment faces, mounting
twists, initial joint poses, and robot mounts may evolve within benchmark rules.
The suite's `eef_tool`, tool geometry/physics, workspace, scenario, and evaluator
are fixed. Do not transfer VLMgineer's arbitrary box tools or artificially light
tool masses into this benchmark.

## Controllers and simulation

Each task source defines one concrete `MotionController` subclass, the matching
`TASK_ID`, and `planning_backend = "mujoco"`. Construct an independent
`MujocoPlanner(context)`, inherit `control(obs)`, and implement a lazy `program()`
with the existing motion commands. Commands use metres, seconds, radians, and
the SDK's wxyz quaternion convention. Controllers may use supplied observations
and public planning geometry; they do not receive evaluator objects or live
environment handles. Require standalone files without imports of reference
task controllers, benchmark task implementations, or scratch files.

Construct environments from the suite's registered `TASK_TYPES`, selected robot
files/mount, layout/style, and seed. Use `absolute_joint` actions, privileged
observations as in the existing codesign experiment, a 0.02-second control
interval, and a configurable horizon up to 60 simulated seconds. Create fresh
environment/controller state for every task/seed pair.

Use `benchmark.byorobotsim.evaluation.runner.run_episode` as the episode loop.
Reuse the existing portable `controller_context`, `Sandbox`, and
`IsolatedController` interfaces through small adapters. Prepare the minimal
controller SDK and worker protocol files, following the existing coding
exporter. The current `prepare_inputs()` and `score_episode()` functions also
own coding-session directories/configuration; do not call them with fabricated
`RunConfig` objects or inherit a coding-agent session merely to evaluate an ES
candidate. Any needed extraction of reusable helpers must preserve the coding
workflow and be a separate, focused change.

VLM requests run in the host orchestrator. Generated Python runs in the existing
credential-free controller namespace, with read-only candidate files and
bounded observation/action exchange. Simulation workers receive no model
credentials. Use a bounded process pool with spawn semantics for native MuJoCo
jobs and separate process/resource cleanup; do not share mutable simulation
state or use threads for native episode execution. Bound controller requests
and whole episodes, and terminate descendants on timeout/interruption.

The new `agents/` package uses `utils.agents.client.OpenAIAgentClient` and its
image/JSON transport. Use the repository's existing OpenAI-compatible endpoint
and API-key configuration. This does not inherit the separate coding agent's
Codex login/configuration. Give each request its own client/settings; record
sanitized request metadata, responses, usage, and failures. Temperature
randomization is optional and provider-dependent; expose it only through a
supported adapter, with explicit rejection when unsupported. Initial diversity
also comes from independent requests and the diversity prompt. The required
tool profile replaces VLMgineer's random gripper/no-gripper choice.

## Fitness, parents, and final selection

For hardware h and complete controller bundle v, define:

```text
R(h, v, task, seed) = run_episode(...)["reward"]
F(h, v) = mean over suite tasks(mean over search seeds(R(h, v, task, seed)))
representative(h) = argmax_v F(h, v)
parents = top_k eligible hardware representatives from this generation
```

Use cumulative benchmark episode reward, without invented normalization,
cost/effort penalties, or a learned VLM score. Give every task and search seed
equal weight. Document the task reward definitions in the run manifest: their
scales are task-dependent. Door tasks currently give sparse success rewards;
this baseline therefore has ties when every attempt fails. Changing to shaped
progress fitness would be an explicit algorithm variant.

Record success rate, per-task metrics, `module_cost`, `effort_efficiency`, peak
joint effort, and simulated time alongside fitness. In this benchmark
`effort_efficiency` measures average total absolute effort; do not assume that
larger means better. These diagnostics do not change parent ranking. Break
fitness ties by stable host candidate ID, not undocumented secondary objectives.

Require a complete matrix of valid task/seed results for a variant to be
selection-eligible. Normal task failure and horizon truncation retain measured
rewards. Invalid hardware, controller exceptions, setup errors, and timeouts
remain explicit failed records and make the variant ineligible; missing
measurements remain null. Partial matrices must never obtain a favorable mean
by omitting failed or unattempted rows.

`save_fitness_threshold` defaults to unset, so valid zero-reward candidates can
be parents on sparse tasks; users may set it to reproduce threshold filtering.
`stop_fitness_threshold` also defaults to unset because reward bounds vary by
suite. If every variant is ineligible, allow another fresh generation within
the remaining budget. If no eligible candidate is found by the end, report
`no_valid_candidate` and produce no claimed winning design.

Maintain an immutable best-ever hardware/controller snapshot selected using
search fitness only. Once evolution ends, freeze this candidate and evaluate
every suite task on disjoint final seeds. Final results never affect parent
selection or trigger more design changes. Reuse submission freezing/hash checks;
record actual final rollouts as MP4s using authored cameras. Optional top-k
search replays are diagnostics, excluded from selection and counted separately.

## Generation loop and resource accounting

```python
parents = []
best = None
for generation in range(n_evolution + 1):
    prompt = initial_prompt(context) if not parents else evolution_prompt(context, parents)
    responses = sample_requests(prompt, stable_request_ids(generation))
    candidates = validate_and_materialize(responses)
    results = evaluate_all(candidates, tasks, search_seeds)
    eligible = aggregate_complete_variants(results)
    best = save_best_snapshot(best, eligible)
    parents = select_hardware_representatives(eligible, top_k, save_fitness_threshold)
    checkpoint_generation(generation, results, parents, best)
    if stop_threshold_reached(best) or search_budget_exhausted():
        break
freeze_and_score(best, tasks, score_seeds)
```

With A requests, D designs/request, V variants/design, T tasks, S search seeds,
and E evolution rounds, the requested search episode count is
`(E + 1) * A * D * V * T * S`. Final scoring adds `T * len(score_seeds)`.
API retries and diagnostic replays have separate counters. For example,
A=2, D=2, V=2, T=2, S=1, E=1 requests 32 search episodes, plus 6 final
episodes with three final seeds. This avoids accidentally budgeting only one
task per candidate.

Validate the planned episode count against `max_search_episodes` before model
calls. Reserve whole task/seed matrices before scheduling a variant. A global
search deadline may interrupt a matrix; persist it as incomplete and exclude it
from selection. Final scoring has its own bounded budget. Transport retries
use the shared client's finite retry policy; malformed strategy repair/retry
has a separate explicit bound. Never use VLMgineer's unbounded restart loops.

## Proposed package and reuse boundaries

```text
codesign/vlm_es/
  plan.md
  __init__.py
  __main__.py          # Lightweight CLI entrypoint
  config.py           # Validated settings, selection, output and budgets
  run.py              # Generation loop and finalization
  candidates.py       # Response schemas, validation, IDs, hashes, snapshots
  benchmark.py        # Suite inputs/images, worker SDK, environment/context adapter
  agents/
    __init__.py
    client.py         # Domain proposal interface over shared VLM transport
    prompts.py        # Initial/evolution instructions and hardware-only parent payload
  sampling.py         # Bounded concurrent requests with stable settings/IDs
  evaluation.py       # Process scheduling, isolated controllers, episode results
  selection.py        # Fitness, representatives, thresholds, champion
  artifacts.py        # Atomic manifests/reports, model usage, final videos
```

Reuse `jsonschema`, PyYAML, the shared VLM transport, existing byorobotsim
controllers/planner, and the coding sandbox/protocol/freezing helpers where
their current APIs fit. Avoid adding Gemini, PyBullet, or another simulation
framework. Domain schemas/prompts and ES scheduling remain in this package.
Future user documentation and examples go under `docs/vlm_es/`; focused
main-repository checks belong under `tests/` if automated tests are added.

## Proposed invocation and artifacts

```bash
uv run python -m codesign.vlm_es \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_VISION_MODEL \
  --n-agents 2 --n-designs-per-request 2 --n-controller-variants 2 \
  --save-top-k 2 --n-evolution 1 \
  --search-seeds 0 --score-seeds 100 101 102 \
  --model-workers 2 --rollout-workers 2 \
  --max-search-episodes 32
```

Also expose episode/search/final wall limits, controller timeout, finite request
timeout/retries, output-token budget, host random seed, optional supported model
sampling settings, optional save/stop fitness thresholds, and `--output`.
Require disjoint, unique, nonnegative search/final seed lists and valid counts.
The model and suite/layout/style are explicit. `--help` must avoid heavy imports
and model calls. Host seeding makes scheduling/tie handling reproducible;
external model generations are not guaranteed deterministic.

Default output:
`.log/codesign/vlm_es/{suite}/{LxxSxx}/{timestamp}/`, using Asia/Shanghai time
with microseconds and UTC offset. Require a fresh output directory.

```text
manifest.json                 # Configuration, algorithm version, repo revisions/dirty state,
                              # input hashes, task list, seed sets, planned budgets
inputs/                       # Exact allowed task/layout/style/schema/physics snapshots and images
generations/g000/
  requests/                   # Stable request settings, responses, usage and validation failures
  designs/d000/               # Robot/mount files and controller variant directories
  episodes/                   # One result/diagnostic record per variant/task/seed
  selection.json              # Fitness, representatives, selected parents and restart reason
best/                         # Best-ever complete search candidate and provenance
result/
  robot_1.yaml ... mount.yaml
  controllers/<task_id>.py
  demo/<task_id>_s<seed>.mp4
  report.json
  results.log
```

Write result records atomically as jobs complete. Keep all rejected candidates
and errors; distinguish unsuccessful tasks from execution errors. Record actual
model usage, with unavailable usage as null, never estimated totals presented
as measured. Persist the exact hardware-only parent payload used by each
generation. Restarts retain new generation/request IDs. Resuming interrupted
runs is deferred; existing outputs are never overwritten.

## Implementation order and acceptance checks

1. **Settings and benchmark adapter.** Implement the lightweight CLI, suite/task
   resolution, input/schema/preview snapshots, budget validation, and output
   manifest. Verify a real door suite resolves open/close tasks, required
   `parallel_gripper`, and the requested layout/style without model calls.
   Fail clearly for missing matching previews instead of substituting another
   layout/style. Record preview provenance; confirm live final renders separately.
2. **Candidate contract and proposal prompts.** Implement response validation,
   safe materialization, hardware policy, IDs/fingerprints, and initial/evolution
   prompts. Check valid modular examples, incomplete task bundles, invalid
   mounts/tools, bad parent IDs, malformed/truncated JSON, and size limits.
   Confirm the evolution payload has no reward, controller source, or video.
3. **Real isolated evaluation.** Evaluate a known candidate with the official
   runner, fresh independent planners, correct action order, and whole task/seed
   matrices. Verify successful protocol execution separately from task success.
   Check controller errors, deadline cleanup, and finite/null result handling.
   Use existing authored controllers only as explicit development fixtures, not
   as initial search candidates or model inputs.
4. **Population sampling and selection.** Add finite concurrent model requests
   and process scheduling. Use a deterministic fake proposal client and
   synthetic measured-result fixtures to verify count expansion, response/ID
   alignment after failures, best-variant selection, unique-hardware parents,
   deterministic ties, threshold filtering, and empty-parent restarts.
5. **Evolution and champion delivery.** Verify generation zero plus E offspring
   rounds, hardware-only mutation/crossover prompts, latest-generation parent
   selection, and best-ever artifact retention when a later generation regresses.
   Check early stopping, incomplete matrices, and budget exhaustion.
6. **Final scoring and end-to-end validation.** Freeze the search champion,
   score disjoint final seeds, verify hashes and decodable real videos, and
   check that final feedback cannot re-enter evolution. Run a small real model
   experiment using the invocation above, report measured results and costs,
   and write usage/algorithm documentation under `docs/vlm_es/`. A valid
   zero-success run proves plumbing, not robot task performance.

Use `uv run python ...` for Python checks. During implementation, choose focused
checks for changed behavior and reuse existing relevant checks; no benchmark
submodule tests or fixtures need to be added. Live VLM/physics validation is
part of implementing the pipeline, not part of writing this plan. Implement
the phases in order, keeping commits atomic if commits are requested.
