# Single-case coding experiments

Run from the MobilizeAnything repository root with dependencies installed using
`uv sync`. Linux, Bubblewrap and working user namespaces are required. The host
Codex installation must use a supported provider and reusable credentials; see
[authentication and session supervision](session.md).

```bash
uv run python -m codesign.coding --help
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind franka
```

Use a model available through the host provider. Omit `--robot-kind` for modular
hardware, or select `--robot-kind adaptive-franka` for
[Franka with optional adaptive base placement](adaptive_franka.md).
Each invocation selects one suite and one compatible layout/style,
starts exactly one independent design session, and automatically freezes and
scores the submitted files when that session ends. All tasks share hardware and
mount configuration; each task has its own controller. The suite's `eef_tool`
metadata determines the required installed tool.

An omitted `--output` selects a fresh repository-local directory under
`.log/codesign/coding/{suite}/{LxxSxx}/{timestamp}`. Timestamps use Asia/Shanghai
time, microseconds and `+0800`. An explicit output must also be fresh. Repeat the
command to start another independent experiment.

To run the opt-in base-controller experiment, add `--controller-api base`:

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL --controller-api base
```

This mode exports only `BaseController` to submitted task controllers. They
produce bounded actions directly and implement trajectory generation, planning,
feedback, gripper sequencing and task logic themselves. The default `motion`
interface and existing experiments are unchanged.

## Live progress

The same command displays a Rich dashboard on stderr, with a phase indicator,
progress bars, an agent activity panel, recent trials and a live activity log.
The layout adapts to the terminal width and height; narrow terminals combine
agent activity with progress. Bars show design wall time, consumed trial resets,
the active episode's simulated time, and completed final task/seed evaluations.
Episode details include the task, seed, completed steps, cumulative reward and
setup/running/terminal state. The trial counter includes invalid candidates,
just like the actual reset budget.
Finished and successful trial counts describe observed trials across all candidate
versions; they do not certify the latest submitted design.

Agent activity shows the latest operation and time since its last event. The
timestamped log includes agent messages, command starts/completions, exit codes,
short command-output excerpts, file changes and trial outcomes. Cyan marks phases
and trial starts; magenta marks agent messages; blue marks tools; green marks
success; yellow marks unsuccessful or incomplete outcomes; red marks errors.
`NO_COLOR` disables colors while retaining the dashboard layout.

The activity log shows recent entries that fit the terminal. Full captured agent
events remain in `sandbox/private/codex.jsonl`; this view does not display private
model internals. If several simulator clients are active, the episode bar shows
the newest active trial and the counters report the number of active trials.

When stderr is redirected, or `TERM=dumb`, output uses plain milestone lines and a
status heartbeat every 30 seconds. For example, preserve the progress transcript:

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol 2>coding-progress.log
```

Progress rendering runs separately from simulator requests and event capture.
Closing the output pipe does not stop the experiment or discard its private logs.
The CLI owns display lifecycle in `cli/progress.py`; `cli/events.py` defines the
lightweight callback contract. Python callers can use
`run(config, on_progress=callback)` to receive events without starting a UI.

## Inputs and budgets

`--input-type ground_truth|rgbd` selects the agent's scene information. The default
`ground_truth` preserves DSL inputs and scene planning metadata. `rgbd` exports
calibrated per-task RGB-D captures and restricts trials and final controllers to
camera observations and robot proprioception; see [RGB-D experiments](rgbd.md).

Trial seeds default to `0`; final seeds default to `100 101 102`. The lists must
be unique, nonnegative and disjoint. `--max-trials` limits accepted resets across
all tasks, including invalid candidates. Its default depends on suite difficulty:
100 for easy, 200 for medium, and 500 for hard. An explicit `--max-trials` overrides
this default. The host cycles trial seeds.

`--wall-seconds` limits the design session only, defaulting to 3600 seconds.
Simulated episodes default to 30 seconds for easy suites, 60 for medium suites,
and 90 for hard suites, in both trials and final scoring. `--episode-seconds`
can shorten this horizon and must be a positive multiple of 0.02 no greater than
the selected difficulty's limit. `--controller-timeout` limits each
offline control request, including the first import and initialization, and
defaults to 30 wall seconds. Final scoring runs after the design budget expires.

Each final task/seed video shows all workspace cameras side by side, in layout
order. Final videos default to 25 fps. Use `--video-fps 10` to spend less time rendering,
or `--video-fps 50` to record every control step. Supported rates are 1, 2, 5, 10,
25 and 50 fps. Physics and controller execution always run at 50 Hz. Episode
reports include `timing_seconds` to identify rendering, controller or simulation
bottlenecks; see [final scoring](final-scoring.md#evaluation-performance).

Final scoring defaults to 16 concurrent workers and 25 fps. Use
`--score-workers N` to change the maximum number of independent task/seed
episodes evaluated concurrently. Each worker owns its simulation, renderer,
controller and encoder resources.

For a short integration run, use:

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind franka \
  --episode-seconds 0.06 --score-seeds 100 --max-trials 2 --wall-seconds 180
```

This horizon exercises the pipeline but cannot establish a useful door solution.
Generated controller validity and task success depend on the agent.

## Execution and isolation

`run.py` constructs `TaskSuite(config, sandbox)`, which validates the selected
assignment and exports its public files immediately. The same object supplies
metadata, native environments, planning context and metric filtering to the trial
service and final evaluator. There is no separate suite preparation call.

Skill sources live in `codesign/coding/.skills/<skill-name>/SKILL.md`.
Preparation copies the selected `deploy-modular`, `deploy-franka`, or
`deploy-adaptive-franka` skill into
`sandbox/public/.agents/skills/`; the agent reads it at
`/opt/codesign/.agents/skills/<skill-name>/SKILL.md` inside the sandbox.

The launcher verifies isolation, inherits host authentication, and starts the
simulator service, inference gateway and design session. After the design
namespace and both endpoints close, one `Evaluator(config, suite).finalize(session)`
call freezes the submission, evaluates each task/seed with fresh environments and
offline workers, checks artifact integrity, and writes the final report. Reports
are saved after each episode and on interruption; original launcher failures are
preserved if finalization also fails.

| Component | Responsibility |
| --- | --- |
| `cli/`, `config.py`, `__main__.py` | Single-run interface, validation, Rich dashboard and progress events |
| `task_suite.py`, `inputs/` | Validated private assignment, mode-specific input export, environments, controller context and observation filtering |
| `sandbox/` | Bubblewrap mounts, clean environment and owned process cleanup |
| `protocol/` | Bounded finite JSON, measurement serialization, socket client and temporary planner assets |
| `services/` | Host trial simulation, hardware policy and inference gateway |
| `agent/` | Private authentication, isolated entry script and supervised Codex session |
| `evaluation/` | `Evaluator`: submission snapshots, offline episodes, videos, integrity checks and reports; isolated controller IPC and worker |

Only hardware/mount YAML crosses the simulator boundary. Submitted Python is
imported in the worker namespace. Workers receive the public controller SDK,
portable planner geometry, observations and a read-only final directory; they
receive no credentials, inference endpoint, trial socket, evaluators or host
repository. Their environment seeds Python, NumPy and hash randomization before
controller import. Each task file must contain one concrete `MotionController`,
inherit its `control`, declare `planning_backend = "mujoco"`, and construct an
independent `MujocoPlanner`. Configure its joint names and tool frame explicitly.

Scoring directly uses `benchmark.byorobotsim.evaluation.runner.run_episode`,
avoiding the main repository's unrelated `evaluation` package. Fresh task/seed
environments retain its reward accumulation, termination and controller-error
behavior. Evaluator information stays on the host; completed trial results are
also visible to the design agent through the [Simulator API](simulator.md).

## Deliverables and exit status

Each run has two directories and a configuration snapshot at the top level:

```text
config.json              all resolved run settings
sandbox/                 public inputs, working design, private logs
result/
  robot.yaml             Franka; modular designs use robot_1.yaml through robot_n.yaml
  mount.yaml
  controllers/<task>.py
  demo/<task>_s<seed>.mp4
  results.log
  report.json
```

`config.json` is written when the output directory is created, before sandbox
setup and execution. It records every `RunConfig` field, including resolved
defaults, suite/layout/style, model and reasoning effort, robot kind, seeds,
budgets, evaluation/video settings, token price overrides and absolute paths.
Paths are JSON strings and seed lists and price tuples are JSON arrays. The
optional `auth_file` records only its path; credentials and environment values
are excluded. The snapshot remains available if later setup or execution fails.

Credentials exist in `sandbox/agent-state/` only during execution; sandbox teardown
deletes that directory before final scoring.

Share `result/`. Snapshots contain independent read-only file copies and SHA256
hashes; changing `sandbox/work/design/` afterward does not change the submission.
The report retains one row for every task/seed even for invalid submissions,
setup failures, controller errors and interruptions. Unavailable values are
`null`. Fixed-Franka rows omit module cost; mobile-Franka rows price only support
modules. Real videos include the reset frame,
sampled control steps and final state; the first and last frames are decoded after the
writer closes. Video errors are explicit and physical scoring continues when
recording fails.

`report.json` also records `trial_count`: the number of accepted design reset
requests across all tasks, including setup failures and unfinished trials.
Final scoring episodes are excluded. The count is recovered from
`sandbox/private/trials/<number>/request.json` and appears as `Trial resets` in
`results.log` and **Design trials** (or **Deployment trials**) in the catalogue.

- Exit **0**: valid submission; all final episodes completed and videos decoded.
  A measured unsuccessful task still counts as a completed evaluation. A design
  wall timeout can exit 0 if its retained submission scores completely.
- Exit **1**: setup, submission, agent, controller, recording, integrity or cleanup
  error. Reports retain available measurements and explain missing results.
- Exit **2**: invalid CLI arguments, with no experiment started.
- Exit **130**: interrupted execution. Processes and endpoints close; available
  rows and diagnostics remain. Scoring is not automatically started after an
  interrupted design session.

Token totals come only from completed-turn Codex events. Missing fields remain
null; interrupted, truncated or damaged capture has no full-session totals.
Observed completed-turn counts remain available separately. Offline scoring
makes no model calls. See [final scoring and manual checks](final-scoring.md)
for exact model-free commands and failure behavior.

`token_cost` in `report.json` and the `Token cost:` line in `results.log` give
estimated USD costs. The calculation is
`((input_tokens - cached_input_tokens) * input_rate + cached_input_tokens * cached_rate + output_tokens * output_rate) / 1_000_000`.
Reasoning tokens are already included in output tokens and are not charged again.
`cost_usd` contains the uncached input (`input_tokens`), cached input, output and
`total` costs. `observed_completed_turns_cost_usd` retains partial estimates when
capture is incomplete; full-session costs stay null. Missing or inconsistent
input, cached-input or output counts also leave costs null.

The built-in reference rates cover `gpt-6-astra`, `gpt-6.1-sol`,
`gpt-6.1-terra` and `gpt-6-luna`, using standard-speed, short-context
[OpenAI API prices](https://developers.openai.com/api/docs/pricing) captured on
2026-11-07. These are estimates, not invoices: provider prices, service tiers,
long context and cache-write fees can differ. Prices can change; Sol's published
promotional pricing runs through 2026-11-30. The report records the rates and
their source. Unknown model names have no automatic estimate.

Override all three rates with `--token-prices INPUT CACHED_INPUT OUTPUT`, in USD
per million tokens, for a different provider, tier or model. For example,
`--token-prices 2 0.1 10` uses $2 for uncached input, $0.10 for cached input and
$10 for output. The override only affects reporting. Offline scoring adds no
inference cost.

The legacy implementation in `benchmark/byorobotsim/tools/codesign/` is retained.
The implementation checklist and agent validation records are in
[`codesign/coding/plan.md`](../../codesign/coding/plan.md); user manual validation
is tracked separately from implementation completion.
