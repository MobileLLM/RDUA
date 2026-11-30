# Robot co-design experiments

One experiment runs one Codex design session for one benchmark suite and one layout/style pair. The agent designs hardware, chooses mounts and reset poses, and writes a controller for every task in the suite. All tasks share the same hardware and mount configuration. The host tests candidates during design and scores the final submission on separate seeds.

## Choose an experiment

Three independent settings define what the agent can design, see, and use:

| Setting | Default | Guide |
| --- | --- | --- |
| `--robot-kind` | `modular` | [Hardware policy](hardware_policy.md): modular assemblies, fixed Franka, adaptive Franka supports, or UR5. |
| `--input-type` | `ground_truth` | [Input type](input_type.md): benchmark scene data and privileged state, or calibrated RGB-D and proprioception. |
| `--controller-api` | `motion` | [Controller type](controller_type.md): supplied motion/planner APIs, or a bare `BaseController` interface. |

All four robot kinds support both input types and both controller settings. RGB-D requires a sensor controller even with `--controller-api motion`; it does not receive the scene geometry needed by the standard planner.

Read [sandbox architecture](sandbox.md) for the session lifecycle and service boundaries, [the simulator API](simulator.md) for candidate trials, and [final scoring](final-scoring.md) for submission checks and report fields.

## Overall flow

1. **Resolve the assignment.** Validate the suite, compatible layout/style, required `eef_tool`, installed assets, seeds, and budgets. The suite selects its workspace and all of its tasks; there is no per-task CLI filter.
2. **Prepare the sandbox.** Export the selected inputs, controller SDK, hardware schemas, and deployment skill. Create `/work/AGENTS.md` and the editable `/work/design/` directory. Check filesystem, import, and network isolation. RGB-D previews are captured before the design clock starts.
3. **Start one design session.** Start host simulator and inference services, then launch Codex with the requested model and reasoning effort. The agent reads the assignment and edits the candidate within its wall-time budget.
4. **Test and revise.** The agent sends hardware/mount YAML through `Simulator.reset(task_id)`, runs its controller locally, and sends actions with `Simulator.step()`. Each accepted reset consumes the shared trial budget, including invalid candidates. Recheck tasks after changing shared hardware or mounts.
5. **Close design and freeze the submission.** Stop the session and its child processes, close the service sockets, and remove temporary credential state. Copy the expected YAML and per-task controller files into `result/`, make the copies read-only, and record SHA-256 hashes. Scratch files are excluded.
6. **Score and report.** Run every task on every scoring seed in fresh environments with isolated offline controller workers. Record videos, measurements, token accounting, and reports. Scoring has a separate lifecycle and does not consume design trials or the design wall-time budget.

The submission consists of `mount.yaml`, hardware YAML selected by the [hardware policy](hardware_policy.md), and `controllers/<task_id>.py` for every task. Each controller must be standalone and work from context and observations.

## Run an experiment

Use Linux, Python 3.13, and `uv`, and run commands from the supplement root. Complete the [repository setup](../README.md#setup), including embodiment assets, Bubblewrap, EGL, and a standalone Linux Codex executable. Configure [host authentication and provider selection](session.md) before starting.

```sh
uv sync --locked
MUJOCO_GL=egl uv run --locked python -m codesign \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL --robot-kind franka
```

Replace `YOUR_MODEL` with a model supported by your configured provider. This uses ground-truth inputs and the motion/planner SDK. For sensor inputs and a base-only SDK with explicit budgets:

```sh
MUJOCO_GL=egl uv run --locked python -m codesign \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL --reasoning-effort high \
  --robot-kind adaptive-franka --input-type rgbd --controller-api base \
  --trial-seeds 0 1 2 --score-seeds 100 101 102 \
  --max-trials 100 --wall-seconds 3600 --episode-seconds 30 \
  --controller-timeout 30 --score-workers 4 --video-fps 10 \
  --output .log/codesign/sensor-example
```

The explicit output directory must not already exist. For a short integration run, use `--episode-seconds 0.06 --max-trials 2 --wall-seconds 180`; this exercises the pipeline with a three-step horizon. To score a known candidate without a model call, use the [manual evaluator example](final-scoring.md#score-a-local-candidate).

## Complete command-line reference

There are no positional arguments. Supply each option at most once; abbreviated option names are rejected. Options with several values take space-separated values. The parser and configuration validation live in [`cli/__init__.py`](../codesign/cli/__init__.py) and [`config.py`](../codesign/config.py).

| Argument | Default | Description and allowed values |
| --- | --- | --- |
| `-h`, `--help` | — | Print help and exit without running an experiment. |
| `--suite ID` | **Required** | Installed suite identifier matching `suiteNN-(easy\|medium\|hard)-N`, e.g. `suite01-easy-1`. The final number is positive. Must resolve to a valid `benchmark/byorobotsim/envs/task/<ID>/suite.json`. |
| `--layout ID` | **Required** | Layout ID in the suite's workspace `layouts/` directory, e.g. `layout01`. Must match the workspace type and be supported by the selected style. Without `--output`, must use `layout` followed by digits. |
| `--style ID` | **Required** | Style ID in the suite's workspace `styles/` directory, e.g. `style01`. Must support the selected layout and workspace type. Without `--output`, must use `style` followed by digits. |
| `--model ID` | **Required** | Nonempty model identifier without whitespace, supported by the inherited provider. There is no built-in model allowlist. |
| `--robot-kind KIND` | `modular` | `modular`, `franka`, `adaptive-franka`, or `ur5`. Selects the validated hardware policy and deployment instructions. See [hardware policy](hardware_policy.md). |
| `--input-type TYPE` | `ground_truth` | `ground_truth` or `rgbd`. Controls exported scene inputs, observations, planning geometry, and trial feedback. See [input type](input_type.md). |
| `--controller-api API` | `motion` | `motion` or `base`. Selects the exported controller SDK and final worker contract. See [controller type](controller_type.md). |
| `--output PATH` | Automatic | Fresh run directory outside `benchmark/`. Relative paths resolve from the current directory; `~` is expanded. Default: `.log/codesign/{suite}/{LxxSxx}/{timestamp}/`, using Asia/Shanghai time. |
| `--reasoning-effort LEVEL` | `high` | `minimal`, `low`, `medium`, `high`, or `xhigh`. Passed to the design model; the provider/model must support the choice. |
| `--auth-file PATH` | Host credentials | Credential-file override; expands `~` and resolves relative paths from the current directory. Provider selection still comes from host Codex `config.toml`. See [authentication](session.md#configure-credentials). |
| `--token-prices INPUT CACHED_INPUT OUTPUT` | Bundled reference rates | Exactly three finite, nonnegative numbers in USD per million tokens, in uncached-input, cached-input, output order. Overrides cost-estimate rates; does not change inference behavior or impose a spend limit. Unknown models may have no bundled estimate. |
| `--trial-seeds SEED [SEED ...]` | `0` | Nonempty list of unique nonnegative integers. Seeds cycle across accepted trial resets over all tasks and connections. Must be disjoint from scoring seeds. |
| `--score-seeds SEED [SEED ...]` | `100` | Nonempty list of unique nonnegative integers. Score every task on every supplied seed. Must be disjoint from trial seeds. |
| `--max-trials N` | Easy: `100`; medium: `200`; hard: `500` | Positive integer limiting accepted trial resets across the entire design session, including invalid candidates. Final scoring is outside this budget. |
| `--episode-seconds SECONDS` | Easy: `30`; medium: `60`; hard: `90` | Finite positive multiple of `0.02`, no greater than the suite difficulty's default. Simulated horizon for both trials and scoring; minimum `0.02`. |
| `--wall-seconds N` | `3600` | Positive integer: wall-time budget for the design session. Input preparation and final scoring are outside this clock. |
| `--controller-timeout N` | `30` | Positive integer: wall seconds per final controller request, including communication. The first request also includes controller import and initialization. Does not limit the whole scoring batch. |
| `--score-workers N` | `16` | Positive integer: maximum concurrent final task/seed episodes. Each owns an environment, worker, renderer, and encoder; reduce for limited memory. |
| `--video-fps FPS` | `25` | `1`, `2`, `5`, `10`, `25`, or `50`. Video samples per simulated second. Physics/control remain at 50 Hz. |

Difficulty defaults come from the suite ID. Suite, layout, and style choices depend on installed benchmark files rather than a fixed CLI enumeration. Read the suite's `suite.json` for its `workspace`, then inspect that workspace's `layouts/` and `styles/`. The runner validates their compatibility before design.

To inspect the current parser:

```sh
uv run --locked python -m codesign --help
```

## Follow the run and inspect results

The stderr dashboard shows design time, trial resets, active episodes, and scoring progress. Redirecting stderr produces plain milestone lines and a 30-second heartbeat. Trial successes refer to intermediate candidates; assess the submitted candidate using the final report.

| Path within the run | Contents |
| --- | --- |
| `config.json` | Resolved settings, seeds, budgets, and paths, including a credential override path if supplied. |
| `sandbox/public/` | Read-only exported inputs, SDK, and deployment skill; mounted at `/opt/codesign`. |
| `sandbox/work/` | Assignment instructions and editable `design/`; mounted at `/work` during design. |
| `sandbox/private/` | Session logs, trial records, and evaluator worker diagnostics; see [sandbox diagnostics](sandbox.md#diagnostics-and-cleanup). |
| `result/` | Frozen hardware/mount YAML and controllers, `demo/<task>_s<seed>.mp4`, `results.log`, and `report.json`. |

See [final scoring](final-scoring.md) for valid scores, partial measurements, video checks, costs, and concurrency. Exit status **0** means scoring and video validation completed, including measured task failures; **1** indicates a setup, session, submission, scoring, or cleanup error; **2** indicates invalid arguments; **130** indicates interruption. Failures before artifact creation are reported on stderr.

## Implementation map

| Source | Responsibility |
| --- | --- |
| [`run.py`](../codesign/run.py) | Prepare and supervise design, revoke services, and invoke final scoring. |
| [`task_suite.py`](../codesign/task_suite.py), [`inputs/`](../codesign/inputs/) | Validate assignment selection, export inputs/SDK, and construct environments. |
| [`sandbox/`](../codesign/sandbox/), [`agent/`](../codesign/agent/) | Isolate processes, prepare authentication, and launch one Codex session. |
| [`services/`](../codesign/services/), [`protocol/`](../codesign/protocol/) | Validate hardware and serve simulator/inference connections. |
| [`evaluation/`](../codesign/evaluation/) | Freeze submissions and run offline scoring, videos, and reports. |
| [Deployment skills and templates](../codesign/.skills/) | Generate the assignment's hardware, input, and controller instructions. |
