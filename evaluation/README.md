# Remote evaluation

All benchmarks use one runner and isolated simulator workers. The examples use
`OPENAI_MODEL` from the environment or repository `.env` file, automatic
manipulation, and the live viewer (enabled by default on port 8080). Configure
model credentials and start the [manipulation service](../docs/manipulation_server.md)
before running them:

```sh
uv run python -m evaluation --eval-config evaluation/configs/cube_stack.yaml
uv run python -m evaluation --eval-config evaluation/configs/robosuite/lift.yaml
uv run python -m evaluation --eval-config evaluation/configs/libero-pro.yaml
```

Direct execution via `python evaluation/runner.py` also works. See
[benchmark setup](../benchmark/README.md) for simulator installation and assets.

## Directory layout

The root contains the `eval_*.py` suite entrypoints, `runner.py`, this README,
and Python package files (`__init__.py` and `__main__.py`, which enables
`python -m evaluation`). Supporting code is grouped by purpose:

- `configs/`: environment YAML files, robot/mount assets, and `loader.py` for
  loading and normalizing environment configs.
- `bridge/`: the remote environment client and shared worker wire protocol.
- `workers/`: simulator adapters, the worker server, and robosuite task metadata.
- `logger/`: recording, configuration snapshots, and the history viewer.
- `tools/`: setup validation utilities. Run mount checks with
  `uv run python -m evaluation.tools.validate_mounts`.

## Environment config

`eval_config` is a flat YAML mapping containing only the benchmark and environment
initialization options. For example:

```yaml
benchmark: byorobotsim
task_suite: robosuite
task: cube_stack
seed: 0
steps: 1000
cameras:
    - table_overview
```

The [BYORobotSim example](configs/cube_stack.yaml) selects cube stacking;
[put_stapler.yaml](configs/put_stapler.yaml) and
[throw_bottle.yaml](configs/throw_bottle.yaml) select workstation tasks using
`workstation_robot/robot.yaml` and `workstation_robot/mount.yaml`, with layout01
and style01. They use all available workspace and robot cameras by default.
The [LIBERO-Pro example](configs/libero-pro.yaml) selects `libero_goal_task/2`
with task logic perturbations. The [position example](configs/libero-pro-position.yaml)
selects `libero_goal_swap/2` with object positions swapped. Run
`python3 benchmark/setup_libero_pro_data.py` from the repository root to install
their assets into `.cache/data/libero-pro-data` before evaluation.
Task, seed, step budget, camera selection, physics settings, hardware, and
benchmark asset paths belong in this file. LIBERO-Pro automatically uses the
bundled `benchmark/libero-pro` submodule; no `repository` setting is needed.
Use `data_root` to select the downloaded perturbation dataset. Relative environment paths resolve
beside the config file. Dictionary configs passed to `run(eval_config, args)`
resolve relative to the repository root.

## Runtime arguments

Evaluate the robosuite single-arm suite with a selected robot:

```sh
uv run python evaluation/eval_robosuite.py --robot iiwa --num-workers 2
```

The default suite is `Lift Stack NutAssembly PickPlace Door`. Use `--tasks Lift
Stack` and `--seeds 0 1 2` to select episodes. `--eval-config` defaults to
`configs/robosuite/lift.yaml`; `--robot` overrides its `robot` field, which accepts
`panda`, `ur5` (upstream UR5e), or `iiwa`. For a single episode, set `robot` and
`task` in YAML and use `python -m evaluation --eval-config ...`. Robosuite robot
names remain names when loading YAML; BYORobotSim robot files still resolve as
paths. All supported robosuite arms use PandaGripper for automatic manipulation.
Its worker defaults to `benchmark/.venv-robosuite/bin/python`.

The suite preserves the base environment options, forwards runner flags, and
saves per-task reports plus `results.json` and `scores.txt` under
`--log-dir/robosuite-batch/`. Execution failures count in the success denominator
and cause a nonzero exit. See [setup and validation](../benchmark/README.md#install-and-run-robosuite).

Sweep all 60 LIBERO-Pro combinations (10 task indices, object/goal/spatial,
and task/swap perturbations) with:

```sh
uv run python -m evaluation.eval_libero_pro --num-workers 8
```

The batch evaluator accepts the runner's other arguments. `--eval-config` is
optional and defaults to `evaluation/configs/libero-pro.yaml`; it supplies
environment settings such as data root, seed, steps, cameras, and initial state.
Use `--suites goal object` to evaluate those two families, `--variants task` or
`--variants swap` for one perturbation, and `--tasks 0 1 4` for selected indices.
Defaults still cover all 60 combinations. Repeated selectors are deduplicated;
percentages use only the selected evaluations (unselected groups have no samples).
The sweep replaces `task_suite` and `task`. Explicit BDDL or initial-state file
overrides are rejected. Eight evaluations run concurrently by default;
`--num_workers` also works. A tqdm bar tracks completed evaluations, successes,
and errors. With viewers enabled, each evaluation uses a distinct port starting
at `--port` (8080 by default).

The final table reports success percentages for each suite's Pos (`swap`) and
Task (`task`) variants, plus Overall Pos, Task, and All. Each suite/variant has
10 evaluations, using one configured initial state per task. Failed runs count
as unsuccessful, and the batch exits with a nonzero status if any run fails to
execute. Batch artifacts live under `--log-dir/libero-pro-batch/`: `results.json`,
`scores.txt`, and per-evaluation `output.log` plus normal runner logs.

Controller, viewer, manipulation, worker process, and output settings are CLI
arguments, never part of `eval_config`. Run `python -m evaluation --help` for all
options.

- Models: `--model` (or `OPENAI_MODEL` / repository `.env`), `--actor-model`,
  `--reasoning-effort`, `--model-timeout`, `--actor-send-subgoal-start-images`.
- Worker: `--worker-python`, `--worker-timeout`, `--worker-adapter module:factory`.
  BYORobotSim defaults to the current interpreter; LIBERO-Pro defaults to
  `benchmark/.venv-libero-pro/bin/python`. Interpreter symlinks are preserved.
- Episode budget: `--wall-time-limit SECONDS` defaults to 300 seconds, including
  model and tool calls. Setup and cleanup are excluded. Expiration saves the
  report and recording with `reason: wall_time_limit` and `success: false`.
  Enforcement requires a POSIX main thread; suite scripts run episodes in separate processes.
- Viewer: `--no-viewer`, `--host`, `--port`. The viewer is enabled
  by default and closes automatically when the episode ends.
- Manipulation: automatic by default; `--joint-tools-only` bypasses the service,
  or `--manipulation-config FILE` uses an existing registered configuration.
  These modes are mutually exclusive. `--manipulation-url`, `--cache-dir`, and
  `--scene FILE` configure automatic preparation. Execution and feedback tuning
  are also parser flags (`--chunks`, `--joint-tolerance`, etc.).
- Output: every run writes to `.log/benchmark/task_suite/task/timestamp-uuid/`.
  `--log-dir DIR` overrides the log **root**, retaining the nested run layout.
  CLI paths resolve from the working directory; the default `.log` is at the repository root.

For short debugging iterations, add `--max-consecutive-motion-failures 3`.
The controller stops after three failed `move_to` calls without a successful
motion query between them, including across perception calls or replanning.
It saves the normal report, events and recording so the failure can be fixed
before starting another run. The limit is disabled by default.

Single episodes use this runner for every benchmark; suite scripts dispatch it
for each selected episode. The previous codesign evaluator remains under
`codesign/evaluation`. Shared serialization lives in `bridge/protocol.py` and is used
by both the remote environment client and worker server.

## Wire protocol version 2

Transport is a local socket pair to a worker using the configured interpreter.
This provides process and dependency isolation on one host; it does not launch
jobs on another machine. Robot/scene asset paths use the shared filesystem and
stay valid until the remote environment closes. Workers run from the repository
root. Their stdout/stderr are available for simulator diagnostics.

Each message is a four-byte unsigned big-endian length followed by UTF-8 JSON:
`{"version": 2, "payload": ...}`. The maximum encoded size is 128 MiB.
Numeric arrays encode as `{ "__ndarray__": "base64 bytes", "dtype": "<f4",
"shape": [2, 3] }`. Shape, byte length, and numeric dtype are checked; object
arrays, pickle, and non-finite JSON numbers are rejected.

Requests have monotonically increasing integer `id`, `operation`, and arguments.
Responses echo `id` and contain either `status: "ok", result: {...}` or
`status: "error", error: {type, message, traceback}`. Operations are:

| Operation | Arguments | Result |
| --- | --- | --- |
| `initialize` | `options`, `asset_directory` | `context`, `observation`, `info`, `robot_description`, `obstacles` |
| `step` | `action` | `observation`, `reward`, `terminated`, `truncated`, `info` |
| `close` | none | empty object |

Initialize exactly once. Step only after initialization and before an episode
ends. Errors end the session. EOF closes the simulator too. The client bounds
requests and reaps, terminates, or kills the child during shutdown, then removes
its temporary assets. Use a new worker for each episode/reset.

Context includes task instruction, suite/task IDs, camera IDs, joint ordering,
control timestep, step budget, per-robot action bounds/dtype/IDs and physical
joint target ranges, plus benchmark provenance. Observations contain joint
positions/velocities, `camera_rgb`, metric `camera_depth`, optical camera
calibration (X right, Y down, Z forward), and robot base/tool proprioception.
Poses use metres and `quaternion_wxyz`. Hidden object state never enters the
controller. Info exposes task success/failure. Actions are dictionaries of
normalized absolute joint targets and logical gripper values (-1 open, +1 close).

## Add a benchmark

Implement a factory in `evaluation/workers/` accepting `(options, asset_directory)`.
It returns an adapter exposing `context`, `initial`, `initial_info`, `description`
(a portable RobotDescription dictionary, or None), `obstacles`, `step(action)`
(the result dictionary above), and idempotent `close()`. Constructors must clean
up partially initialized simulators if they raise. Import simulator packages
inside the adapter, never in the runner. Validate benchmark options there.

Select it using `--worker-adapter package.module:Factory` and `--worker-python`;
no runner changes are needed. `workers/server.py` handles the entire RPC lifecycle.
The supplied `workers/byorobotsim.py` and `workers/libero_pro.py` are examples.

### Viewer feedback statistics

The Feedback & outcome panel summarizes episode-wide timing, tool outcomes, model
request latency and reported token usage. These totals survive timeline eviction
and are also saved under `statistics` in `report.json` when logging is enabled.

- Episode runner wall time starts at `run_episode` and includes controller/model
  work, simulation, observations and final controller cleanup. Environment startup
  and robot preparation before the episode are excluded.
- Simulated time is completed environment steps × control timestep.
- Simulation execution wall time measures `env.step`, including remote transport
  and any rendering performed by the environment. Wall seconds per simulated
  second divides this time by simulated time; the real-time factor is its inverse.
  These are end-to-end environment timings, not isolated physics timings.
- Tool duration includes simulation steps while the tool is active and overlaps
  simulation execution time. Success means the tool succeeded, not the task.
- Model counts include failed requests but do not count internal SDK retries as
  separate calls. Cached and reasoning tokens are subsets of input/output usage.

Timing updates after completed simulation steps and at episode end. Ratios are
unavailable until sufficient steps/time have been measured. Tool totals include
interrupted and running calls; durations and step totals cover finished calls.

## Recorded evaluations

Logging and the history service live in `evaluation/logger/`. Logs are gitignored.
Each run directory contains:

- `conversation.jsonl`: every model request (instructions, exact text/image inputs)
  and returned response or error, in order, with role and request IDs.
- `events.jsonl`: controller activity, tool arguments/results, feedback, state,
  and environment outcomes; `previews/` retains request/tool images.
- `videos/camera-NNN.mp4`: browser-playable H.264 video for every observed camera.
  `recording.json` maps filenames to camera IDs and records capture errors.
  `frames.jsonl` maps observation steps to video times. Duplicate step notifications
  are omitted. Playback uses the control timestep and excludes model thinking time.
- `report.json`: outcome, timing, model usage, tool statistics, and recording errors.
  Errors and interruptions finalize available evidence and record the failure.
- `config.json`: environment settings, controller/runtime arguments, prompts,
  contents of supplied robot/mount/manipulation/scene files, and resolved worker config.
  BYORobotSim includes actual robot geometry, mounts, initial pose, workspace selection,
  and task settings even when task defaults selected the robot. LIBERO-Pro includes
  resolved options, BDDL, initial state, and simulator XML.
- `eval_config.yaml` and `run_args.json`: convenient copies of original normalized inputs.

Start the local history viewer independently of the simulator or model service:

```bash
uv run python -m evaluation.logger --port 8081
# Optional alternative log root:
uv run python -m evaluation.logger --log-dir /path/to/logs --port 8081
```

Open `http://127.0.0.1:8081`, select benchmark → task suite → task → run ID, and inspect the conversation, camera videos,
feedback, statistics, and full config. Conversation step buttons seek all cameras to
that observation. Cameras appear in a two-column grid (one column on small screens).
Videos have normal playback/seek controls, and raw artifacts can
be downloaded. Refresh runs to see newly completed evaluations. Videos finalize when
the run ends, before the live viewer's optional wait. There is no 3D reconstruction
in history mode. Use `python -m evaluation.logger` to start the history viewer.

The same server provides batch viewers at `/libero-pro` and `/byorobotsim`.
Select a batch run ID first to see statistics for that run. LIBERO-Pro reports
success rates by task suite (including the task/swap variant), then filters
rollouts by task suite → task → seed. BYORobotSim reports success rates for each
task suite and robot, then filters by task suite → robot → layout → style → task
→ seed. Both reuse the conversation, video playback, configuration and downloads
from the individual episode viewer. Batch jobs also offer their worker output
and evaluation YAML, including jobs that failed before recording an episode.
Execution errors count as unsuccessful; pending jobs are shown separately and
excluded from success rates. Refresh runs to update batch statistics and retain
the selected rollout. Batch folders are discovered under the selected log root's
`libero-pro-batch/` and `byorobotsim-batch/` directories.

Configuration snapshots preserve settings and robot/mount descriptions, but do not
bundle external mesh files, simulator installations, or remote manipulation services.
