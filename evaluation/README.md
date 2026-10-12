# Remote evaluation

Both benchmarks use one runner and isolated simulator workers:

```sh
uv run python -m evaluation --eval-config evaluation/configs/cube_stack.yaml --model MODEL --joint-tools-only --no-viewer
uv run python -m evaluation --eval-config evaluation/configs/libero-pro.yaml --model MODEL --joint-tools-only --no-viewer
```

Direct execution via `python evaluation/runner.py` also works. See
[benchmark setup](../benchmark/README.md) for simulator installation and assets.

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
The [LIBERO-Pro example](configs/libero-pro.yaml) selects `libero_spatial/0`.
Task, seed, step budget, camera selection, physics settings, hardware, and
benchmark asset paths belong in this file. LIBERO-Pro automatically uses the
bundled `benchmark/libero-pro` submodule; no `repository` setting is needed.
Use `data_root` only for an external perturbation dataset. Relative environment paths resolve
beside the config file. Dictionary configs passed to `run(eval_config, args)`
resolve relative to the repository root.

## Runtime arguments

Controller, viewer, manipulation, worker process, and output settings are CLI
arguments, never part of `eval_config`. Run `python -m evaluation --help` for all
options.

- Models: `--model` (or `OPENAI_MODEL` / repository `.env`), `--actor-model`,
  `--reasoning-effort`, `--model-timeout`, `--actor-send-subgoal-start-images`.
- Worker: `--worker-python`, `--worker-timeout`, `--worker-adapter module:factory`.
  BYORobotSim defaults to the current interpreter; LIBERO-Pro defaults to
  `benchmark/.venv-libero-pro/bin/python`. Interpreter symlinks are preserved.
- Viewer: `--no-viewer`, `--host`, `--port`, `--exit-on-end`. The viewer is enabled
  by default and stays open after the episode unless `--exit-on-end` is given.
- Manipulation: automatic by default; `--joint-tools-only` bypasses the service,
  or `--manipulation-config FILE` uses an existing registered configuration.
  These modes are mutually exclusive. `--manipulation-url`, `--cache-dir`, and
  `--scene FILE` configure automatic preparation. Execution and feedback tuning
  are also parser flags (`--chunks`, `--joint-tolerance`, etc.).
- Output: `--log-dir DIR` saves the environment config, runtime arguments,
  report, events, and images. CLI paths resolve from the working directory.

The benchmark-specific CLIs and `solve_task.py` were removed. Use this runner
for every benchmark. The previous codesign evaluator remains under
`codesign/evaluation`. Shared serialization lives in `protocol.py` and is used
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
