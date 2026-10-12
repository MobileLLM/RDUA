# MobilizeAnything

Codex baseline for designing modular robots, mounting configurations, and
task-specific controllers against byorobotsim task suites.

Always use uv for running python in this repo

```sh
uv sync
uv run python -m codesign.evaluation --list-suites
uv run python -m codesign.evaluation --describe-suite --suite robosuite --layout layout01 --style style01
uv run python -m codesign.evaluation --suite robosuite --layout layout01 --style style01 --candidate codesign/baseline/candidates/robosuite/layout01__style01/0001
```

BYORobotSim is the `benchmark/byorobotsim` submodule. Run
`git submodule update --init benchmark/byorobotsim`, then `uv sync`.

Run a single task with the standard VLM controller:

```sh
uv run python -m evaluation --eval-config evaluation/configs/cube_stack.yaml --model MODEL
```

Both benchmarks use the shared remote worker protocol. For LIBERO-Pro, use
`--eval-config evaluation/configs/libero-pro.yaml`. See [benchmark setup and the shared robot API](benchmark/README.md) for
installation, perturbation data, and run commands.

`--model` can be omitted when `OPENAI_MODEL` is set in the environment or `.env`.
Reasoning defaults to `--reasoning-effort low`; use `default` for a model without
reasoning controls. The controller executes planned motions directly instead of
routinely checking IK first. Reports include wall time and model/tool call counts.
The runner uses the task's own instruction, existing cameras, and standard planner/
actor prompts, without task-specific guidance or simulator modifications. By default,
it prepares the resolved robot in `./.cache`, registers it with the manipulation
service, creates a fresh static collision scene/session, and enables perception,
grasp, IK, trajectory, and joint tools. Repeated runs reuse robot exports and
service preparation; runtime scene IDs and settings are not stored in the cache.
Mesh collisions are exported as convex hulls to match MuJoCo; visual meshes are
preserved. Automatic execution uses full chunks up to 1024 steps, a 0.8 rad/s
joint-rate limit, bounded joint tracking correction, and measured tool settling
within 3mm and 0.03 radians before reporting completion.

Prepare the Gloria assets and start the service as described in
[manipulation tools](docs/manipulation_tools.md) and
[the service documentation](docs/manipulation_server.md). Automatic preparation
supports one modular robot with a `gloria_m` or `piper_hand` gripper. Piper uses
its installed URDF world frame and sweep-volume config; Gloria uses its generated
registration bundle. The service must be restarted after updating gripper support.
Use `--cache-dir PATH`
to change the cache root and `--manipulation-url URL`
to change the default service at `http://127.0.0.1:18765`.

Use `--joint-tools-only` to run without the manipulation service. For an already
registered robot and scene, `--manipulation-config /path/to/config.json` bypasses
automatic setup; the config must match the selected simulation. These two modes
are mutually exclusive.

Tasks without packaged hardware require `robot` and `mount` paths in the
YAML environment config, alongside `task_suite`, `task`, `layout`, and `style`.
Use `cameras` to select views and `steps` to limit simulation steps in that file.
Controller and viewer options stay on the CLI: `--no-viewer` for headless use,
`--exit-on-end` to close the viewer when done, and `--log-dir PATH` to save events,
snapshots, and the report. See [evaluation configuration](evaluation/README.md).

The 3D viewer displays registered collision obstacles with transparency. Use its
`Obstacles` and `Obstacle labels` toggles to inspect the planner's geometry.

Automatic collision scenes include authored fixed bodies and fixed fixture links;
moving objects and articulated moving links are excluded. Unsupported geometry or
a scene exceeding the service's obstacle capacity fails setup explicitly. Camera
calibration is refreshed for the selected views, but depth is available only when
the task's existing camera configuration provides it.

Previous task-specific examples now live in `examples/experiments`. Their prompts
and tuning are retained for experiments only; see [the cube-stack experiment
quickstart](docs/cube_stack_vlm.md).

Ask Codex to run the design loop; [codesign/baseline/AGENTS.md](codesign/baseline/AGENTS.md) asks for
the task suite, workspace layout, workspace style, and design mode if missing. See the [public contract](codesign/baseline/.agents/README.md)
for controller, filesystem, and evaluation details. Task-level designs have
hardware per task; workspace-level designs share hardware across tasks.

Schemas, available modules, suite membership, and cost/effort metrics come from
the pinned byorobotsim dependency. Fetch public reference data directly from the
installed library using [byorobotsim.md](codesign/baseline/.agents/byorobotsim.md).

The local baseline is instruction-governed, not a security sandbox. It evaluates
whole suites, replaces the candidate's `eval/` with the latest results, and reports
stage-specific failures. No candidate design is included by default.

Task-specific artifacts live in `tasks/<task_id>/`. Evaluation reports live
directly in `eval/<task_id>/`, alongside `eval/summary.json` and `eval/feedback.md`.

All camera RGB observations are rendered and saved as MP4 videos under
`eval/<task_id>/seed_<seed>/videos/`, at the simulation control frame rate.

Evaluation runs up to **10 tasks concurrently** by default, using a separate
subprocess for each episode. Seeds within a task run sequentially; reports retain
suite task order and configured seed order. Use `--workers 1` for serial execution
or `--workers N` to adjust concurrency (Python API: `evaluate(..., workers=N)`).
Each episode's timeout starts when its subprocess launches, excluding queue time.
Concurrency is capped by the number of tasks; CPU/GPU contention can reduce the
speedup or require a larger `--episode-timeout-sec`.

Simulation is headless and does not wait for wall-clock time, but still renders
controller-visible camera observations every control step. Defaults of 0.05 s
control timestep and 0.00005 s physics timestep require 1,000 physics substeps per
control step. Headless execution therefore does not guarantee faster-than-real-time
performance. Video encoding reuses observation frames without rendering again.

Episode reports include `timings_sec` (stage wall times, including diagnostic I/O),
`simulated_time_sec`, and `wall_time_sec`; suite reports also include total wall
time. `simulation_step` includes physics and observation rendering; `video_encode`
and `video_finalize` measure encoder submission/backpressure and finalization.
A short 30-step, GPU/EGL point-reach profile measured about 1.28 s in physics/control,
0.40 s in camera capture including renderer initialization, and 0.12 s in video
encoding/finalization. Setup was a further substantial cost. These are diagnostic
measurements with profiling overhead, not a benchmark for all candidate scenes.

## Candidate browser

Start the local results viewer:

```sh
uv run python -m codesign.candidate_viewer
```

Open <http://127.0.0.1:8000>. Select a candidate folder, task suite, layout/style,
and candidate. The left panel shows every camera for the selected task and seed,
with individual video controls and Play all / Pause all / Restart all buttons.
The right panel shows suite metrics, per-task results, design.md, evaluation feedback, and
full summary JSON. Failed episodes show their errors even when no video exists.
Use **Refresh results** to pick up new evaluations.

Add multiple named candidate folders in `CANDIDATE_ROOTS` in
[`codesign/candidate_viewer/__main__.py`](codesign/candidate_viewer/__main__.py), then restart the
server. Each folder should contain `<suite>/<layout>__<style>/<candidate>/`.
The viewer uses Python's standard library and requires no frontend build.
Use `--port 8080` to change the port, or `--host 0.0.0.0` to access it from
another machine. This is a local viewer without authentication.

## Manipulation tools

See the [usage and API guide](docs/manipulation_tools.md) for setup commands,
callable Python interfaces, and the planned HTTP API contract.

[`manipulation_tools`](manipulation_tools/README.md) is a separate Python package
for manipulation backend setup, grasp assets, and gripper preparation. It combines
GraspGenX's learned grasp generation with cuRobo's GPU kinematics and inverse
kinematics in an isolated Python 3.12 environment. The simulation project uses
Python 3.13; keep the manipulation GPU dependencies in their own environment.
The base package has no runtime dependencies and can be installed separately as
a lightweight client namespace, but client requests and HTTP service endpoints
are not implemented yet.

The implemented tools initialize and check storage, apply protected backend
patches, fetch pinned checkpoints and standard gripper descriptions, validate
native grasp inference and IK, and prepare/register Gloria M. Gloria's embodiment
is versioned in [`assets/grippers/gloria_m`](manipulation_tools/assets/grippers/gloria_m/README.md),
including its mount adapter, manifest, raw URDF, and meshes. Manipulation setup
uses bundled gripper assets; the simulator dependency is the BYORobotSim submodule. Generated geometry, checkpoints, caches, and
validation reports live in ignored `manipulation_tools/data/`.

Install from the repository root with uv, Git LFS, a C/C++ build toolchain, and
an NVIDIA driver compatible with CUDA 12.4:

```bash
git submodule update --init --recursive
uv run --no-project python manipulation_tools/scripts/apply_backend_patches.py
uv sync --project manipulation_tools --extra server --extra gpu --locked
uv run --project manipulation_tools --extra server --extra gpu --locked manipulation-setup \
    --config manipulation_tools/configs/local.yaml --init-data
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/fetch_backend_assets.py \
    --config manipulation_tools/configs/local.yaml
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/prepare_gloria_m.py \
    --config manipulation_tools/configs/local.yaml
```

The `server` extra installs configuration support; `gpu` installs the editable
backends and PyTorch 2.6.0/torchvision 0.21.0 from the CUDA 12.4 index. Always keep
`--extra gpu` on subsequent GPU commands so uv retains those dependencies.
Paths resolve relative to `manipulation_tools/configs/local.yaml`, and the
checkpoint/gripper downloads require several GB. Setup checks prerequisite paths
and writable storage; successful setup alone does not establish backend readiness.

`manipulation_tools/ext/curobo` and `manipulation_tools/ext/GraspGenX` are pinned submodules. Our preserved GraspGenX
patch adds `cmake` to its Docker image, restricts Python to `>=3.10,<3.13`, disables
the TensorRT extra, and retains its `.python-version` of `3.10` (the manipulation
project itself selects 3.12). The patch script verifies revisions and file hashes,
is safe to rerun, and rejects incompatible edits. cuRobo is unpatched. Additional
package installation settings pin CUDA dependencies and provide SharedArray's
`setuptools>=45,<78` build dependency. Gloria uses native GraspGenX registration
without a backend patch; its local manifest only changes the adapter mesh path.
Exact revisions, patch checksums, and asset pins are in
[`backends.json`](manipulation_tools/backends.json).

Run the package checks with:

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked python -m unittest \
    discover -s manipulation_tools/tests
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_backends.py \
    --config manipulation_tools/configs/local.yaml \
    --output manipulation_tools/data/backend-validation.json
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_gloria_m.py \
    --config manipulation_tools/configs/local.yaml --render
```

Choose an available GPU with `CUDA_VISIBLE_DEVICES`. The backend checks cover
released grasp inference and Franka IK/FK; Gloria checks cover geometry, frames,
native inference, and a prescribed simulated pinch/lift. These checks do not
establish learned grasp quality or full controller integration. See the
[package README](manipulation_tools/README.md) for client-only installation,
environment variables, patch/update procedures, and detailed commands, and the
[validation record](manipulation_tools/VALIDATION.md) for measured results.
