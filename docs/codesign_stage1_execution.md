# Stage 1 floating-hand annotation

Run the registered workstation suite with the installed Piper hand:

```bash
MUJOCO_GL=egl uv run python -m codesign.target_annotation.runner \
  --task all --layout layout01 --style style01 --seed 0 --replay
```

The runner reads `OPENAI_MODEL`, `OPENAI_API_KEY`, and `OPENAI_BASE_URL` from the
normal environment/`.env`. Override the code and critic models with `--model`
and `--critic-model`. `--task` (alias `--tasks`) accepts one or more registered
task IDs. Omit it or use `--task all` to run the full suite. For a subset:

```bash
uv run python -m codesign.target_annotation.runner \
  --task turn_off_lamp open_top_drawer put_red_cube_from_shelf1_to_desk --replay
```

Tasks execute sequentially in the specified order; duplicate IDs run once.
You can also repeat the option, such as `--task turn_off_lamp --task open_top_drawer`.
Unknown IDs and combinations of `all` with individual IDs are rejected before
creating output files.

`--program path.py` executes a supplied `main(api)` without calling a model.

By default, each invocation creates a unique directory under the repository root:

```text
.log/target_annotations/workstation_assistant/<UTC-datetime>-<uuid>/
```

The timestamp uses `YYYYMMDDTHHMMSS.ffffffZ`, followed by a UUID, matching the
evaluation log naming convention. `workstation_assistant` is the currently
supported annotation suite. The chosen absolute path is printed at startup.
Override it with `--output path/to/new-run`; relative overrides are resolved
against the current working directory. Existing task output directories are
rejected, and previous attempts are never overwritten. Layout, style and seed
are recorded in each task's `config.json` rather than added to the folder name.

With `--task all` or multiple selected tasks, each task has its own `<task_id>/` subdirectory, containing
`result.json`, attempts, images and accepted annotations. For a single task,
those artifacts live directly in the run directory. In both cases,
`suite_result.json` lives at the run root and is saved at startup, when each task
starts and when it ends, including on interruption. Its task statuses include
`pending` and `running` alongside terminal results, so an interrupted suite
retains the outcomes of completed tasks and identifies tasks not yet started.

The suite contains 12 registered manipulation tasks. The separate `hold_pose`
demo has no success predicate and is not a benchmark task. A successful
`layout01/style01/seed=0` run says nothing about other styles, seeds or layouts.

The standalone hand retains its free root and is supported by a compliant mocap
weld (`solref="0.004 1"`, `solimp="0.95 0.99 0.001"`, torque scale 1).
The controller limits target translation to 0.25 m/s and rotation to 1.5 rad/s.
Both `move_to` and `run` advance path targets at 0.20 m/s and 1.0 rad/s by
default. Set `--linear-speed` (m/s) and `--angular-speed` (rad/s) to choose
lower rates or rates up to those mocap limits. For example:

```bash
MUJOCO_GL=egl uv run python -m codesign.target_annotation.runner \
  --task all --linear-speed 0.20 --angular-speed 1.0 --replay
```

The previous follower used 4 mm / 0.035 rad increments with at least one 50 ms
control interval per increment, limiting target progress to approximately
0.08 m/s / 0.7 rad/s. Use `--linear-speed 0.08 --angular-speed 0.7` to restore
those rates. Segment rounding, dense input waypoints and additional settling
steps can reduce actual speed; these settings are target advance rates, not
guaranteed measured TCP velocities. Faster contact motions need task replay
verification. Collision-planning resolution and the physics timestep are
unchanged. Each simulated second still requires 20,000 physics substeps, plus
observation and recording work, so wall-clock speed also depends on simulation
and rendering throughput. Configured path rates are saved in `config.json` and
`context.json`, separately from the mocap speed limits.

Dynamic objects and fixture joints are never repositioned by a task program.
The original task evaluator runs after each control interval. The annotation
adapter terminates early on failure, but allows release and retreat after first
success; the unchanged evaluator must still report success when the program ends.

Programs execute in a Bubblewrap filesystem/network namespace. The process sees
Python's standard library, its worker script and a temporary filesystem; it has
no simulator handle or host workspace. Synchronous JSON RPC exposes motion,
gripper commands, settling and read-only predicates. Assertions are instrumented
before compilation, and host-side failures remain latched even if caught by
program code. The existing controller calculation tool is unchanged.

Each run permits at most five complete generated programs and four critiques.
Every attempt starts from an identical reset state, checked by a hash of native
positions, velocities and mocap state. For each critique, the host merges the
three synchronized camera views side by side, with camera labels, and sends
three images: the last capture, five captures before it, and ten captures before
it, newest first. Offsets count captured camera sets, including extra captures
at primitive boundaries. At the normal 0.25 s recording interval these cover
roughly the last 2.5 simulated seconds; timestamps give the actual spacing.
Short recordings omit unavailable offsets without duplicating images. When
execution never produced a capture, the critic receives one merged initial view.

The latest eleven camera sets stay in memory until critique. Initial images,
individual execution frames, and merged critic images are not written as image
files. Model event logs omit image payloads and previews. `critic_input.json`
records selected capture IDs, camera IDs, timestamps, steps and offsets without
image pixels. `frames.jsonl` maps each camera frame to its MP4 and frame index.
MP4s, frame manifests, events, TCP
traces, boundary states, programs, reports and repairs remain in the run folder.
Only successful attempts create `accepted/`. `--replay` executes the accepted
program separately and records `replay_verified` in `result.json`.

Poses use metres and WXYZ quaternions. `move_to` records its endpoint constraint
and retains its planned/executed path as evidence. `run` records every prescribed
waypoint. Entity-relative poses resolve once at primitive entry. The initial
implementation explicitly exposes privileged measured entity and region poses;
these are labeled separately from camera observations. This is not an evaluation
of camera-only localization.

Floating-hand demonstrations do not establish a real arm's wrench capability.
Stage 2 scoring and task-level score aggregation remain separate work.
