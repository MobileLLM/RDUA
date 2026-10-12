# Evaluation API and feedback

Run from the repository root, using the installed, locked dependency:

```sh
uv run python -m codesign.evaluation --list-suites
uv run python -m codesign.evaluation --describe-suite --suite robosuite --layout layout01 --style style01
uv run python -m codesign.evaluation --suite robosuite --layout layout01 --style style01 --candidate codesign/baseline/candidates/robosuite/layout01__style01/0001
```

`--suite` accepts only names from byorobotsim's registry. The full upstream list
of tasks is always evaluated. `candidate.yaml` specifies the mode; `--mode` can
supply it for a legacy candidate without metadata. Without either, hardware
location is inferred only when unambiguous. A contradictory mode or mixed layout
is an error. The printed path is `<candidate>/eval/summary.json`. Each invocation replaces
the entire previous `eval/` directory. Task reports live directly under
`eval/<task_id>/`, with episode logs in `seed_<seed>/`; no input copies are made.
Keep candidate artifacts unchanged during evaluation and run at most one
evaluation per candidate at a time.

For design loops, ask for any missing suite, layout, style, and mode choices.
Pass `--layout` and `--style` explicitly for both suite description and evaluation;
they must match the candidate path. CLI defaults do not replace user choices.

Defaults: MuJoCo/headless, `layout01`, `style01`, seeds `0 1 2`, 600 control steps,
0.05 seconds/control step, 0.00005 seconds/physics step, 180 wall seconds/episode,
and privileged task observations enabled. Options are `--layout`, `--style`,
`--seeds`, `--max-steps`, `--episode-timeout-sec`, `--control-timestep`,
`--physics-timestep`, and `--no-privileged-obs`. Fix these settings for all compared
candidates. The registry supplies task membership; these are harness run settings,
not alternate suite definitions. `roboground` samples reachable targets based on
the submitted robot, so treat that suite as a smoke test, not a fair morphology
benchmark. Target sampling receives the episode seed explicitly.

Python API (for harness integrations):

```python
from codesign.evaluation.runner import evaluate

report_path = evaluate(
    'robosuite',
    'codesign/baseline/candidates/robosuite/layout01__style01/0001',
    layout='layout01',
    style='style01',
)
```

## Metrics

Success is read from the simulator's `info['success']`, never inferred from reward
or termination. Each task success rate includes every scheduled seed; validation
errors, crashes, timeouts, and missing files count as unsuccessful episodes.
Suite success rate is the unweighted mean of all task success rates.

`module_cost` comes directly from byorobotsim. It uses the installed
`sim/gym/module_cost.json`: cost per arm module (not per cube), gripper, and
motorized joint rated-torque category; passive joints contribute no joint cost.
Multiple robot instances are all included. Suite module cost is the mean per-task
cost. `total_design_module_cost` also reports the sum across distinct designs:
per task for task-level, or per workspace for workspace-level. Unavailable costs
are null, never zero or silently excluded.

`effort_efficiency` is the upstream metric unchanged: mean absolute physical joint
effort over control timesteps and joints. **Lower is less effort.** It is not an
energy measurement or success-weighted score. The task value is the mean across
episodes, and the suite value is the mean across tasks. Any incomplete episode
makes the task and suite aggregate null. Compare effort only alongside success
and run lengths; failure or early termination can produce deceptively low effort.

Episode traces additionally report `estimated_work_j`, calculated by summing
`abs(joint_effort * joint_velocity) * elapsed_simulation_time` at control intervals.
This is a sampled mechanical-work estimate, not electrical energy or the official
effort metric. It misses intra-interval variation and excludes static holding loss.

## Errors and detailed feedback

Every episode records its current stage, status, seed, steps, accumulated reward,
outcome, metrics, timings, and typed errors. Stages distinguish `candidate_layout`,
`robot_dsl`, `mount_dsl`, `inventory`, `robot_semantics`, `workspace`,
`mount_semantics`, `environment_build`, `reset`, `controller_load`,
`controller_init`, `controller_control`, `action_validation`, `simulation_step`,
`video_encode`, `video_finalize`, `telemetry`, and `cleanup`. Global configuration errors use `suite_config`.
An environment-build error is not automatically blamed on robot or mount DSL.

`trace.jsonl` includes reset and every completed step: numerical observation, action,
reward, termination/truncation flags, simulator `info` metrics, and accumulated
work. `context.json` documents actual action ordering and bounds. `worker.log`
captures controller and native simulator output. Structured errors include the
exception type and message without exposing evaluator source tracebacks for
handled errors. A timed-out/crashed worker retains its last recorded stage and
partial trace. Later tasks and seeds still run.

The suite report records candidate artifact hashes, simulator
provenance, run settings, per-task results, and aggregate metrics. Feedback Markdown
summarizes failures for the next iteration. Run status is `completed`,
`completed_with_errors`, or `error`. CLI exit code 0 means execution completed
without errors (it does not mean the robot succeeded); 2 means configuration or
episode errors. Missing candidate directories and unavailable dependencies can
fail before a report directory can be created.

This baseline uses local subprocesses for fresh state, crash containment, and
timeouts. It does not isolate filesystem access or prevent hostile Python from
reading evaluator code or changing files. Source privacy and result integrity
currently rely on the design instructions. Do not treat it as a secure benchmark
for untrusted controllers.

## Camera videos

The evaluator enables visual observations for every declared workspace and robot
camera. Each episode streams `obs['camera_rgb'][camera_id]` into
`eval/<task_id>/seed_<seed>/videos/<camera_id>.mp4`, using H.264 MP4 and the
camera's native resolution. Odd dimensions are padded by one edge pixel for codec
compatibility; images are not resized. Camera IDs are percent-encoded in filenames.

A frame is recorded at reset and after every completed simulation step, including
the terminal step. Playback runs at `1 / control_timestep` FPS (normally 20), so
there are `steps + 1` frames and one extra frame interval for the reset image.
The controller receives the original RGB arrays. Trace RGB entries contain the
video path, zero-based frame index, original shape, and dtype rather than enormous
pixel lists. MP4 compression is lossy; it is a visual record, not a lossless
observation archive. Numerical and depth observations retain their usual logging.

`episode.json` includes a `videos` mapping with paths relative to the episode,
frame counts, FPS, original and encoded dimensions, and finalization status.
Writers are closed on normal completion and handled controller/simulation errors;
rendering or encoding failures remain explicit episode errors. A forced timeout
or native crash can leave a partial video with `finalized: false`. No video is
available if the environment fails before producing its first observation.
Rendering and encoding count toward the episode's wall-time budget.
