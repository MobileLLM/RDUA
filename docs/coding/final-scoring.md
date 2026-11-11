# Submission freezing and final scoring

[Complete workflow](README.md) · [Session](session.md) · [Simulator](simulator.md)

The public CLI automatically freezes and scores after the design namespace and
its simulator/inference endpoints have stopped. There are no extra scoring or
preparation commands.

## Model-free manual candidate

Run this exact command from the main repository root. It prepares and scores a
manually authored hold controller for both hardware kinds, without credentials
or a model request. Each hardware kind receives its own fresh output directory.

```bash
uv run python - <<'PY'
from hashlib import sha256
import json
from pathlib import Path
import shutil

from codesign.coding.task_suite import TaskSuite
from codesign.coding.config import RunConfig, default_output
from codesign.coding.sandbox import Sandbox
from codesign.coding.evaluation import Evaluator

examples = Path('docs/coding/examples')
for kind in ('modular', 'franka'):
    config = RunConfig(
        suite='suite01-easy-1', layout='layout01', style='style01',
        model='manual-no-model', robot_kind=kind,
        output=default_output('suite01-easy-1', 'layout01', 'style01'),
        episode_seconds=0.06, score_seeds=(100, 101), video_fps=50,
    )
    with Sandbox(config.sandbox_dir) as sandbox:
        suite = TaskSuite(config, sandbox)
        design = sandbox.work / 'design'
        sources = (('robot_1.yaml', 'mount.yaml') if kind == 'modular'
                   else ('franka_robot.yaml', 'franka_mount.yaml'))
        targets = ('robot_1.yaml' if kind == 'modular' else 'robot.yaml', 'mount.yaml')
        for source, target in zip(sources, targets):
            shutil.copyfile(examples / source, design / target)
        (design / 'controllers').mkdir()
        for task in suite.tasks:
            shutil.copyfile(examples / 'hold_controller.py', design / f'controllers/{task}.py')
    report = Evaluator(config, suite).finalize({'exit_code': None, 'stop_reason': 'manual_candidate'})
    assert report['status'] == 'completed', report
    assert len(report['episodes']) == len(suite.tasks) * len(config.score_seeds)
    for row in report['episodes']:
        assert row['stop_reason'] == 'truncated' and row['steps'] == 3, row
        assert row['video_frames'] == 4 and row['video_decodes'] is True, row
        assert ('module_cost' in row) == (kind == 'modular')
    (design / 'controllers/open_door.py').write_text('# changed after freeze\n')
    for name, digest in report['submission_hashes'].items():
        assert sha256((config.result_dir / name).read_bytes()).hexdigest() == digest
    assert not any((config.sandbox_dir / 'sockets').iterdir())
    assert report['token_usage']['total_tokens'] is None
    print('Output:', config.output)
    print(json.dumps(report['episodes'], indent=2))
PY
```

Expected: exit 0; four task/seed rows per hardware kind, each with three steps,
`stop_reason: truncated`, reward 0 and decoded four-frame MP4s. This candidate
holds the reset pose and does not solve the door tasks. Module cost is present
only for modular hardware. The snapshot stays unchanged after the source edit;
token totals are unavailable because no design invocation occurred. Open the
printed `result/demo/` MP4s to inspect real rollouts.

To inspect invalid-submission reporting, repeat the example in a fresh run but
omit one controller copy and replace the verification block after `Evaluator.finalize()`
(including the source edit and snapshot check) with:

```python
assert report['status'] == 'invalid_submission'
assert all(row['stop_reason'] == 'invalid_submission' for row in report['episodes'])
assert all(row['reward'] is None and row['video'] is None for row in report['episodes'])
```

No partial candidate is published when artifact or hardware validation fails.
The report and results log still include every selected task/seed.

## Validation boundaries

Freezing accepts one schema 7.0 Franka `robot.yaml`, or one to eight schema 6.0
modular files numbered contiguously from `robot_1.yaml`. Mixed, unexpected and
noncontiguous robot YAML names fail. Mount/hardware YAML is bounded to 256000
bytes and uses the same host hardware/tool validation as trials; each controller
is bounded to 1000000 bytes. Symlink files or ancestors, directories, special
files, missing artifacts and mismatched tool profiles fail. Scratch files are
excluded. Python is checked by the offline worker, without importing it on the
host. Workspace-specific mounting/physical feasibility is established when the
native final environment is constructed; setup errors retain null measurements.

The worker uses bounded finite JSON lines (256 MiB maximum). A control request
covers writes and reads under one deadline. Empty/invalid controller classes,
overridden `control`, a non-MuJoCo backend, import errors, malformed/nonfinite
JSON, oversized responses and timeouts become benchmark `controller_error`
rows. Private stderr explains worker errors and is capped at 1 MB while its
pipe continues draining. Descendants die with the namespace. Random generators
are seeded before import; explicit generators should use `episode_seed`.

`report.json` records frozen hashes, measured reward/success/failure, stop reason,
steps, simulation duration, peak effort, evaluator metrics, effort efficiency,
modular module cost, video decoding and token coverage. Recording failure does
not replace actual physical measurements with invented values. A failed or
partial recording makes the overall run incomplete even if scoring finishes.

## Result JSON fields and scoring

`result/report.json` is a JSON object written by `Evaluator`; it currently has no
separate JSON Schema document or schema-version field. `result/results.log`
contains the same episode records in a readable line format. New report fields
are additive; earlier experiment reports may omit them.

The run object contains:

| Fields | Meaning |
| --- | --- |
| `created`, `updated`, `status` | Timestamps and run execution status |
| `suite`, `layout`, `style`, `robot_kind`, `eef_tool` | Experiment and hardware identity |
| `model`, `reasoning_effort`, `session` | Design-model configuration and invocation status |
| `trial_seeds`, `trial_count`, `score_seeds` | Design resets and final evaluation seeds |
| `episode_seconds`, `video_fps`, `score_workers`, `controller_timeout` | Evaluation limits and concurrency |
| `submission_hashes` | Frozen artifact path to SHA256 digest mapping |
| `token_usage`, `token_cost` | Design invocation accounting, including coverage and nullable totals |
| `episodes` | One object for every selected task and scoring seed |
| `scoring_wall_seconds` | Measured offline evaluation wall time, when attempted |
| `submission_error`, `scoring_error`, `session_error` | Optional run diagnostics |

Each episode contains:

| Fields | Meaning |
| --- | --- |
| `task`, `seed` | Task/seed identity |
| `score` | Binary task score: `1.0` on success, `0.0` on failure, `null` if unscored |
| `outcome_valid` | Whether this episode supplies an eligible final score |
| `success`, `failure` | Task outcome; controller errors explicitly set false/true |
| `reward` | Accumulated simulator reward, preserved even if a controller later fails |
| `steps`, `simulated_seconds` | Actual completed simulation work; zero-step controller failures stay at zero |
| `completed`, `terminated`, `truncated` | Physical episode completion and environment termination flags |
| `measurements_partial` | Whether physical diagnostics cover only part of an episode |
| `stop_reason`, `error` | Stop classification and optional exception text |
| `metrics`, `effort_efficiency`, `peak_joint_effort`, `module_cost` | Task-specific diagnostics; unavailable values are null; module cost is omitted for fixed Franka/UR5 |
| `video`, `video_frames`, `video_decodes`, `video_fps`, `video_error` | Recording and optional recording error |
| `timing_seconds` | Phase timings for attempted episodes |
| `controller`, `controller_stderr` | Controller adapter and private worker stderr path relative to the result directory, when available |
| `worker_stderr_truncated`, `worker_log_failed`, `cleanup_errors` | Optional diagnostic and cleanup status |

Controller import/initialization errors, contract violations, invalid actions,
planner exceptions and control timeouts count as valid task failures even before
the first simulation step. They produce `outcome_valid: true`, `score: 0.0`,
`success: false`, `failure: true` and `stop_reason: controller_error`. Error text,
partial measurements and private worker stderr remain available. `completed`
stays false because the physical episode ended abnormally; run status remains
`completed_with_errors` so execution problems remain visible to operators.

Normal terminal episodes have a valid binary score. Setup/environment errors,
interrupted or unattempted episodes and invalid submissions have
`outcome_valid: false`, `score: null`. Partial physical reward or booleans alone
do not establish a final score; consumers of new reports should check
`outcome_valid` instead of requiring `steps > 0` or `completed`.

Each task/seed MP4 combines every camera declared in the workspace layout in one
horizontal row, from left to right in layout order. All views show the same
simulation step and retain the simulator's rendered resolution (currently
512×512 per camera). Shorter views receive black padding above and below to
match the tallest view; a single camera keeps its original frame size.

## Evaluation performance

Final scoring records video at 25 fps by default, independently of the 50 Hz
physics/control interval. Only scheduled recording steps render and encode a
frame. Reset and terminal states are always retained; when termination falls
between scheduled frames, its image is appended immediately. The MP4 uses the
selected frame rate, with an end-time difference bounded by two frame intervals
because it includes reset and terminal images.

Use `--video-fps 10` for fewer renders, or `--video-fps 50` for the original
frame-per-control-step recording. Python callers set `RunConfig(video_fps=10,
...)`. Supported rates (1, 2, 5, 10, 25, 50) divide the control rate exactly.
This setting affects final recording only. It preserves controller observations,
actions, physics, rewards, metrics, scoring seeds and episode limits. Every
task/seed still receives a fresh environment and isolated offline worker.

Each attempted episode includes `timing_seconds`: `setup`, `controller`
(including IPC and first-call initialization), `simulation` (reset and steps),
`video_render`, `video_encode` (including encoder shutdown), `video_validation`,
`cleanup`, and `total`. These are measured wall seconds, including failed calls;
total also includes unclassified bookkeeping. Unattempted episodes have no
timings. Both `report.json` and `results.log` retain these measurements.

To compare performance, run the same frozen candidate and scoring seeds with
different `video_fps` values in fresh output directories, then compare episode
timings and physical results. Short smoke runs are dominated by imports, scene
construction and worker startup; use representative episode lengths when
assessing throughput. The total cost also grows with the number of tasks and
scoring seeds.

A local comparison on 2026-11-07 used the same modular door candidate for
`suite01-easy-1`, `layout01`, `style01`, seed 100, with EGL rendering. Each rate
ran once, sequentially, without a profiler, through both tasks:

| Video rate | Evaluation wall seconds | Total recorded frames |
| --- | ---: | ---: |
| 50 fps (previous behavior) | 23.9 | 3497 |
| 25 fps (default) | 17.3 | 1750 |
| 10 fps | 13.1 | 701 |

All physical episode fields matched exactly: close succeeded at step 1410 and
open at step 2085. This is one candidate on one machine; setup, planning, physics
and rendering costs vary by hardware and suite. A short Franka smoke run was
dominated by fresh environment construction, so lowering video rate alone will
have less effect on similarly short runs.

### Concurrent scoring at the same frame rate

Set `--score-workers 2 --video-fps 25` to score up to two independent task/seed
episodes concurrently. Python callers use `RunConfig(score_workers=2, ...)`.
The default is 16 workers and 25 fps. With only one selected episode, evaluation follows
the ordinary sequential path.

Each thread creates, uses and closes its own environment and MuJoCo renderer;
each episode retains a separate isolated controller process, encoder, video and
private diagnostics. Threads overlap native simulation/rendering and waits for
controller processes. Control steps within an episode remain sequential at
50 Hz. Video resolution, encoding settings and the selected frame rate are
preserved.

The calling thread delivers all progress callbacks, publishes completed rows
and atomically checkpoints reports. Report rows retain task/seed order even
when episodes finish in a different order. On interruption, queued episodes
are cancelled; running workers receive a cancellation event, close their owned
resources and retain partial measurements before the final report is written.
Controller pipe waits check cancellation at intervals of at most 0.1 seconds;
an environment construction already in progress must finish before cleanup.
Episode tracebacks are stored separately as
`sandbox/private/evaluation/<task>_s<seed>.error.log`.

A second local comparison with the same door candidate and seed 100 took
15.8 seconds with one worker and 12.6 seconds with two workers, both at 25 fps.
All physical episode fields matched exactly, with 706 close-task frames and
1044 open-task frames in both runs. These are single-run measurements on a
shared machine. More workers consume more CPU/GPU memory and may contend for
the renderer; throughput does not scale linearly. Compare wall time when
changing the worker count. Per-episode `timing_seconds` includes resource contention and should
not be summed as batch wall time when episodes overlap. The report's
`scoring_wall_seconds` measures the batch, including setup, scoring, recording,
cleanup and checkpoints, excluding submission freezing. Per-request controller
wall limits still apply under contention.

A [one-GPU camera-worker benchmark](camera-worker-benchmark.md) compared sixteen
camera-rendering workers with the current evaluator at the same episode
concurrency, resolution, and frame rate. That experiment was 6.8% slower overall;
increasing camera concurrency alone did not improve throughput on that workload.

## Full entry-point validation

Run two independent invocations with fresh default outputs, changing hardware
kind or giving different explicit `--output` paths:

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind franka \
  --episode-seconds 0.06 --score-seeds 100 --max-trials 2 --wall-seconds 180
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind modular \
  --episode-seconds 0.06 --score-seeds 100 --max-trials 2 --wall-seconds 180
```

Expected: each prints isolation verification, starts one Codex session, stops
both endpoints, and automatically attempts freezing and all final episodes.
Valid controllers yield MP4s and a completed report; invalid generated files
yield explicit error rows and exit 1. The short design budget does not guarantee
a valid generated controller or successful task. Inspect `session.json`,
`report.json`, frozen files, private worker stderr and decoded videos. Repeat
with `--wall-seconds 1` to exercise an incomplete submission, or interrupt a live
session to check exit 130 and an interrupted report. No manual seed or scoring
phase is needed for normal use.
