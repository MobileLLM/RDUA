# Sixteen camera workers on one GPU

A local experiment on 2026-11-08 tested sixteen camera-rendering workers on one
NVIDIA A800 against the existing evaluator. The worker pool completed the same
workload **6.8% more slowly**: 222.82 seconds versus 208.62 seconds on average.
The ordinary evaluation path remains the recommended configuration for this
workload.

## Workload and implementation

The experiment used the existing frozen modular robots and controllers from
`suite06-medium-1` and `suite10-easy-1`, both with `layout01`, `style01`, and seed
100. Each suite has five tasks, giving ten evaluations per round. Both suites
ran concurrently with four episode workers apiece, for up to eight concurrent
episodes in both modes.

The baseline captured each episode's three cameras sequentially, as the current
evaluator does. The experimental mode shared sixteen persistent rendering
threads across the episodes. Each camera was assigned to a worker with its own
copied MuJoCo model, data, and EGL context. The workers copied the current data
while their episode's physics was paused, rendered independently, then returned
their views in camera order for the combined frame. All sixteen workers handled
camera frames. This tested camera parallelism while keeping episode concurrency
fixed.

Both modes explicitly selected `MUJOCO_GL=egl` and `MUJOCO_EGL_DEVICE_ID=0`.
The renderer identified itself as NVIDIA A800. Physics and control stayed at
50 Hz; recording stayed at 25 fps with three 512×512 views and 1536×512 MP4s.
Both modes retained reset and final frames, the same encoder, original episode
horizons, and configured depth passes. Although MP4s use RGB, the baseline
capture API also computes depth for cameras that enable it; that work was
preserved to isolate the effect of camera workers.

The order was baseline, sixteen workers, sixteen workers, baseline. Initial
image-correctness checks preceded timing. Timed rounds included scene setup,
worker resource initialization, controller execution, physics, recording,
cleanup, and video verification. All experiment outputs were written separately
from the original runs.

## Results

| Camera capture | First trial, seconds | Second trial, seconds | Mean, seconds |
| --- | ---: | ---: | ---: |
| Existing evaluator | 206.99 | 210.26 | 208.62 |
| Sixteen rendering workers | 223.10 | 222.53 | 222.82 |

The measured speedup was 0.936×. The pool added 14.19 seconds on average.

| Phase | Baseline, seconds | Sixteen workers, seconds | Change |
| --- | ---: | ---: | ---: |
| Camera capture and composition | 222.73 | 213.19 | −4.3% |
| Simulation/reset | 169.82 | 200.64 | +18.1% |
| Controller calls | 190.01 | 196.16 | +3.2% |
| Setup | 55.82 | 62.25 | +11.5% |

Phase values are means of sums across episodes in each round. Their wall times
overlap, so they must not be added to obtain batch duration. The modest saving
in camera capture did not compensate for increases elsewhere. The baseline
already overlaps rendering across episode workers. This implementation adds
thread scheduling, private model/context initialization, state copying, and
more simultaneous graphics contexts. These measurements establish the overall
effect; attributing individual overheads would require profiling.

This is a two-repeat comparison of two saved robots on a shared machine with up
to eight concurrent episodes. It does not establish the best worker count for
other scenes, a single episode, multiple GPUs, or a different rendering design.
The prototype copies live data into fixed private models and was checked on
these scenes; tasks that modify model visuals during an episode would need
additional model synchronization.

## Validation

- All forty task/seed evaluations completed, with identical rewards, step
  counts, stop reasons, metrics, effort measurements, and module costs.
- All forty videos decoded with matching frame counts and 1536×512 dimensions.
- Twelve native image comparisons across the two robots exercised all sixteen
  workers. The largest RGB difference between separate contexts was 1/255.
- First, middle, and final decoded frames were compared for both paired trials:
  sixty comparisons, with minimum PSNR 42.61 dB and maximum mean absolute RGB
  difference 0.582/255.
- Hash checks verified the frozen robot, mount, and controller files in the
  source runs and benchmark copies.

## Local artifacts and reproduction

The experiment directory is:

```text
.log/codesign/benchmarks/camera-workers-20261108T170734+0800/
```

It contains `camera_pool.py`, `run_experiment.py`, `analyze_results.py`, raw
`summary.json`, checked `analysis.json`, native `validation.json`, per-round
reports/videos, and `benchmark.log`. The scripts use the saved source paths in
`metadata.json`; they do not make model calls or edit those source submissions.

From the repository root, repeat the four timed rounds in a fresh directory:

```bash
uv run python \
  .log/codesign/benchmarks/camera-workers-20261108T170734+0800/run_experiment.py \
  --output .log/codesign/benchmarks/camera-workers-repeat
```

The next independent optimization to investigate is RGB-only capture for final
videos, which could avoid depth passes that do not contribute to MP4 pixels.
That optimization was not included in this comparison.
