# General controller robustness evaluation

## Diagnosis from saved episodes

These changes use observed geometry and robot calibration, not task identifiers,
object-name recipes, hidden simulator object poses, or modified success predicates.
The evaluation keeps the existing 300-step episode budget, seed 0, and initial
state index 0.

- In object-task 2, run `20261013T122112.346747Z`, the first pregrasp consumed
  72 steps, contact approach 37, and unsuccessful lift 47. The nominal approach
  plan contained only 13 steps: settling accounted for the other 24.
- In object-task 3, run `20261013T122908.687060Z`, an unsuccessful pregrasp
  consumed 161 steps, including 66 beyond the 95-step planned path.
- Goal-task 4, run `20261013T114620.152868Z`, spent 28 steps on repeated closure
  commands before a failed lift. Occupancy of the predicted closing region did
  not establish retention of the broad thin object.
- Goal-task 0, run `20261013T113812.981769Z`, ended at step 167 with
  `controller_done` and benchmark `success: false`. Visually inferred completion
  must not be reported as benchmark success.

## Changes

- A trajectory can specify `max_steps`, including execution and settling across
  chunks. Plans exceeding the remaining cap are rejected before that chunk
  moves; exhausted motions return measured state and an error.
- Explicit per-motion position/rotation tolerances let clearance waypoints avoid
  unnecessary precision settling. Omitted tolerances retain strict defaults.
  The actor reserves steps for subsequent work and keeps tight contact accuracy.
- Grasp support examines the entire observed local closing section before
  clipping to the jaw opening. It exposes section width and centering and no
  longer labels a too-wide or off-center section as supported merely because
  three points fall between the fingers.
- Candidate ranking penalizes off-center sections and substantial orientation
  refinements whose inherited confidence has not been reevaluated by the model.
  It also ranks visible opposing-surface normal alignment and uses a small wrist
  rotation penalty. Occluded surfaces remain unknown. Local insertion refinement
  now searches up to 8mm in either direction, with the same observed hand/scene
  collision screening applied to every accepted correction.
- The actor chooses contact geometry and approach length from observations,
  distinguishes surface occupancy from opposing contacts, and changes contact
  location or alignment after a miss instead of blindly increasing insertion.
- An explicit `abort` decision reports failure when no supported recovery fits
  the budget. This fixes the observed cycle in which the actor recognized an
  insufficient budget but repeatedly replanned because it had no failure action.
  Abort preserves tool history, emits no additional robot command, and does not
  mark a subgoal completed. This lifecycle fix was added after freezing the main
  sweep, so that sweep measures the grasp/motion changes without this final fix.
- The batch evaluator supports suite, variant, and task selectors, preserving
  the default 60-case coverage and counting failed selected runs in the denominator.

## Reproduce

```sh
.venv/bin/python -m evaluation.eval_libero_pro \
    --suites goal object --model gpt-6.1-sol --reasoning-effort medium \
    --no-viewer --num-workers 8 --log-dir .log/robustness-v2-sweep
```

The initial speed study used the first controller revision with explicit
`--max-joint-angle-target-change 1.6 --joint-feedback-gain 0.25`, on goal/object
task perturbations 2, 3, 4, and 9 queued. This is a separate experiment; its results
must not be pooled with the main sweep or substituted for failed cases.
The exploratory dispatchers were stopped after early failures, and remaining
low-budget recovery loops were interrupted after the second version started.
Their reports retain the interruption status. They are not complete sweeps.
The second-version full sweep uses a frozen copy of controller/evaluation source
in `.cache/robustness-v2-source`; its log directory contains source SHA-256 hashes
and an explicit evaluation scope manifest.

## Verification

All 91 focused tests pass. They cover plan rejection before motion,
settlement-inclusive caps, strict contact defaults, missing pose measurements,
width/centering screening, opposing faces versus a flat top surface, rigid-frame
invariance, bounded insertion refinement, and subset evaluation coverage.
They also verify that abort stops without actuation or a false completed subgoal.
A live actor replay of the recorded goal-swap 3 context with four steps remaining
selected `abort` immediately under the updated prompt/schema. No simulator step
was executed. See `.log/robustness-abort-replay.json`; this validates the failure
exit, not task success, and is excluded from the benchmark rate.
The complete repository suite requires `MUJOCO_GL=egl` on this headless host.
Its initial run completed 224 tests with three failures, six errors, and three
skips, involving missing legacy door/stapler controllers, a Piper/Gloria setup
fixture, and expectations omitting the already-registered Python tool.

Benchmark results are recorded separately below once evaluation completes.
