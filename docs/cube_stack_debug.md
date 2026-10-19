# Cube-stack planning investigation

## Latest model-driven result

The standard evaluation runner with the standard planner/actor prompts,
`gpt-6.1-sol` and high reasoning effort completed seed 0 in **235 control steps**,
with `success: true` and return `1.0` (414 seconds including model calls and CUDA
initialization). It used fresh GraspGenX predictions, centered the observed pinch,
selected a -90-degree placement turn with a checked descent, recovered from two
infeasible Cartesian carry requests with a joint-space carry, and adjusted the
final descent from refreshed perception before releasing and retreating. There
were no model validation/runner errors or recording errors. No grasp replay,
physics changes, task-threshold changes or disabled collision checks were used.
Independent action replay reproduced success with zero robot self-contacts sampled
at control steps (`standard_success_contact_audit.json` in the investigation
cache root). All 133 targeted controller, integration, native and HTTP tests pass.

Report and video:
`.cache/cube_stack_planning_fix/final_eval_6/byorobotsim/robosuite/cube_stack/20261018T172234.191813Z-6ee38f75-261e-41b9-843f-5d5f64a2fd4e/`.

```sh
PYTHONPATH=. .venv/bin/python -m evaluation \
    --eval-config evaluation/configs/cube_stack.yaml \
    --model gpt-6.1-sol --reasoning-effort high --no-viewer \
    --manipulation-url http://127.0.0.1:18766 \
    --max-consecutive-motion-failures 3 \
    --log-dir .cache/cube_stack_planning_fix/final_eval_6
```

The isolated service on port 18766 was restarted with the final backend. The
existing default service on 18765 was left running; restart it before using it
to load the updated solver/planner settings.

## October 18 connected grasp planning and fast iteration

The latest failures mixed unreachable raw grasp endpoints with reachable poses
whose IK branch could not complete the next Cartesian motion. Endpoint checks
alone did not establish an executable pickup. A separate physical failure was a
shallow pinch: the arm completed its motion, but the cube stayed on the table or
slipped during transport.

The native planner now seeds IK from both measured and nominal joints, wraps
equivalent revolute solutions near the measured state, and deduplicates converged
branches before testing continuations. It tries collision-checked direct paths,
bounded nearby joint-space detours, and a nominal-posture detour before the native
optimizer fallback. Cartesian paths refine failed intervals without switching to
unconstrained joint motion. Batches try direct paths for every candidate before
entering optimizer fallback only when no direct candidate succeeded, preserving
model order in the returned results. Failure rows describe the bounded search;
they do not prove a target is globally infeasible. Single searches have a
15-second budget and batches
share 30 seconds, bounded further by the request deadline; CUDA compilation and
an individual native optimizer invocation can exceed that soft budget.

`move_to.continuation` checks a sequence of Cartesian segments from a candidate
endpoint on the same IK branch. Each entry is relative to the original grasp;
`{}` denotes raw contact even if the initial target has an offset. Translated
contacts therefore need their offset in every continuation entry. Only the
initial motion is executed. Batch endpoint IK checks reject unreachable final
continuations before running path searches. Actor guidance now screens all
intended contact targets, checks approach/lift connectivity, and compares calibrated
pad centers with observed bounds before committing to a pinch. Per-candidate
centering offsets are calculated explicitly with Python and screened for all
predictions; raw endpoint rejection cannot reject a translated target. Learned grasp
poses and model order remain unchanged.

Fixed pickup orientation was a further reachability restriction at the support.
Height sweeps rejected most destination targets; rotating the held object and
grasp together by -60 or -90 degrees made several of those same candidates
reachable. `move_to.placement_yaw` now expresses this turn about the observed
source bounds center around world +Z. It requires a support reference, preserves
upright object orientation, and is explicit/opt-in. World offsets apply after
the turn; source pinch-centering offsets must be rotated for placement. Actor
guidance screens this option only when the task permits yaw changes.

A later fresh model-driven pregrasp stalled against the elbow: independent
replay found wrist-roll/elbow mesh contacts up to 1.32 mm deep. A padding sweep
on the recorded action targets retained all 461 targets from the contact-free
successful run at 1, 2 and 5 mm per link. At 5 mm it rejected the stalled route
from its first observed contact; 10 mm also rejected 44 targets from the working
route. The adapter now applies at least **5 mm native self-collision padding per
link** to both IK and planning, including existing robot registrations. Larger
authored margins are preserved. Scene sphere padding is unchanged. Solver/planner
caches require a service restart to load the margin. Responses expose it under
`collision_geometry.self_collision_margin_per_link_m`; it reduces this observed
coverage gap without claiming exact mesh coverage.

Use `--max-consecutive-motion-failures 3` with the evaluation runner for fast
debugging. Three failed `move_to` calls without a successful motion query stop
the controller before another model request and preserve the normal report and
history. Perception, grasp resampling and replanning do not reset the count. The
limit is opt-in and does not consume simulation steps for failed planning calls.

A deterministic physical diagnostic completed seed 0 in **517 control steps**
with `success: true` and return `1.0`:
`.cache/cube_stack_planning_fix/diagnostic_deeper/report.json`. That diagnostic
reused one recorded, unmodified learned grasp and applied observation-derived
pinch translations; it is not a fresh model-driven evaluation. An independent
contact audit sampled 11 robot-contact control steps with worst penetration
0.155 mm. Native self-collision checks, task criteria and simulator physics stayed
enabled/unchanged; collision spheres remain approximate mesh coverage.

The subsequent diagnostic used **fresh GraspGenX predictions** with actual
perception, native planning and physical execution, and completed seed 0 in
**461 control steps**, `success: true`, return `1.0` (76.7 seconds including
candidate screening). It selected a centered pinch after checking approach/lift
and a -90-degree placement turn before moving. The report and video are in
`.cache/cube_stack_planning_fix/diagnostic_fresh_4/`. This policy-driven diagnostic
did not patch/replay the grasp service or alter physics/success thresholds.
Independent action replay reproduced success with zero robot self-contacts
sampled at control steps; evidence is in `fresh_success_contact_audit.json` in
the same investigation cache root. This does not establish exact sphere coverage.

With the final 5 mm per-link self-collision margin enabled, another fresh-grasp
diagnostic completed seed 0 in **536 control steps**, `success: true`, return
`1.0` (51.9 seconds including screening). It also checked a release continuation
from the destination transport pose, and repeated that check during execution
to select a branch that could descend. Report/video:
`.cache/cube_stack_planning_fix/diagnostic_margin_2/`. Independent action replay
again reproduced success with zero robot self-contacts sampled at control steps:
`margin_success_contact_audit.json` in the investigation cache root.

Verification of this implementation passed 93 controller/manipulation/grasp
tests, 22 native motion tests, 16 HTTP tests and two early-stop integration tests.
The wider evaluation-runner suite still has two unrelated tests referring to the
obsolete workstation task `put_stapler_to_middle_drawer`.

## October 18 native self-collision restoration

Self-collision checking is enabled again directly in cuRobo's IK and motion
planner. The adapter no longer zeroes the native metrics/graph self-collision
constraints. Direct joint paths, Cartesian continuations, optimizer fallback
paths and returned retimed targets retain native feasibility checks. Responses
report `self_collision_check: enabled`; scene-free queries still check the robot
against itself. Restart running services to recreate cached solvers/planners.

This addresses the October 18 recorded wrist-roll/upper-arm collision. The
historical October 12 behavior below is superseded. Collision geometry remains
an approximation; enabling checks does not establish exact mesh coverage.

## October 12 planner simplification (historical)

Robot self-collision rejection was disabled in standalone/batched IK and
trajectory planning. The independent backend and controller mesh checks have
been removed from the planning/execution paths. Simulator contacts are unchanged;
planned paths can therefore still encounter physical self-contact.

The pinned cuRobo implementation applies `self_collision_check=False` to
optimization but leaves metrics self-collision constraints active, and its graph
planner accepts the flag without applying it. The adapter explicitly disables
self-collision weights in IK/TrajOpt metrics and graph feasibility rollouts before
solver construction. Scene collision and joint-limit checks remain active, as do
Cartesian branch continuity, endpoint accuracy, and action-rate validation.

The trajectory response schema now includes `failure_reason`, including batch
rows. Previously the backend returned a field absent from the strict HTTP
response contract. Endpoint accuracy failures now identify the measured error,
and fallback planning failures include the planner status when available, rather
than attributing every failure to a collision.

Verification: 72 targeted tests passed (49 controller/preparation/setup, eight
native backend, and 15 HTTP service tests). A real GPU comparison reused the first
saved target and authored start in
`manipulation_tools/data/cube_stack/6fe0623a7a3c41f7b14026dbaba893d1/validation.json`:
IK failed with self-collision enabled and succeeded with it disabled. The updated
planner produced 98 action targets. Adding a blocking scene box still rejected
IK. A second saved target remained infeasible. These probes used an empty scene
except for the deliberate blocking-box test; the original scene record is no
longer present. They do not establish full physics stacking success.
Probe scripts and results are in `.cache/trajectory_planner_fix/`.

Restart the manipulation service to replace cached solvers and load these changes.
The investigation below describes the earlier behavior with self-collision enabled.

The October 11, 2026 investigation reproduced `No valid trajectory` in the
generic runner at step 138. Planning experiments reused the recorded measured
joints, goal, base transform, and scene instead of rerunning the pickup.
Evidence is retained in `.cache/cube_stack_debug/` in the development workspace.

## Findings and changes

- **Collision export:** the raw Gloria CAD mesh is not watertight. Voxel fitting
  placed a sphere of radius 44.76mm at a point 27.75mm outside its convex hull.
  This phantom sphere intersected the elbow. Exported collision meshes now use
  convex hulls, matching MuJoCo's mesh collision geometry; visuals are unchanged.
  Export version 2 invalidates the old cache automatically. The exact formerly
  rejected intermediate configuration passes the corrected collision check.
- **Approach selection:** reaching a pregrasp does not establish that its IK
  branch can continue to the grasp. Joint-space pregrasp planning now checks that
  Cartesian continuation before selecting a candidate. Single and batch service
  requests support `approach_pose` and `approach_poses`, respectively. Generic box
  guidance favors radial candidates and short vertical clearance poses, rather
  than selecting a folded posture solely for its shorter joint trajectory.
- **Planner accuracy:** the previous 5mm / 0.05rad planner tolerances exceeded
  the example's 3mm / 0.03rad execution tolerances. One recorded carry converged
  to its joint targets but retained 3.278mm Cartesian error, making further
  settling ineffective. IK, motion planning, and final endpoint validation now
  require 1mm / 0.01rad accuracy.
- **Execution regression:** the generic entry point had dropped the working
  example's execution settings. Automatic setup now restores 1024-sample chunks,
  a 0.8 rad/s rate limit, 120 settling steps, 0.003 joint tolerance, measured tool
  accuracy checks, and bounded joint tracking correction. This avoids repeatedly
  restarting short trajectory prefixes and compensates steady tracking error.

The base-to-world transform agrees with independent forward kinematics. Removing
all static obstacles did not remove the reproduced self-collision failure.
The corrected geometry also exposed a later, genuine wrist/elbow collision on
the original straight carry route; collision checks were kept enabled.

Sphere coverage remains approximate. An alternative grasp admitted by the
sphere model produced a 3.9mm wrist/upper-arm contact in MuJoCo and failed to
settle. Independent checking found no contacts for the radial grasp used in the
successful physics diagnostic. This work does not establish exact mesh-level
collision coverage for every configuration.

## Verification

The model-driven entry point, using the standard planner/actor
prompts and `gpt-6-sol`, completed seed 0 in **456 control steps**, with
`success: true` and return `1.0` (about 405 seconds including model calls and
GPU initialization). It recovered from one infeasible Cartesian request and one
unreachable IK target. No settling failures occurred in this final run.
The report and complete event/image evidence are in
`.cache/cube_stack_debug/vlm_success/`; `.cache/cube_stack_debug/summary.json`
records both successful runs and the remaining rejected requests.

The deterministic diagnostic completed the actual task in **334 control steps**,
with `success: true` and return `1.0`. At the final approach, planning was tested
from the same held-cube state: the nominal target failed, while a 2mm upward
offset succeeded. The cube stacked successfully after release and retreat;
no task thresholds or simulator dynamics were changed.

Targeted checks passed: 52 simulator/controller tests, six native planning tests,
and 14 service tests. These cover hull exports and cache invalidation, independent
URDF/MuJoCo FK, pregrasp branch filtering, batch approach ordering, inaccurate
endpoint rejection, failure reporting, and service request validation.

```sh
uv run --locked python -m unittest tests.test_robot_preparation \
    tests.test_cube_stack_setup tests.test_evaluation_runner tests.test_manipulation_registry
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    -m unittest discover -s manipulation_tools/tests -p 'test_native_batch.py'
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    -m unittest discover -s manipulation_tools/tests -p 'test_server.py'
```

Run the model-driven task using automatic preparation:

```sh
uv run --locked python -m evaluation --eval-config evaluation/configs/cube_stack.yaml \
    --no-viewer --log-dir .cache/cube_stack_run
```

Restart an existing manipulation service after changing backend code. Existing
explicit manipulation JSON files bypass automatic preparation and may still
reference old robot registrations.
