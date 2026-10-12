# Cube-stack planning investigation

## October 12 planner simplification

Robot self-collision rejection is now disabled in standalone/batched IK and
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
