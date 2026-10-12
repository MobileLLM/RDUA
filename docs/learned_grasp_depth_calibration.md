# Learned grasp depth calibration — 2026-10-12

The reconstructed-object experiments support a shallow-insertion problem in
Gloria M's learned predictions. They do **not** establish a wrong tool-frame
transform or justify shifting the registered tool frame. The generated native
and mounted URDF frame checks still pass. The upstream wizard and standard
Franka description also place `fingertip` at the sweep center; that field is not
evidence of a calibration bug by itself.

For example, the first small-box prediction put the observed target's median
local depth near 133 mm, beyond the registered pad center at 118.75 mm. In the
first reconstructed bottle batch, only 1/8 raw learned candidates passed the
retention test; a 20 mm insertion offset raised that to 7/8. Other objects and
seeds need different offsets, and insertion can cause palm contact.

## Implementation

The existing `strategy=learned` and released GraspGenX generator/discriminator
remain the prediction path. `NativeBackend.grasps` now calibrates Gloria's
learned poses before publishing them:

1. Transform the measured target points into each learned grasp frame.
2. Measure median depth of observed surfaces inside the calibrated aperture
   and pad-width slice. Require evidence on both sides of the closing center.
3. Move along the learned +Z approach direction, by at most one pad length
   (19.5 mm for the current bundle). Corrections below 3 mm are suppressed.
4. Sample insertion at intervals no larger than 1 mm. Screen the target's convex
   hull against separate gripper-link convex hulls, matching MuJoCo's mesh
   collision representation, with 10 mm clearance for settling/tracking.
5. Reject a shallow candidate if its required insertion cannot clear the target.
   Leave insufficiently observed/planar targets unmodified and label the reason.
6. Re-score the resulting poses with the existing learned discriminator and
   sort by those scores. No axis-aligned or other proposal strategy is added.

Learned orientations, jaw centers, registered tool transforms, source geometry,
and jaw-controller gains are preserved. Franka inference is unchanged. The
response includes `predicted_pose`, `predicted_confidence`, `depth_offset_m`, and
`depth_status`; `depth_rejections` explains discarded proposals. Existing
controller conversion to `world_tool_pose` uses the corrected pose, so IK,
pregrasp, and execution targets remain consistent.

`collision_status` remains `unchecked`: the calibration screen concerns only
the observed target. Robot/scene collision, approach planning, and reachability
still require the existing trajectory checks. Point-cloud convex hulls can
overestimate concave targets and cannot reconstruct unseen obstacles.

## Experiments

GPU 7 ran the actual released generator/discriminator. Standalone MuJoCo replay
used the packaged Gloria meshes, inertias, joint limits, gains, damping and force
limits. No Gymnasium environment was used. Each reconstructed object supplied
2,048 full-surface points; three seeds (42–44) each generated 64 learned proposals
and saved their top eight. Paired physics trials used identical predictions.

Targets were supported during closure, released after 1.5 s, lifted 120 mm over
1.5 s, then held. Each object weighed 30 g; friction was 0.8. A pass required
continuous bilateral contact in the last 0.5 s, less than 10 mm relative movement
from release, no palm/adapter contact, and less than 1 mm initial penetration.
This isolates retention; it does not test robot-arm approach execution, partial
perception, tabletop clearance, or an attached drawer's opening resistance.

| Reconstructed shape | Raw candidates passing | Depth-calibrated candidates passing |
| --- | ---: | ---: |
| 35 × 20 × 25 mm box | 23/24 | 24/24 |
| Bottle, 50 mm body diameter with narrower neck | 12/24 | 20/24 |
| 18 mm diameter, 120 mm long handle | 22/24 | 23/24 |
| 8 mm diameter, 120 mm long thin handle | 23/24 | 23/24 |
| 80 × 50 × 50 mm wide box | 16/24 | 18/24 |
| Total | 96/120 (80%) | 108/120 (90%) |

These counts compare all original eight candidates after depth correction,
before service rejection and learned re-ranking. No formerly passing candidate
failed after the final depth correction in these paired trials. Unchanged trials
were reused; trials whose correction changed were replayed.

A separate test ran the real `NativeBackend.grasps` path, validated the strict
wire contract, verified the approach-axis displacement and learned re-ranking,
then directly replayed each final highest-ranked service pose. Raw highest-ranked
choices passed 12/15 tests; final choices passed 14/15. All 15 final choices
retained bilateral contact through the hold. The remaining wide-box case moved
12.5 mm relative to the gripper and failed the stricter 10 mm limit. Its raw
highest-ranked pose passed; learned re-ranking selected a different pose. This
ranking regression is a remaining limitation, not evidence of universal stability.

A 100 g thin handle at friction 0.2 fell even with the calibrated pose. With the
current 100 N/m position gain, thin-object closure produces substantially less
than the 5 N actuator limit. Geometry/offset correction cannot create missing
holding force or friction. Supporting arbitrary objects therefore also requires
load/friction information and verified mechanical/contact constraints.

## Reproduction and artifacts

From the repository root, using the prepared isolated environment:

```bash
MUJOCO_GL=egl PYOPENGL_PLATFORM=egl CUDA_VISIBLE_DEVICES=7 \
    manipulation_tools/.venv/bin/python \
    manipulation_tools/scripts/benchmark_learned_grasp.py \
    --config manipulation_tools/configs/local.yaml \
    --output manipulation_tools/data/validation/learned_depth_calibrated

MUJOCO_GL=egl PYOPENGL_PLATFORM=egl CUDA_VISIBLE_DEVICES=7 \
    manipulation_tools/.venv/bin/python \
    manipulation_tools/scripts/benchmark_learned_grasp.py \
    --config manipulation_tools/configs/local.yaml \
    --output manipulation_tools/data/validation/learned_depth_calibrated \
    --service-check
```

Saved predictions are reused if present. `--reuse` runs only physics against
saved predictions; `--offset-sweep` compares 0/5/10/15/20 mm insertion. Select
objects/seeds with `--objects bottle --seeds 42`. Add `--render` and
`MUJOCO_EGL_DEVICE_ID=7` for rendered GPU-7 previews. `--mass` and `--friction`
allow separate load experiments; use a separate output directory for each.

Reports and saved predictions live in the ignored directory
`manipulation_tools/data/validation/learned_depth_calibrated/`:
`comparison.json`, `service_check.json`, `selected_comparison.json`, and
`load_limit.json`. The single-bottle rendered service experiment is in
`manipulation_tools/data/validation/learned_depth_preview/`, with
`bottle_42_{raw,calibrated}_selected.gif` and its own selected comparison report.

Verification passed: 10 new geometric/service regressions, 7 Gloria asset/frame
tests, 14 server tests, and 42 existing controller tests (73 total), plus actual
GPU inference, learned rescoring, strict response validation and physics replay.
The new calibration is loaded when the manipulation service next starts; an
already running worker retains its loaded code until restarted.
