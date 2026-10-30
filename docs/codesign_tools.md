# Codesign simulator tools

The designer calls `propose_designs` with exactly three complete designs; the critic calls `select_best`. The runner internally uses `submit` and `finish`. Start the runner with
`uv run python -m codesign.runner --suite workstation_assistant --task throw_cyan_cube_to_trash --layout layout01 --style style01 --model MODEL`.
Use `--preview-only` without `--model` to inspect the robot-free task.

Workspace camera images are supplied automatically before the first submission.
Rendering remains available internally for previews, but the agent cannot call `view`.

## Submit

`submit(robot_yaml, mount_yaml, assignments)` accepts a mapping of hardware IDs to complete YAML
source strings, one mount YAML source string, and target-to-robot assignments. Hardware IDs are referenced by
`robot` in the mount document; the mount document's instance keys are robot IDs
used in assignments. Filesystem paths are not accepted as YAML contents.

Schema, assembly, mount fit, budgets and initial active contacts are checked in a
candidate environment. On success the candidate becomes the live simulator and
returns one image per camera defined in the simulation scene, matching `camera_names`
in simulator camera order, instance IDs, the submitted
sources, and any registered kinematics IDs. On failure the previous simulator and
loaded revision remain intact. An attempted revision is saved even if rejected.
Rejections return the submitted YAML in `design` and, when a candidate simulator
exists and can render, candidate `images` with matching `camera_names`. These
previews belong to `attempted_revision`; `revision` still refers to the unchanged live scene. Schema or construction failures
may have no previews. A diagnostic rendering failure preserves the original
rejection error and adds `preview_error`.

`valid` reports design acceptance; `satisfied` reports whether all targets pass.
Reachability failures leave the accepted design available for inspection but block
finalization. Rejected designs return `satisfied=false` and skip IK.

### Assignment and reachability checks

```json
{"assignments":{"bottle_grasp":"robot_a","bottle_place":"robot_a"}}
```

In the same submit call, after design acceptance, every required target must appear once, with a known mounted robot ID. Missing or
extra targets and unknown robots prevent all IK work. Each target receives its own
status. Robots with multiple Piper hands try each hand until one succeeds.

The solver resolves the target's reference frame and hypothetical task state in a
copy of MuJoCo data. It applies the requested finger opening, solves joint-limited
TCP IK using the selected backend, verifies the endpoint in MuJoCo, and renders
a witness. Other robots and joints outside the chosen hand’s chain stay fixed.

Each witness is one PNG combining the scene's `camera_1`, `camera_2`, and
`camera_3` views from left to right, with target and achieved TCP markers in each
view. `camera_names` records that panel order; each panel retains `image_size`
resolution, giving a preview of width `3 * image_size` and height `image_size`.
The views use the hypothetical target state and IK endpoint, without changing
the configured camera perspectives or the live scene.

Intended finger contact never excuses penetration deeper than 1 mm. Pose tolerances come from each target’s `position_error_tol` (metres) and
`orientation_error_tol` (radians), defaulting to 5 mm and 0.05 rad. Both errors
must be at or below their limits for the endpoint to pass. An unsuccessful bounded search is not proof of unreachability.

Successful validation writes `validation.json` and allows further optimization.
Submission and validation results report the total instantiated `module_count`. For `hold_pose`, the target list is deliberately
empty; submit with `assignments={}`. Subsequent accepted submissions
remove stale completion artifacts.

## Completion

Each designer response calls `propose_designs` once with three distinct complete
`{robot_yaml, mount_yaml, assignments}` objects in its `designs` array. The runner
submits each candidate, then asks a separate critic to select the best three from
the incumbents and challengers. See [the agent loop](codesign_agent.md) for ranking
and context retention. After all generations, the runner restores and rechecks the
winner before calling `finish()`, which requires a passing current revision and
writes `result.json`.
