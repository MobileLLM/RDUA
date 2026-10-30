# Workstation target annotations and physical checks

`codesign/targets/02_workstation_assistant/<task>.json` contains one catalog for each of the 12 registered workstation
assistant tasks. Entries contain `id`, `description`, `pose`, reference `frame`,
interaction `kind`, requested `opening_m`, and any required scene/object state.
Each target has `position_error_tol` in metres and `orientation_error_tol` in
radians. These bound Euclidean TCP position error and the shortest rotation angle
to the target orientation. Both limits are inclusive, finite, and non-negative;
zero requests exact agreement. Missing fields default to 0.005 m and 0.05 rad.
Tune these fields per task and target: for example, a release above a wide bin
may allow `position_error_tol: 0.03` and `orientation_error_tol: 0.3`, while a
small switch may need tighter limits. Current annotations use the interaction-specific limits in
[codesign target tolerances](codesign_target_tolerances.md). Regeneration preserves tolerances by target ID.
Validation still requires compatible gripper opening and collision-free endpoints,
and reports the applied limits alongside measured errors.

Only target IDs and descriptions appear in the agent's instruction context.

Positions use metres and quaternions use `[w,x,y,z]`. Poses are reference-to-TCP,
not fixed world coordinates. Piper TCP is `[0,0,0.13]` in its asset's `world` link.
Object poses reference the object root; handle poses reference the collision
feature in the articulated link. Frame composition occurs for the chosen layout,
style, and seed at runtime. Placement recipes seat collision bounds on the goal
region. The cyan-cube release target instead centers the cube over the bin
opening with its bottom 5 cm above the rim. Pickup recipes preserve the object's
placement on an opened drawer.

Run `uv run python -m codesign.targets.author` to regenerate the geometry-based
annotations. Cube grasps use current 6.6 cm collision bounds and 70 mm jaw openings.
Shelf pickup C0 is a centered horizontal side grasp. Its object-relative frame
follows the authored cube yaw; C1/C2 remain unverified top-down alternatives.
Other pickups are top-down and aligned with the cube faces. Drawer placements
are 8 cm toward the exposed front of the drawer. Original target and entity IDs
are retained, while descriptions identify the cube color. Use `--tasks TASK_ID ...`
to regenerate selected catalogs while preserving per-target tolerances.
Annotations whose opening exceeds the installed Piper's 70 mm budget are reported
as incompatible; no silent clamping occurs. Every generated pose remains an
annotation until independently checked. A single grasp candidate does not establish
that no alternative grasp exists.

## Target-frame images

Run `MUJOCO_GL=egl uv run python -m codesign.targets.render_frames` to render
all workstation catalogs into `codesign/targets/02_workstation_assistant/render/`.
Open `render/index.html` to browse the images. Each PNG combines the workspace's
`camera_1`, `camera_2`, and `camera_3` views from left to right. TCP axes are
red (X), green (Y), and blue (Z), with an 8 cm axis length.

Each task has an `__all_targets.png` overview of its nominal frames, resolved in
their individual required states and overlaid on the initial scene. Individual
target images show all candidate orientations in the target's required scene
state, including drawer opening and object placement. Frames can be occluded by
geometry; these images are visualizations, not physical verification.
`manifest.json` records catalog hashes and resolved candidate world poses.
Defaults are `--layout layout01 --style style01 --seed 0 --size 800`; use
`--task TASK_ID` to render one task or `--output PATH` for a separate gallery.

## Independent verification

```bash
MUJOCO_GL=egl uv run python -m codesign.targets.verify \
  --task throw_cyan_cube_to_trash --layout layout01 --style style01 \
  --output .log/target_verification/throw_cyan_cube_to_trash.json
```

This harness attaches a real Piper gripper with force-limited finger actuators to
a floating dynamic body controlled through a mocap weld. Objects and articulation
joints move through contact during the test, not by setting their poses. It closes
the fingers, lifts 12 cm, transports toward the placement target, releases, and
measures containment, support, release, and settled velocity. Articulation checks
interpolate between endpoint poses and back, measuring the actual joint response.

Each interaction starts in an isolated required task state. Opening a drawer and
picking up an object from it are separate checks, not a complete sequential task
rollout. The harness does not test arm reachability or certify the benchmark's full
success predicate. Reports retain failed checks, not just successful examples.
Check the report's layout/style before applying its evidence to another instance.

The 66 mm cubes and their fixed task-specific yaws are checked by the reports in
`codesign/targets/verification/`. `workstation_cube_side_66mm.json` contains 48
passing mesh-based side-grasp trials across all shelf tasks/layouts/styles. Each
trial approaches horizontally at cube center height, closes the jaws, lifts 3 cm,
withdraws 25 cm, and holds for 2 seconds. Original masses and 10 N finger force
limits are retained. Acceptance requires at least 2 mm approach clearance, no
detected hand–fixture penetration beyond 10 micrometres, both fingers still in
contact, at most 5 mm relative slip and 10° relative rotation, and low final
velocity. Worst measured slip was 1.52 mm and minimum clearance was 2.50 mm.

The physical probe now applies the task runtime's elliptic friction cone and
`impratio=10`. Preview defaults previously produced artificial grip creep;
`workstation_cube_size_comparison.json` retains both sets of results. The 60 mm
cube collided with the shelf and 64 mm had less than the required 2 mm clearance;
66 mm was the smallest passing size in the sweep. The probe is independent of
arm IK and does not certify an entire task transfer/release sequence.

Reproduce a shelf-grasp check without modifying assets:

```sh
uv run python -m codesign.targets.probe_cube_side --sizes .066 --yaws -15 \
  --tasks put_red_cube_from_shelf1_to_desk --all-variants \
  --output /tmp/red_cube_side_grasps.json
```

Fixed spawn yaws are red −15°, orange +10°, yellow −25°, blue +20°, green +30°,
pink −10°, purple +5°, and cyan −35°. YAML manifests restore those orientations
on reset; the variation is between tasks, not random between episodes.

After resizing and yaw diversification, all 128 cube-task/layout/style evaluator checks and all 192 workstation catalog/layout/style geometry checks pass. Reports: `workstation_66mm_task_validation.json` and `workstation_66mm_geometry.json` in `codesign/targets/verification/`. The target and candidate integration suites pass 7 tests. A nominal side-grasp preview is saved as `workstation_cube_side_66mm.png` in the same directory.
