# Native-arm workstation and pantry evaluations

Hardware lives in `../robot_config/workstation_desk/` and
`../robot_config/pantry/`. Each directory contains `L01_robot_franka.yaml`,
`L01_mount_franka.yaml`, and the equivalent pairs for L02–L04 and Piper.
Franka uses the native Panda arm and hand; Piper uses its native arm and hand.
URDF and SRDF paths resolve relative to the robot YAML and use installed
BYORobotSim embodiment assets.

The sixteen episode YAMLs in this directory select one workspace, robot and
layout. Workstation examples run `throw_cyan_cube_to_trash`; pantry examples run
`put_mug_from_cabinet_to_counter`. Defaults are style01, seed 0, 600 steps, a 0.05 s control
interval and a 0.00025 s physics interval. All three workspace cameras
(`camera_1`, `camera_2`, and `camera_3`) are enabled.

Run one episode from the repository root, using `.env` for the model and credentials:

```sh
uv run python -m evaluation \
    --eval-config evaluation/configs/byorobotsim/workstation_desk/L01_franka.yaml \
    --no-viewer --max-consecutive-motion-failures 5
```

Run all registered workstation and pantry tasks, both robots, and four layouts
(style01):

```sh
uv run python -m evaluation.eval_byorobotsim --no-viewer
```

Select a smaller grid, or inspect the resolved YAMLs without making model calls:

```sh
uv run python -m evaluation.eval_byorobotsim \
    --workspaces pantry --robots franka piper --layouts layout01 layout04 \
    --tasks put_mug_from_cabinet_to_counter put_mug_from_counter_to_coffee_machine --no-viewer
uv run python -m evaluation.eval_byorobotsim --dry-run
```

`--styles style01 style02 style03 style04` includes all four styles. `--seeds`, `--num-workers`, and the normal evaluation runtime
flags are supported. `--eval-config` optionally supplies environment overrides
such as the step budget and cameras; hardware, layout, suite and task still
follow the grid selectors. Runtime settings belong on the CLI. Batch output is
under `.log/byorobotsim-batch/`, with a manifest, per-episode YAMLs and logs, and
`results.json`. Execution errors count as unsuccessful and make the batch exit
with a nonzero status.

The native-arm batch runner defaults to five consecutive failed motion calls
before stopping an episode. Pass `--max-consecutive-motion-failures` to override
that limit. Single episodes use the shared runner and need the flag explicitly.

## Mount calibration for throw_cyan_cube_to_trash

The shared workstation mounts now start with collision and reach calibration for
`throw_cyan_cube_to_trash`. Five of eight mounts changed. Franka layout02 previously
started with its hand about 4 cm inside the shelf; Piper layout03 started with
lower links about 2 cm inside the desk. Both reset intersections are removed.
Piper layout03 also declares a safe folded `initial_pose_rad` in its mount file;
the default straight pose could not connect to the demonstrated task motions.

| Layout | Franka region / UV metres | Piper region / UV metres |
| --- | --- | --- |
| 01 | robot_mount_2 / [-0.14092, -0.04147] | robot_mount_1 / [-0.02467, -0.355] |
| 02 | robot_mount_1 / [0.12, 0.16] | robot_mount_1 / [-0.1255, 0.38] |
| 03 | robot_mount_1 / [-0.19092, -0.30033] | robot_mount_1 / [-0.2865, -0.355] |
| 04 | robot_mount_2 / [-0.15551, -0.06283] | robot_mount_2 / [-0.21747, -0.08842] |

Every mount uses `robot_frame: base` on an authored world-space +z surface.
The complete native base footprint fits with a 5 mm edge margin. Native external
embodiments prohibit wall and underside mounting. UV coordinates are local to the
named region, relative to its center; they are not world coordinates.

Saved geometric witnesses cover the initial pose, bottle-neck approach, pickup,
lift, and release above the bin. The arm does not need to reach the bin floor.
The validator loads each actual task scene, checks joint limits and the approach
axis, samples every joint-space segment at at most 0.025 rad per joint, and checks
native self-collision exclusions, workspace geometry and the rigidly carried
bottle. Fingers are open before pickup and closed during carry. Static base
geometry is checked explicitly because MuJoCo can filter welded/static pairs.
Position tolerance is 4 mm and approach-axis tolerance is 0.04 rad. Franka layout02
requires 20 mm robot/workspace clearance along the sampled arm path and zero
penetration tolerance, including the static base check. The other witnesses use
0.2 mm penetration tolerance. Intended finger/bottle contacts are allowed.

Reproduce the geometric checks without model-service calls:

```sh
uv run python -m evaluation.tools.validate_mounts \
    --styles style01 style02 style03 style04 \
    --output .cache/throw_bottle_mounts/recheck.json
```

Run the diagnostic motor replay with real bottle/gripper physics:

```sh
uv run python -m evaluation.tools.validate_mounts --physics \
    --layouts layout02 --robots franka --styles style01 style02 style03 style04 \
    --output .cache/throw_bottle_mounts/physics.json
```

`--physics` uses privileged saved reference paths, a 600-step limit, 0.05 s control
and 0.00025 s physics intervals. It does not run the vision-model controller and
does not force the bottle to follow the hand. The command exits nonzero when any
selected geometric check or requested physics replay fails, or any robot/workspace
penetration occurs. Contact checks run at every physics substep, with the deepest
contact's bodies, stage and time recorded on failure.

## Validation on 2026-10-19

All eight robot/layout combinations have sampled collision-free geometric
witnesses in all four styles (32 freshly composed scenes, seed 0). These are
geometric checks, not task success rates or a continuous-time collision proof.
The carried-bottle checks assume a successful grasp.

The current style01 reference motor replays completed the task in five of eight
cases:

| Robot | layout01 | layout02 | layout03 | layout04 |
| --- | --- | --- | --- | --- |
| Franka | Success | Success | Success | Success |
| Piper | Grasp lost during lift | Grasp lost during transport | Bottle landed on bin rim | Success |

Franka layout02 was revised from UV [0.12, 0.0] to [0.12, 0.16], moving the base
16 cm away from the elbow/lamp interference during release. Its world base is
[0.35, 0.01, 0.75] m. The revised reference replay has zero robot/workspace
penetration in all four styles at seed 0, checked at every physics substep. Its saved
arm path also passes the stricter 20 mm clearance check. The earlier 0.76 mm
elbow/lamp penetration and failed release are retained in the revision history.
The task succeeds in styles01–03. In style04 the bottle reaches the bin, but
settles outside the goal; a lower release was also collision-free and did not
resolve that failure.
The other seven earlier replays registered no robot/workspace penetration at
control-interval sampling; they have not been repeated with substep monitoring.
These single-seed reference replays do not establish robustness or vision-controller
performance. Piper grasp retention and release still need work.

The full witnesses, validation results, and failed attempts are recorded in
[throw_bottle_mount_validation.json](../robot_config/throw_bottle_mount_validation.json).
Other workstation tasks have **not** been revalidated after these shared changes.
Pantry mounts are unchanged. The original suite-wide position-only survey remains
in [mount_reachability.json](../robot_config/mount_reachability.json), explicitly
marked historical for workstation mounts; its old counts do not describe the
new workstation placements.
