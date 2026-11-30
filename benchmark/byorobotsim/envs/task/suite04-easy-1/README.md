# Wall drilling tasks

Six tasks use the bundled passive `driller` in workspace `04_wall_drilling`.
Each has its own Python class and YAML ground truth. Import the suite through
`byorobotsim.envs.task.wall_drilling`; `TASK_TYPES` lists the six active classes.
These replace the former `drill_hole_1` through `drill_hole_9` tasks.

## Instructions and completion

| Task ID | Canonical instruction | Required completion |
| --- | --- | --- |
| `drill_hole_5_and_withdraw` | Drill hole 5 and withdraw. | Valid full-depth insertion into 5, followed by complete rod withdrawal at least 5 mm in front of its panel |
| `drill_top_row` | Drill holes on the top row. | Complete holes 1, 2, 3 in any order |
| `drill_four_corners` | Drill holes of the four corners. | Complete holes 1, 3, 7, 9 in any order |
| `drill_blue_ring` | Drill the hole with the blue ring. | Complete the visibly blue-ringed hole, number 6 |
| `drill_left_to_right_diagonal` | Drill holes forming the left-to-right diagonal. | Complete top-left 1, center 5, and bottom-right 9 in any order |
| `drill_center_and_below` | Drill the center hole and the hole directly below it. | Complete holes 5 and 8 in either order, with full-depth insertion and rod-to-backing contact at both |

Permanent hole labels run left to right, top to bottom:

```text
1  2  3
4  5  6
7  8  9
```

Workspace region rows retain their bottom-to-top convention. `layout01` uses
X = -0.300, 0.000, +0.300 m and Z = 1.600, 1.300, 1.000 m. `layout02` is the
former layout04 and folds holes 1, 4, 7 onto the perpendicular left panel.
`layout03` is the former irregular layout02, retaining its fixed position noise
within ±0.050 m and adding a 100 mm pipe between columns and a 200 mm projecting
shelf between rows. A 116 mm shelf opening clears the pipe. These fixtures have
physical collision geometry; target identities remain label-based. The former
lowered-bottom layout03 is removed. Row, corner, and diagonal membership follows the
unfolded numbered panel in every layout. Each target resolves its own panel
and backing, so a multi-hole set may span perpendicular drilling directions.
All three layouts use `style01`.

The blue-ring task adds exactly one blue annulus around hole 6, with 12.5 mm
inner radius and approximately 30 mm outer radius. It is a non-colliding visual
made from 64 overlapping strips and does not cover the 22 mm aperture.
Runtime scenes, the scene viewer, and catalogue previews use the same
`preview_workspace` hook. Other tasks and workspace-only views have no ring.

## Physical evaluation and progress

A completed insertion requires all of these conditions in the same physics tick:

- Exactly one bundled driller is installed, retaining its 20 mm cylindrical rod collision.
- Its forward axis points into the selected bore and the entire rod cross-section
  fits from mouth to bottom, including the elliptical section of a tilted cylinder.
- It reaches the 50 mm bottom within 0.05 mm contact tolerance, with at most
  0.5 mm penetration. The larger chuck remains outside the mouth.
- Native physics reports contact between that rod and the selected panel's backing:
  `drill_backstop` or, on the left panel, `drill_backstop_left`.

Each requested hole counts once. Completed insertions remain recorded across
control intervals; repeated visits do not advance other targets. A strict subset
cannot succeed. Unrequested holes do not advance progress and incur no additional
failure condition. Multi-hole tasks accept any order and require no withdrawal
after the final insertion.

For `drill_hole_5_and_withdraw`, bottom contact records insertion but does not
terminate the episode. Success requires a later sample with the entire rod at
least 5 mm in front of hole 5's panel plane. The check includes both cylinder
ends and its radius when tilted: moving only the tip outside is insufficient.
Starting outside, or withdrawing after a shallow insertion, cannot succeed.

Wrong holes, shallow insertion, front-face or chuck contact, excessive tilt,
side entry, and deep penetration cannot complete an insertion. Sampling every
physics tick retains brief contacts and insertion/withdrawal events between
observations. Invalid or non-finite tool/panel poses latch episode failure until
reset. Success gives sparse reward 1 once and terminates; reset clears all
insertion, withdrawal, failure, and reward history. There is no speed, force,
or dwell requirement. Material removal and powered rotation are not simulated.

## Observations and diagnostics

With `allow_privileged_obs=True`, `hole_frame` is a float32 array of shape
`(N, 7)` containing the remaining target mouths in `[x, y, z, qw, qx, qy, qz]`
world-pose order. Frame +Z points into the bore, +X follows panel +X, and +Y
follows panel -Z. Remaining rows preserve the task's listed target order.
Completed targets disappear; success returns `(0, 7)`. The withdrawal task
retains hole 5's row until withdrawal completes. Gymnasium uses a stacked
`spaces.Sequence`; consumers must handle changing N, including zero.
This replaces the former single `(7,)` hole-frame interface.

`info` reports target, completed, remaining, withdrawn, and pending-withdrawal
hole IDs, counts, and per-hole depth, bore/chuck clearance, axis alignment,
native contact, and full-withdrawal diagnostics. Insertion progress is distinct
from task success for the withdrawal task.

## Use, validation, and previews

```python
from byorobotsim.envs.task.wall_drilling import DrillTopRowTask
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

env = DrillTopRowTask(
    robot_path="byorobotsim/envs/robot/wall_drilling_robot.yaml",
    mount_path="examples/task/wall_drilling.mount.yaml",
    workspace_layout="layout01",
    sim_config=SimulationConfig(headless=True, graphics=False),
    gym_config=RobotGymnasiumConfig(allow_privileged_obs=True),
)
observation, info = env.reset(seed=0)
# Actions use the standard position-control dictionary keyed by drilling_robot.
env.close()
```

```bash
uv run python examples/task/build_04_wall_drilling.py
uv run python examples/task/validate_04_wall_drilling.py --engine both
uv run python examples/task/render_04_wall_drilling.py
uv run python examples/task/inspect_observations.py --suite wall_drilling
uv run python -m tools.catalogue.render_previews --workspace 04_wall_drilling --force
uv run python examples/viewer/view_scene.py --suite suite04-easy-1 --task drill_blue_ring
```

The validator solves actual mounted-arm IK for all nine holes, checks 42
collision-free insertion poses per bore and gravity effort limits, and exports
per-hole ready mounts with the tip 30 mm outside. It exercises all six tasks
in MuJoCo and SAPIEN, every completion-order permutation, repeated and missing
targets, wrong holes, contact identity, geometric boundaries, withdrawal history
and clearance, invalid states, transient events, observations, reward, and reset.
Use `--layout layout02` or `--layout layout03` with a separate `--output`
directory, and pass the corresponding layout when loading its saved mounts.
Reports and replayable joint poses default to `runs/validation/04_wall_drilling/`.

These are evaluator and kinematic checks, not autonomous multi-hole robot
rollouts. The renderer replays verified joint states. Existing numbered-hole
videos under `robots/L01S01/001/` are historical artifacts for
the former tasks and do not demonstrate completion of these revised tasks.
Catalogue rendering refreshes three workspace scenes and 18 task scenes,
with two camera images per scene.
