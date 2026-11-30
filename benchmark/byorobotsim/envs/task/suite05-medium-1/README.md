# Bar-counter chair tasks

The medium suite `suite05-medium-1` contains seven robot-independent tasks using
all three `05_bar_counter` layouts with `style01`.
Each task has its own Python implementation and canonical YAML scenario. The
suite is available as `byorobotsim.envs.task.bar_counter`, with `TASK_TYPES` in
the requested task order. The workspace stays bare when loaded without a task.

The reference in `references/stool.png` informs only the stool's appearance:
round upholstered seat, exposed gold seat rim, four slender splayed gold legs,
circular footrest, and small dark floor-protection feet. Image text is not a
task instruction. The three task-local normalized assets have matching MJCF and
URDF geometry, positive 4.5 kg mass and inertia, separate non-colliding visual
meshes, and cylindrical contacts retaining the open frame and foot ring.

| Seat color | Height | Margin below the 0.80 m opening | Asset |
| --- | --- | --- | --- |
| Black | 0.74 m | 0.06 m | `assets/001` |
| Navy | 0.62 m | 0.18 m | `assets/002` |
| Maroon | 0.68 m | 0.12 m | `assets/003` |

All frames share the same shiny gold material. Heights were chosen to fit the
minimum clearance at the mounting band, including when passing into the bay.
The rigid stools have no height adjustment joint. Original procedural meshes
approximate the reference; upholstery uses a smooth matte material without
fabric microtexture. The collision footrest consists of 32 short cylinders.

Three non-colliding painted disks are added by the task's `preview_workspace`
hook. Their radius is 0.32 m. The layout's named goal regions center them at
`[-0.86, -0.10, 0]` (black), `[0, -0.10, 0]` (navy), and `[0.86, -0.10, 0]`
(maroon) in the straight layouts. In `layout02`, the maroon circle moves to
`[0.49, -1.10, 0]` under the right return. In `layout03`, the navy circle moves
to `[0, -1.10, 0]` under the T stem.
Left, middle, and right refer to increasing world X. Every task retains all
three circles, including single-chair tasks.

| # | Task ID | Initial chairs | Required final arrangement |
| --- | --- | --- | --- |
| 1 | `pull_chairs_to_matching_circles` | All three outside the circles at seeded nearby positions, about 0.60–0.88 m from their matching centers | All three at their matching colors |
| 2 | `pull_black_chair_to_black_circle` | One black chair at the maroon circle | Black at the black circle |
| 3 | `swap_maroon_and_navy_chairs` | Maroon at black; navy at navy | Maroon at navy; navy at black |
| 4 | `pull_chair_to_rightmost_circle` | One black chair at a seeded random front-floor position | Black at the rightmost, maroon circle |
| 5 | `swap_left_and_right_chairs` | All three at matching colors | Black at maroon; maroon at black; navy remains at navy |
| 6 | `move_chairs_outside_circles` | All three at matching colors | Every chair fully outside all circles, with 20 mm clearance |
| 7 | `sort_chairs_by_height` | A seeded permutation on the circles, excluding the sorted order | Navy (shortest) left, maroon middle, black (tallest) right |

Task 3 follows the confirmed maroon/navy swap. Task 6 interprets removal as
moving all three chairs outside every circle. Task 7 ignores circle color when
sorting height. Its five possible initial permutations always require a change.
Task 4 randomizes the position of one black chair. Task 1 randomizes each chair
within a separate lane ahead of its matching circle. In `layout02`, the navy
start shifts left to clear the maroon target. In both revised layouts the
single-chair start area moves farther forward to clear the extensions.
`reset(seed=...)` and scene-browser/catalogue
previews use the same sampling. Canonical YAML records seed-zero offsets from
the named regions, so starts follow the selected layout.

Success requires all goals simultaneously. A circle goal requires the full
projected visual footprint inside its disk and the root center within 60 mm of
the disk center. Every chair must be upright within 5 degrees, within 4 mm of
the floor, physically touching the floor, moving at no more than 0.025 m/s and
0.15 rad/s, released by the robot, and free of contact with other chairs or
fixtures. Its full footprint must remain on the room's floor. Task 5 also
checks the unchanged middle chair. Task 6 checks the distance from every circle
to each chair's complete projected convex footprint, including cases where the
chair center is outside but a leg still overlaps a circle. Moving into another
circle, hovering, tipping, holding, partial swaps, wrong colors, and merely
moving a chair center past a boundary cannot complete a task.

These are final placement goals; the evaluator does not constrain the exact
pulling trajectory. Invalid numerical poses fail the episode. Success awards
1 once per episode and terminates it; reset clears reward bookkeeping.

Privileged observations expose `chair_frames` and `chair_heights` in YAML
scenario order, `circle_frames` in left-to-right order, and per-chair
`goal_circle_indices` (0/1/2; -1 for outside every circle). Normal task info also
reports chair IDs, goal assignment, and the seeded start. Detailed evaluation
metrics expose support, release, speed, uprightness, and geometric margins.

```bash
uv run python examples/task/build_05_bar_counter.py
uv run python examples/task/validate_05_bar_counter.py --graphics
uv run python -m tools.catalogue.render_previews --workspace 05_bar_counter --force
uv run python examples/task/render_05_bar_counter.py
uv run python examples/viewer/view_scene.py --suite bar_counter --task sort_chairs_by_height --layout layout03 --style style01
```

Validation exercises all seven tasks in all three layouts in both MuJoCo and
SAPIEN. It covers asset portability, geometry and inertia parity, settling,
seeded reset/preview parity, positive goals, partial arrangements, wrong
circles, footprint overlap, hovering,
tipping, motion, missing support, robot contact, and reward/reset behavior.
The motion/contact negatives inject engine-neutral state records. Controlled
native placements validate evaluation; no robot controller demonstration is
claimed. `examples/task/bar_counter.mount.yaml` attaches the existing
`door_robot.yaml` to underside mount `m1`. The `layout02` validation uses
`examples/task/bar_counter_layout02.mount.yaml` to park the same robot facing
away from the return.

Tracked camera images are under `preview/L<layout_number>_S01_<task_id>_main.png`.
Multi-angle asset inspections and a contact sheet across layouts are written to
`runs/render/tasks/05_bar_counter/`; validation writes
`runs/validation/05_bar_counter.json`.
