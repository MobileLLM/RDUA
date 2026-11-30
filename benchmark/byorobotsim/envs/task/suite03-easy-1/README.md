# Counter wiping tasks

Six MuJoCo tasks use the wiping face of the slanted or vertical plate in `03_counter_wiping`:
`wipe_whole_surface`, `wipe_red_spot`, `wipe_upper_half`, `wipe_in_order`,
`wipe_all_red`, and `wipe_around`. Import `TASK_TYPES` or their task classes from
`byorobotsim.envs.task.counter_wiping`. The former blue-only and black-only tasks
have been removed.

All tasks use the existing rigid 10 cm `polish_pad` and position control.
There are no force, speed, dwell, or repeated-pass thresholds. Only actual pad
collision contact with the upper face can clean it; hovering, arm contact,
housing contact, the sides, and the underside cannot clean targets. Contact is
sampled every physics tick. A cell clears only when all four corners lie inside
a contacting pad cylinder, with 1 mm axial compliance. A circular spot clears
only when its complete disk, including the rim, fits inside one contacting pad.
This is a geometric contact approximation rather than a material-removal model.

## Tasks

- **Whole surface:** clear the centered black square inset at least 5 cm from
  the plate edges. The square is 52 x 52 cm with 100 cells on layouts01-03.
  Every cell must clear.
- **Red spot:** clear one seeded red disk, with diameter uniform 2-3 cm.
  This retains the original single-red-spot behavior.
- **Upper half:** the entire rectangular face starts black. Clear all cells on
  the uphill half, defined by surface-local X > 0. A thin yellow line marks the
  midpoint. Any robot contact or contacting-pad footprint below X = -0.01 m
  immediately fails, permitting 1 cm of overlap below the midpoint. The lower
  half stays black and does not count toward success. There is no edge inset;
  the complete uphill half must be cleaned. Cells are at most 5 cm per side,
  with a cell boundary exactly at the midpoint.
- **In order:** three seeded disks must clear in **red, blue, black** order.
  Even partial contact with a future disk immediately fails. Touching already
  cleared locations is allowed. Simultaneous contact with the current disk and
  a future disk fails before either can produce success.
- **All red:** clear three seeded red disks in any order. Two blue disks must
  remain untouched. Any partial contact with blue fails, including contact on
  the same tick as clearing the last red goal.
- **Around:** clear every black cell in a square ring surrounding a fixed
  12 x 12 x 8 cm central block. The physical block is aligned with the plate
  and remains fixed on every slope. Whole cells are excluded to leave at least
  6 cm of clean space from the block; the outer ring has at least 5 cm of
  clearance from the plate edges. The block and clean margins are not goals.

In-order and all-red disks share the same radius distribution, uniform 1.5-2.5 cm,
independent of color. Centers are at least 14 cm apart and 6 cm from the plate
edges, allowing the 5 cm-radius pad to reach each target safely. Positions and
radii vary with `reset(seed=...)` and repeat with the same seed.

Forbidden-region checks include actual robot contact points and the complete
contacting-pad footprint, including partial overlaps at the pad rim. The footprint
is the face intersection of the finite cylinder, clipped to the plate, using
1 mm axial compliance and a conservative 128-sided cylinder approximation
(less than 0.02 mm radial excess). Hovering over a forbidden region does not fail.
Failure latches until reset, ends the episode, and yields reward 0. A valid
success ends the episode with reward 1, awarded once. Evaluation reports
`failure_reason` and coverage or spot-count progress.

## Observations and previews

With `allow_privileged_obs=True`, `spot_frame` contains remaining legal goal
world poses as float32 `(N, 7)` arrays in `[x, y, z, qw, qx, qy, qz]` order.
Frame +Z points out of the plate. Cell tasks return uncleared target cells;
all-red returns remaining red disks; in-order returns only the current legal
disk. Completion returns `(0, 7)`. In-order and all-red also expose
`forbidden_frame`: future disks in required order, or the two blue distractors.
These fields use stacked Gymnasium `spaces.Sequence` spaces.

Cleared cells and disks disappear. Reset restores every initial mark and clears
all progress and failure history. Lower-half marks and blue distractors remain
visible. Catalogue and scene-browser previews use the same procedural marks and
fixed obstacle as runtime; a preview seed matches `reset(seed=...)`. Catalogue
previews use seed 0. Workspace-only previews have no marks or block.

All six tasks support layouts01-03 with `style01`. Geometry follows the selected
plate dimensions and orientation, including layout03's vertical face at X = 0.60 m.

```bash
uv run python examples/task/run_03_counter_wiping.py --task wipe_in_order --seed 42 --steps 1
MUJOCO_GL=egl uv run python examples/task/run_03_counter_wiping.py --task wipe_around --layout layout03 --output runs/render/03_counter_wiping/around.png
uv run python examples/task/render_03_counter_wiping.py
uv run python examples/task/render_03_counter_wiping_variants.py --layout layout01 layout02 layout03
uv run python -m tools.catalogue.render_previews --workspace 03_counter_wiping --force
```

The run example defaults to `tool_polish_pad.yaml` and ceiling mount `m1`;
`--robot`, `--mount`, `--layout`, and `--style` select another setup. It holds
initial joint positions. The existing render example demonstrates whole-square
clearing using a free native contact probe. The variants renderer saves initial,
completed, and forbidden-contact images plus `report.json` under
`runs/render/03_counter_wiping/variants/`. It checks native cleaning, physical
block obstruction, failure termination, reset, observation spaces, and one-time
rewards with a controlled probe; arm collisions are disabled for that demonstration.
These examples do not implement an
arm policy or certify arm reachability for the new tasks. Existing robot demo
logs remain historical records of their original tasks.
