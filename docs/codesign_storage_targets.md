# Storage room target annotations

All 15 `storage_assistant` tasks have catalogs in `codesign/targets/05_storage_assistant/`, with 64
grasp/place endpoints in total. Regenerate them with:

```bash
uv run python -m codesign.targets.author_storage
```

These describe the canonical task YAML scenes loaded by the codesign tools.
They do not describe randomized Gym resets: those can change cube sizes, rack
assignments, shelf levels, and which cube must be restocked. Cross-rack swaps
use the YAML rack pair, not the layout-dependent pair selected by the Gym task.
Do not reuse these catalogs as reset-specific task goals.

Sorting includes every cube and its same-color bin. Three-cube tasks use separate
landing positions, spaced 70 mm apart. Swap targets put both cubes on the other
cube's original rack and level, offset to leave room for the original occupant
in isolated endpoint checks. Restocking includes only the requested color's
canonical bin cube and its matching rack's empty level; the other eleven cubes
remain scene obstacles.

Each target uses the existing object-relative TCP format, a downward approach,
and a gripper opening 4 mm wider than the cube. Placement roots sit half a cube
height above the destination surface. Current annotations use the grasp, rack, and bin limits in
[codesign target tolerances](codesign_target_tolerances.md);
regeneration preserves edited tolerances by target ID.

Annotations are `geometry_authored_unverified`. Frame resolution and destination
containment checks do not certify collision-free arm reachability, grasp physics,
transport paths, or full benchmark success.

Resolution checks pass for all 15 tasks, four layouts, and four styles (240
combinations, 1,024 resolved endpoints). The wall mounts in layouts 02 and 03
use the wall's local `+z` face, whose outward normal points into the room.
The previous local `-y` selection incorrectly placed them on its thin edge.

```bash
uv run python -m unittest tests.test_codesign_storage_targets
```

## Physical verification

Run the floating, force-limited Piper gripper checks with:

```bash
MUJOCO_GL=egl uv run python -m codesign.targets.verify \
  --suite storage_assistant --task all --layout layout01 --style style01 \
  --output .log/target_verification/storage_layout01_style01.json
```

The recorded [layout01/style01 report](../codesign/targets/verification/storage_layout01_style01.json)
contains 32 isolated grasp/lift/transfer/release checks: 21 passed the lift check
and 8 passed the complete interaction check. No task passed all its checks.
Small 35 mm cubes failed the required 80 mm lift; several larger cubes lifted
but failed destination containment. These results do not establish whether a
failure is due to the grasp annotation, gripper, or the harness's fixed transfer
path. Failed checks remain in the report, together with catalog hashes.

Storage checks require the full horizontal footprint inside the goal and support
at the correct shelf/floor height; bin checks also enforce the 56 mm interior
height with the benchmark's 1 mm allowance. Each cube is tested independently,
so this does not test accumulated bin contents or a sequential swap. The harness
does not test arm reachability or certify the benchmark's 0.3-second continuous
settling requirement. Other layout/style combinations have geometry verification
only. Current catalogs remain physically unverified.
