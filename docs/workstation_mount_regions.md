# Workstation mount regions

Each `02_workstation_desk` layout has exactly two mount regions:
`robot_mount_1` faces upward on the desktop at desk-local Z = 0.75 m;
`robot_mount_2` faces downward beneath the same footprint at Z = 0.71 m.
The first serves desktop and shelf manipulation; the second provides a suspended
base for drawer and below-desk manipulation.

| Layout | Desk-local center XY (m) | Footprint XY (m) |
| --- | --- | --- |
| 01 | (0.3875, -0.12) | (0.275, 0.34) |
| 02 | (0.66, 0.0) | (0.616, 0.58) |
| 03 | (0.30, -0.05) | (0.30, 0.48) |
| 04 | (0.795, -0.38) | (0.35, 0.54) |

Layout01 follows the area between desktop spawning and the drawer pedestal.
Layout02 uses the right end of the main desk. Layout03 stays left of the low
return table (which begins at X = 0.47 m). Layout04 uses the junction between
the main desktop and its return. Both regions have identical XY bounds, avoiding
rear support rails. Existing object spawn and goal regions are unchanged.
These definitions supersede the older mount descriptions in the workspace README.

Reapply after legacy layout generation, from the main repository:

```bash
uv run python benchmark/byorobotsim/examples/workspace/revise_workstation_mount_pairs.py
```

Evaluation presets that referenced removed tabletop regions or offsets outside
the new regions now use the center of `robot_mount_1`. These are placement
starting points, not newly optimized robot configurations. Full task coverage,
IK feasibility, base footprint clearance, and motion collision checks must be
validated for the chosen robot. Selecting `robot_mount_2` requires a suitable
suspended robot configuration; it is not selected automatically by task.

## Camera coverage

Each layout retains `camera_1`, `camera_2`, and `camera_3`, with `camera_1`
remaining the default. The first two views retain their existing desktop views.
`camera_3` now looks upward from below desktop height, with world Z as its up
vector to avoid camera roll. Layouts 01–03 use the open front/side; layout04
uses the rear/side to avoid occlusion by the drawer fronts.

| Layout | camera_3 position XYZ (m) | Look-at XYZ (m) |
| --- | --- | --- |
| 01 | (-0.50, -1.50, 0.28) | (0.40, 0.0, 0.65) |
| 02 | (-0.90, -0.75, 0.25) | (0.23, -0.15, 0.65) |
| 03 | (-0.65, -1.20, 0.25) | (0.30, -0.05, 0.65) |
| 04 | (-0.65, 0.25, 0.25) | (0.795, -0.38, 0.65) |

Field of view, resolution, and clipping distances are unchanged. Reapply with:

```bash
uv run python benchmark/byorobotsim/examples/workspace/revise_workstation_cameras.py
```

All sixteen compositions were loaded and checked with MuJoCo visibility rays
at a 3×3 grid spanning 90% of the underside mount footprint. All nine points
were inside `camera_3`'s image and unoccluded in every composition. This checks
workspace geometry with the authored initial drawer states; a mounted robot
or moved objects can introduce additional occlusion.
