# Target pose tolerances

The suite-organized target catalogs use the following initial tuning.
Each target stores its own `position_error_tol` in metres and
`orientation_error_tol` in radians; degrees below are for readability.

| Interaction | Position | Orientation |
| --- | --- | --- |
| Most object grasps, including cubes | 1 cm | 15° |
| Small eraser grasp | 0.8 cm | 10° |
| Drawer handle endpoints | 0.8 cm | 10° |
| Desk placement | 8 cm | 45° |
| Shelf placement | 8 cm | 20° |
| Drawer and rack placement | 8 cm | 20° |
| Cube placement in bins | 8 cm | 60° |
| Bottle release above trash | 8 cm | 90° |
| Lamp switch endpoints | 0.5 cm | 0.05 rad (2.86°) |

General placement targets allow 8 cm of position error. New pantry bowl-stack,
wardrobe hanger, and laboratory socket placements instead use 3 mm and 5°
limits. Test-tube grasps use 5 mm and 10°; appliance controls use 2 mm and
0.05 rad. Orientation limits remain
interaction-specific, with tighter limits for shelves, racks, and drawers. Grasps
allow moderate deviations while switches retain precise contact targets.

These are heuristic endpoint IK tolerances, not experimentally verified grasp
or placement success bounds. Position uses Euclidean distance and orientation
uses the shortest rotation angle, equally in every direction. Both limits must
be met, and collision and gripper compatibility checks still apply. In particular,
relaxed orientation does not verify object support or containment after release.

Edit individual catalog entries to tune a task further. All authoring scripts
preserve existing tolerances by target ID. Missing fields still fall back to
0.005 m and 0.05 rad.
