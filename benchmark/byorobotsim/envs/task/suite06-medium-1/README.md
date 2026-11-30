# Left Shelf Manipulation

Workspace: `06_parallel_shelves`. Difficulty: **medium**. Suite number: **1**.

All cans start and finish on the left shelf.

Each task checks the complete can footprint, upright orientation, support contact, release, and settled velocity. Success earns a sparse reward once per reset. Shared assets and physical evaluators live in `suite06-medium-1`.

- `move_red_can_to_left_level_1_shelf`: Move the red can from left shelf level 3 to left shelf level 1.
- `move_green_can_to_left_level_2_shelf`: Move the green can from left shelf level 3 to left shelf level 2.
- `move_blue_can_to_left_level_3_shelf`: Move the blue can from left shelf level 1 to left shelf level 3.
- `gather_cans_on_left_level_2_shelf`: Arrange the red, blue, and green cans from front to rear on left shelf level 2.
- `sort_cans_across_left_shelf_levels`: Place red on left level 1, green on left level 2, and blue on left level 3.

Validate: `uv run python examples/task/validate_06_parallel_shelves.py --engine mujoco`.
