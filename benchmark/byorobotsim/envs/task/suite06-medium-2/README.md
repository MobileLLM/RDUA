# Level 2 Shelf Transfers

Workspace: `06_parallel_shelves`. Difficulty: **medium**. Suite number: **2**.

All cans start and finish on level 2 of the left or right shelves.

Each task checks the complete can footprint, upright orientation, support contact, release, and settled velocity. Success earns a sparse reward once per reset. Shared assets and physical evaluators live in `suite06-medium-1`.

- `move_red_can_to_right_level_2_shelf`: Move the red can from left shelf level 2 to right shelf level 2.
- `move_blue_can_to_left_level_2_shelf`: Move the blue can from right shelf level 2 to left shelf level 2.
- `swap_cans_across_level_2_shelves`: Exchange red and blue across the level 2 shelves while placing green in the left rear slot.
- `arrange_cans_on_right_level_2_shelf`: Arrange red, green, and blue from front to rear on right shelf level 2.
- `put_green_can_between_red_and_blue`: Put the green can into the middle slot between red and blue on left shelf level 2.

Validate: `uv run python examples/task/validate_06_parallel_shelves.py --engine mujoco`.
