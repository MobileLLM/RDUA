# Full Shelf Coordination

Workspace: `06_parallel_shelves`. Difficulty: **hard**. Suite number: **3**.

Combine transfers, swaps, sorting, and gathering across both racks and all three shelf levels.

Each task checks the complete can footprint, upright orientation, support contact, release, and settled velocity. Success earns a sparse reward once per reset. Shared assets and physical evaluators live in `suite06-medium-1`.

- `move_blue_can_to_right_level_1_shelf`: Move blue to right level 1, green to right level 2, and red to right level 3.
- `swap_red_and_blue_cans`: Swap the red and blue cans onto their matching marks across the racks; keep green on its mark.
- `move_all_cans_to_red_rack`: Move all three cans onto the left rack where the red can initially rests.
- `distribute_cans_across_both_racks`: Move red to right level 1, blue to left level 2, and green to right level 3.
- `reverse_cans_across_rack_levels`: Reverse the can heights while transferring all three from the right rack to the left rack.
- `sort_cans_on_opposite_rack`: Sort red, blue, and green onto right levels 1, 2, and 3 after collecting them from all left levels.
- `exchange_cans_between_alternating_shelves`: Transfer each can to the opposite rack and rotate its shelf level: red to right 2, blue to left 3, green to right 1.

Validate: `uv run python examples/task/validate_06_parallel_shelves.py --engine mujoco`.
