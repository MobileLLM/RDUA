# Button and slot door sequences

Every task in this suite uses only workspace `10_two_chambers`. Difficulty: **medium**.

| Task | Instruction |
| --- | --- |
| `close_right_slot_door` | Press and release blue button, then close the right slot door. |
| `open_left_slot_door` | Press and release red button, then open the left slot door. |
| `press_black_cycle_left_slot` | Press and release black button, then open the left slot door, then close the left slot door. |
| `press_buttons_by_cable_sequence` | Press and release red cable button, then blue cable button, then black cable button, then close the left slot door, then close the right slot door. |
| `press_cap_sequence_open_both` | Press and release blue button, then red button, then black button, then open the left slot door, then open the right slot door. |

Ordered operations are recorded at every physics tick and cleared on reset. Final poses alone cannot replace the required intermediate operations. Cassette placement requires stable support, release from the robot, the correct slot, and the requested orientation.
