# Button access and cassette loading

Every task in this suite uses only workspace `10_two_chambers`. Difficulty: **hard**.

| Task | Instruction |
| --- | --- |
| `load_both_cassette_slots` | Press and release blue button, then black button, then open the left slot door, then seat and release cassette a in the left slot, then close the left slot door, then open the right slot door, then seat and release cassette b in the right slot, then close the right slot door. |
| `place_cassette_blue_up` | Press and release red button, then open the left slot door, then seat and release cassette in the left slot blue side up, then close the left slot door. |
| `press_blue_load_left_slot` | Press and release blue button, then open the left slot door, then seat and release cassette in the left slot, then close the left slot door. |
| `press_cable_load_right_blue_up` | Press and release red cable button, then black cable button, then open the right slot door, then seat and release cassette in the right slot blue side up, then close the right slot door. |
| `press_red_load_right_slot` | Press and release red button, then open the right slot door, then seat and release cassette in the right slot, then close the right slot door. |

Ordered operations are recorded at every physics tick and cleared on reset. Final poses alone cannot replace the required intermediate operations. Cassette placement requires stable support, release from the robot, the correct slot, and the requested orientation.
