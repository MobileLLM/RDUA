# Button colors and sequences

Every task in this suite uses only workspace `10_two_chambers`. Difficulty: **easy**.

| Task | Instruction |
| --- | --- |
| `press_buttons_by_cap_sequence` | Press the blue button, then the red button, then the black button. |
| `press_red_button` | Press the red button. |
| `press_red_cable_button` | Press the button connected to the red cable. |
| `press_black_then_black_cable` | Press the black cap, then the button connected to the black cable. |
| `press_middle_button` | Press the button physically between the other two. |

Each press requires release. Wrong, simultaneous, or extra presses fail until reset. Cable targets resolve from the composed harness metadata; the middle button resolves from layout geometry, including rotated layouts.
