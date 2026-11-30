# Rack access and control sequences

Every task in this suite uses only workspace `09_server_rack`. Difficulty: **hard**.

| Task | Instruction |
| --- | --- |
| `open_left_controls_close` | Open the left rack door, then press its green button and press its yellow button and turn its red rocker switch ON, then close its door fully. |
| `open_right_switch_close` | Open the right rack door, then turn its red rocker switch ON, then close its door fully. |
| `open_right_yellow_close` | Open the right rack door, then press its yellow button, then close its door fully. |
| `press_buttons_right_close` | Press the green and yellow buttons in the right rack, then close its door fully. |
| `press_green_left_close` | Open the left rack door, then press its green button, then close its door fully. |

Ordered operations are recorded at every physics tick and cleared on reset. Final poses alone cannot replace the required intermediate operations.

Required controls may be operated in either order after access is available. Easy control tasks start with both rack doors open; hard tasks additionally require the stated door operations.
