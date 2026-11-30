# Open incubator labware transfers

Suite `suite07-medium-2` uses only workspace `07_laboratory`. Difficulty: **medium**. Tasks: **6**.

- `move_glass_s2_to_tray`
- `move_glass_tray_to_s1`
- `move_tube_r2_to_s1`
- `move_tube_r2_to_r6`
- `move_tube_s1_to_r1`
- `move_tube_s2_to_r3`

Task YAML declares initial articulation states and reusable scenario objects. Ordered tasks sample every physics tick, require the intermediate state, reject operations performed before access is established, and clear their history on reset. A successful episode awards one sparse reward.

Shared assets and private evaluators live in the first suite for this workspace. Other suites reference them explicitly.

Refresh every compatible layout and camera with:

```sh
uv run python -m tools.catalogue.render_previews --workspace 07_laboratory
```

`move_tube_r2_to_r6` starts in rack hole 02 and requires the tube upright, seated through hole 06, supported by the rack, stationary, and released. Other holes and hovering do not qualify.
