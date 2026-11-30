# Open drawer battery handling

Suite `suite08-medium-2` uses only workspace `08_machine_tending`. Difficulty: **medium**. Tasks: **5**.

- `move_blue_battery_to_middle_rack`
- `move_green_battery_to_bottom_drawer`
- `move_red_battery_to_bottom_rack`
- `push_red_battery`
- `switch_red_green_battery`

Task YAML declares initial articulation states and reusable scenario objects. Ordered tasks sample every physics tick, require the intermediate state, reject operations performed before access is established, and clear their history on reset. A successful episode awards one sparse reward.

Shared assets and private evaluators live in the first suite for this workspace. Other suites reference them explicitly.

Refresh every compatible layout and camera with:

```sh
uv run python -m tools.catalogue.render_previews --workspace 08_machine_tending
```
