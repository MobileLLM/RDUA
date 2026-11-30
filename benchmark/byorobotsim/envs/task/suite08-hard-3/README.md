# Ordered machine tending workflows

Suite `suite08-hard-3` uses only workspace `08_machine_tending`. Difficulty: **hard**. Tasks: **5**.

- `load_blue_middle_drawer_close`
- `open_bottom_drawer_load_black_close`
- `open_bottom_drawer_load_green`
- `open_second_drawer_swap_close`
- `open_top_drawer_unload_red_close`

Task YAML declares initial articulation states and reusable scenario objects. Ordered tasks sample every physics tick, require the intermediate state, reject operations performed before access is established, and clear their history on reset. A successful episode awards one sparse reward.

Shared assets and private evaluators live in the first suite for this workspace. Other suites reference them explicitly.

Refresh every compatible layout and camera with:

```sh
uv run python -m tools.catalogue.render_previews --workspace 08_machine_tending
```
