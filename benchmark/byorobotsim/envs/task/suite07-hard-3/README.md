# Ordered laboratory workflows

Suite `suite07-hard-3` uses only workspace `07_laboratory`. Difficulty: **hard**. Tasks: **5**.

- `move_tube_r1_via_r5_to_r6`
- `open_incubator_move_glass_to_tray`
- `open_load_glass_close_incubator`
- `open_unload_tube_r4_close_incubator`
- `put_tube_r4_in_incubator_close`

Task YAML declares initial articulation states and reusable scenario objects. Ordered tasks sample every physics tick, require the intermediate state, reject operations performed before access is established, and clear their history on reset. A successful episode awards one sparse reward.

Shared assets and private evaluators live in the first suite for this workspace. Other suites reference them explicitly.

Refresh every compatible layout and camera with:

```sh
uv run python -m tools.catalogue.render_previews --workspace 07_laboratory
```
