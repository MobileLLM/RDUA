# Drawer operations and cycles

Suite `suite08-easy-1` uses only workspace `08_machine_tending`. Difficulty: **easy**. Tasks: **5**.

- `close_bottom_drawer`
- `close_open_middle_drawer`
- `open_close_second_from_top_drawer`
- `open_bottom_drawer`
- `open_top_drawer`

Task YAML declares initial articulation states and reusable scenario objects. Ordered tasks sample every physics tick, require the intermediate state, reject operations performed before access is established, and clear their history on reset. A successful episode awards one sparse reward.

Shared assets and private evaluators live in the first suite for this workspace. Other suites reference them explicitly.

Refresh every compatible layout and camera with:

```sh
uv run python -m tools.catalogue.render_previews --workspace 08_machine_tending
```
