# Incubator door operations

Suite `suite07-easy-1` uses only workspace `07_laboratory`. Difficulty: **easy**. Tasks: **2**.

- `close_incubator`
- `open_incubator`

Task YAML declares initial articulation states and reusable scenario objects. Ordered tasks sample every physics tick, require the intermediate state, reject operations performed before access is established, and clear their history on reset. A successful episode awards one sparse reward.

Shared assets and private evaluators live in the first suite for this workspace. Other suites reference them explicitly.

Refresh every compatible layout and camera with:

```sh
uv run python -m tools.catalogue.render_previews --workspace 07_laboratory
```
