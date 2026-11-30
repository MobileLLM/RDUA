# Repository Guidelines

## Project Structure & Module Organization

`byorobotsim/sim/` contains the reusable simulation core. Engine-neutral models live in
`byorobotsim/sim/core/`, shared contracts in `byorobotsim/sim/backends/base/`, and backend
implementations in `byorobotsim/sim/backends/mujoco/` and `byorobotsim/sim/backends/sapien/`. Keep
backend-specific dependencies isolated from the engine-neutral layers.

Tests are in `tests/`. Example programs and JSON specifications belong in
`examples/`; schemas are stored in `byorobotsim/schemas/`.

Before authoring or editing a Gym environment, whether a task or a workspace,
read and follow `docs/robot_task_environments.md`.

## Build, Test, and Development Commands

- `uv sync` creates or updates the Python 3.11 environment from `uv.lock`.
- `uv run python -m unittest discover -s tests -p 'test_*.py'` runs the full test
  suite.
- `uv run python -m unittest tests.test_sim_extraction` runs one test module.
- `uv run python examples/robot/example.py` runs the robot simulation example.

This project is not packaged for distribution (`tool.uv.package = false`), so
there is no separate build step.

## Coding Style & Naming Conventions

Use four-space indentation, type annotations, and `from __future__ import
annotations` in new Python modules. Follow existing Python conventions:
`snake_case` for functions, modules, and variables; `PascalCase` for classes;
and `UPPER_SNAKE_CASE` for constants. Keep backend-specific imports inside their
backend packages. No formatter or linter is configured, so match nearby code and
keep imports grouped and readable.

Write readable, well-structured code. Add a concise standard comment or
docstring to every function and method describing its purpose. Group related
lines and functions or methods together to make the flow easy to follow; add
comments for non-straightforward processing when they clarify the intent, but
avoid commenting obvious code.

Keep short function declarations, calls, and collection literals on one line
when they fit comfortably and remain readable. Do not expand them into a
one-argument-or-item-per-line parenthesized layout solely for formatting;
reserve multiline layouts for content that is genuinely long or clearer when
grouped across lines.

Keep private helpers local to their caller when they are used only once; define
them immediately before the invocation. Use module-level private helpers only
when they are shared by multiple functions.

## Testing Guidelines

Tests use `unittest` classes and assertions, with files named `test_<topic>.py`
and methods named `test_<behavior>`. Do not write new tests unless explicitly
requested. When tests are explicitly requested, add regression tests for
behavior changes and boundary tests when modifying backend or layer contracts.
Prefer headless, deterministic simulations; account for optional Vulkan
rendering support.

## Commit & Pull Request Guidelines

History generally uses short, imperative subjects with prefixes such as `feat:`,
`refactor:`, `chore:`, and `style:`. Follow that pattern and keep each commit
focused. Pull requests should explain the behavior and architectural impact,
list tests run, link relevant issues, and include screenshots or rendered output
for web or simulation-visual changes.

## Configuration & Assets

Do not commit secrets or local environment files. When changing persisted robot
or workspace formats, update the matching JSON schema and examples together.

## Workspace and Task Catalogue Previews

Whenever editing or adding a workspace or task, render and refresh its MuJoCo
camera previews before finishing. The web catalogue in `tools/catalogue/` reads
these images directly. Run from the repository root:

```sh
uv run python -m tools.catalogue.render_previews --workspace 01_door
```

Replace `01_door` with the affected workspace package or logical workspace type.
A workspace edit requires refreshing every compatible layout/style combination
and all tasks using that workspace. For a task-only edit, add `--task <task_id>`
to refresh only that task across its compatible combinations. Use `--force` when
refreshing after external changes that the source cache cannot detect. Run the
command without filters to refresh the complete library.

Render every authored camera. Save workspace images under
`byorobotsim/envs/workspace/<workspace_id>/preview/L01_S01_<camera_id>.png`
and task images under
`byorobotsim/envs/task/<suite_id>/preview/L01_S01_<task_id>_<camera_id>.png`.
Layout and style numbers must match the selected source documents. Task previews
must include scenario objects and authored initial articulation states. Keep the
generated PNGs with the environment changes; transient Viser HTML and render
manifests belong in the ignored `runs/catalogue/` cache. If rendering fails,
report the failed scene and the reason instead of claiming previews are current.

## Documentation

When authoring or updating Markdown documentation, provide both English and
Chinese versions. Keep the English filename unchanged and add `-zh` before the
`.md` extension for the Chinese version (for example, `guide.md` and
`guide-zh.md`). Keep both versions synchronized.
