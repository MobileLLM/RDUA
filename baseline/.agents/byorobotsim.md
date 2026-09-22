# Inspect the installed byorobotsim library

Run examples from the repository root with `uv run python`. Read current data
from the pinned installation; do not copy a simulator reference tree into this
repository. These are design-time inspection APIs, not controller inputs.

## Schemas, workspace DSLs, and modules

Import the public helpers from `byorobotsim.envs`:

| Call | Result |
| --- | --- |
| `view_dsl_schema(type)` | Complete installed schema as YAML text (`str`). Supported types: `"robot"`, `"mount"`, `"workspace_layout"`, `"workspace_style"`. Unknown types raise `ValueError`. |
| `view_workspace_dsl(workspace_id, layout, style)` | `dict[str, str]` with `"layout"` and `"style"` containing the full authored YAML. |
| `list_available_modules()` | Dictionary keyed by module type (`arm`, `joint`, `gripper`), with descriptions and profile metadata. |

```python
import json

from byorobotsim.envs import (
    list_available_modules,
    view_dsl_schema,
    view_workspace_dsl,
)

print(view_dsl_schema("robot"))
print(view_dsl_schema("mount"))
print(json.dumps(list_available_modules(), indent=4))

# Replace with the workspace and fixed layout/style selected for this run.
documents = view_workspace_dsl("room_with_door", "layout01", "style01")
print(documents["layout"])
print(documents["style"])
```

Workspace IDs accept the package directory name (for example
`01_room_with_door`) or its unnumbered name (`room_with_door`). Layout and style
accept a declared document ID, filename stem, or filename. Unknown, ambiguous,
or path-like identifiers raise `ValueError`; lookup errors include available
choices. Use the selected suite's workspace type, not the suite name.

Workspace inspection returns separate authored layout/style documents, not a
built scene. Asset references retain their meaning relative to the original
package documents. Do not pass detached copies as replacement scene inputs.

Module entries include `description` and `profiles`. Arms have configurable
geometry, an empty profile list, and `cube_size_m`. Joint profiles include `id`,
`description`, `size_units`, `size_m`, `mass_kg`, `motorized`, `rated_torque_nm`,
and `max_torque_nm`. Gripper profiles include `id`, `description`, `mechanism`,
`jaw_count`, `jaw_stroke_m`, `opening_range_m`, `mass_kg`, and `max_force_n`
(which can be `None`). An empty gripper profile list means no profiles were
found in the installed manifests. Use schemas for connection/mount constraints;
this descriptive catalog does not validate a design or provide costs.

## Suites and task declarations

Discover suite membership through the public registry. Read only its public
metadata; do not inspect or instantiate task evaluator implementations.

```python
from byorobotsim.envs.task.registry import TASK_REGISTRY, list_task_suites

print(list_task_suites())
print([task.TASK_ID for task in TASK_REGISTRY["door_manipulation"]])
```

The evaluation API resolves the suite's tasks and chosen workspace document IDs:

```sh
uv run python -m evaluation --describe-suite --suite door_manipulation --layout layout01 --style style01
```