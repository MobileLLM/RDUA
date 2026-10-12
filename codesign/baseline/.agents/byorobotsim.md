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

## Run a task simulation directly

For controller experiments, instantiate the selected public task class directly
from `byorobotsim`, rather than invoking the repository's evaluation module.
The task object is a Gymnasium environment: call `reset`, produce an action for
the returned observation, and call `step` until the episode ends. Keep this
experiment script and its outputs under the candidate's `experiments/` directory
so they remain separate from the official `eval/` directory.

The task constructors accept the candidate's authored hardware files. The
constructor arguments differ slightly between suites, so use the signature of
the selected class and pass its documented arguments. This example uses the
door-manipulation task and saves camera frames as NumPy arrays:

```python
from pathlib import Path

import numpy as np

from byorobotsim.envs.task.door_manipulation.open_door import OpenDoorTask
from byorobotsim.sim import SimulationConfig
from byorobotsim.sim.gym import RobotGymnasiumConfig


candidate = Path("codesign/baseline/candidates/door_manipulation/layout01__style01/0001")
output_dir = candidate / "experiments" / "open_door"
output_dir.mkdir(parents=True, exist_ok=True)

task = OpenDoorTask(
    robot_path=candidate / "robot.yaml",
    mount_path=candidate / "mount.yaml",
    workspace_layout="layout01",
    workspace_style="style01",
    sim_config=SimulationConfig(headless=True),
    gym_config=RobotGymnasiumConfig(
        enable_visual=True,
        visual_observation_camera_ids=("workspace_camera",),
        control_timestep=0.05,
        max_episode_time_sec=20.0,
    ),
)

try:
    observation, info = task.reset(seed=0)
    for step_index in range(400):
        # Replace this sample with the candidate controller's action.
        action = task.action_space.sample()
        observation, reward, terminated, truncated, info = task.step(action)

        # render() returns an H x W x 3 uint8 RGB frame when visual rendering is enabled.
        frame = task.render()
        if frame is not None and step_index % 10 == 0:
            np.save(output_dir / f"frame_{step_index:04d}.npy", frame)
        if terminated or truncated:
            break
finally:
    task.close()
```

Use the workspace document's `main_camera_id` (for example,
`workspace_camera`) in `visual_observation_camera_ids`; inspect the public
`task.workspace.rendering` value if the camera ID is not known. The observation
contains `camera_rgb` when visual observations are enabled, and `render()`
returns the latest RGB frame for visual inspection. A task's `action_space`
shows the required dictionary keys and action dimensions; a controller should
return an action matching that space instead of calling `sample()`.

This loop deliberately does not import `evaluation`, call `evaluate_task()`, or
write under `eval/`. The `reward`, `terminated`, and `truncated` values are
available for debugging the episode loop, but they are not an evaluation
report. Call `task.close()` in `finally` so simulator resources are released
even when a controller or rendering step raises an exception.
