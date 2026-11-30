# BYORobotSim

[中文安装说明](README-zh.md)

BYORobotSim—Build Your Own Robot—is a modular robotics toolkit for
composing robots from simple building blocks and running them in reusable
workspace task environments.
Robot topology, physical resolution, workspace composition, and task logic are
kept engine-neutral; MuJoCo is the default physics backend and SAPIEN is also
supported.

The active library contains ten workspaces and 20 task suites with 92 tasks.
Task folders use `suiteNN-<difficulty>-<number>`; each suite uses one workspace,
and a workspace may support multiple suites. Workspaces 01–04 have one easy
suite each; workspace 05 has one medium suite; workspaces 06–10 have three suites
each. Browse suites, instructions, camera previews, and saved robot samples with `uv run python -m tools.catalogue`.
See [task suite conventions](docs/robot_task_environments.md) for metadata and
imports. Previous environments remain in Git-ignored `_untracked/old_tasks/`;
legacy execution examples below may refer to that archive. Mount bindings select
atomic frames with `mount`, as shown in `examples/workspace/door.mount.yaml`.

The project provides:

- a constrained voxel robot format built from `arm` and revolute `joint` blocks;
- reusable workspace layouts whose geometry can be paired with compatible visual styles;
- YAML documents and schemas for robots, workspace layouts, workspace styles, and tasks;
- MuJoCo and SAPIEN runtime backends with a shared Gymnasium interface;
- camera observations and MP4 recording helpers

For the detailed simulator data model and runtime contract, see
[byorobotsim/sim/README.md](byorobotsim/sim/README.md).

## Installation

### Requirements

- Python 3.11–3.14
- [uv](https://docs.astral.sh/uv/)
- A supported MuJoCo graphics setup for interactive viewing. Headless MuJoCo
  runs use EGL in the bundled robot example.
- A Vulkan-capable render device only when using SAPIEN rendering, camera
  capture, or its interactive viewer. SAPIEN can run headless CPU physics
  without Vulkan rendering.

### Install in another project

The distribution and Python package are both named `byorobotsim`. Runtime APIs
live under `byorobotsim.sim`, and bundled environments live under
`byorobotsim.envs`. From the consuming project, use the path to the supplied
`benchmark/` directory, which contains this package's `pyproject.toml`:

```bash
uv add /path/to/benchmark
```

Use an editable installation to pick up source changes:

```bash
uv add --editable /path/to/benchmark
```

Projects using pip can install the same local source inside their virtual environment:

```bash
python -m pip install /path/to/benchmark
# Editable local development:
python -m pip install -e /path/to/benchmark
```

Verify the installation from the consuming project:

```bash
uv run python -c "from byorobotsim.embodiment_data import embodiment_root; print(embodiment_root())"
```

### Set up the supplied assets

The Python package includes task definitions, schemas, and workspace-local
objects and textures. Extract the supplied embodiment bundle into
`byorobotsim/embodiments/` inside `benchmark/`. This Git-ignored directory
should contain `arms/franka-panda/`, `arms/armbot/`, and `grippers/piper_hand/`.
For a wheel installation or a bundle stored elsewhere, set
`BYOROBOTSIM_EMBODIMENTS_DIR` to the directory containing `arms/` and
`grippers/` before launching Python. The optional UR5 experiment requires its own
`arms/ur5-wsg/` assets. The bundled benchmark tasks use workspace-local assets.
Authoring tools that browse separate asset libraries expect local files under
`assets/textures/` and `assets/objects/normalized/`.

Develop the benchmark from the supplement root with Python 3.13:

```bash
uv sync --locked
MUJOCO_GL=egl uv run --locked python -m unittest discover -s tests -p 'test_coding_*.py'
```

### Backend notes

MuJoCo is the default and the best first backend to try. For a non-interactive
run, pass `--headless` to an example. The robot example selects `MUJOCO_GL=egl`
when headless and `MUJOCO_GL=glfw` when interactive, before importing
`byorobotsim.sim`.

Select SAPIEN explicitly with `--engine sapien` for robot examples or
`--backend sapien` for the tabletop task. Use `--headless` unless the machine
has working Vulkan rendering support.

## Project Structure

```text
benchmark/
├── assets/                       optional local texture and normalized-object libraries
├── byorobotsim/                  installable Python package and bundled runtime data
│   ├── embodiments/              supplied arm and gripper geometry (Git-ignored)
│   ├── envs/                     persisted simulation documents and task implementations
│   │   ├── robot/                voxel robot YAML specifications
│   │   ├── setup/                robot-instance and mount documents for demos
│   │   ├── task/                 task-suite YAML ground truth and Python classes
│   │   └── workspace/            workspace packages with local assets and compositions
│   ├── schemas/                  YAML-formatted JSON Schemas for persisted documents
│   └── sim/                      reusable simulation implementation
│       ├── core/                 engine-neutral robot, workspace, and mount models
│       ├── engines/              MuJoCo, SAPIEN, and shared runtime contracts
│       ├── gym/                  Gymnasium environments and video recorder
│       └── rendering/            static topology and robot inspection helpers
├── docs/                         authoring conventions and controller/editor documentation
│   └── robot_task_environments.md workspace-package and task-suite conventions
├── examples/
│   ├── robot/                    robot simulation and visualization programs
│   ├── demo/                     runnable tabletop, door, and point-reach task programs
│   ├── viewer/                   object, workspace, and task-scene inspection programs
│   └── workspace/                workspace rendering examples
├── scripts/                      local asset utilities and editor launcher
├── tools/workspace_editor/       workspace editor documentation and tooling
├── tests/                        deterministic unittest suite
├── runs/                         generated recordings and other local outputs
├── pyproject.toml                Python dependencies and project metadata
└── uv.lock                       locked dependency versions
```

`_archives/` contains historical material and is not part of the active
implementation.

### Authoring and runtime flow

Author the reusable scene first, then describe a task against its stable
interface. At evaluation time, compose the selected workspace, task scenario,
robot, and mount; the task class evaluates each control step:

```text
workspace layout + style ──> Workspace ───────────┐
task YAML scenario ────────────────────────────────┤
robot YAML + mount YAML ──> CompositeRobot ────────┼──> composed scene
task Python class + controller ───────────────────┘       │
                                                          v
                                               step, observe, evaluate
```

1. **Workspace DSL (`layoutNN.yaml` + `styleNN.yaml`)**: the layout defines the
   physical world (`layout`, `groups`, and `fixtures`), robot attachment frames
   (`mounts`), named spawn/goal volumes (`regions`), and cameras. Fixtures
   carry geometry and poses, may reference articulated mesh assets, and may be
   rigidly parented to an entity or link. The style maps layout `style_key`
   values to appearance/assets, and may define lighting and style-specific
   mount or region overrides. The layout owns physical arrangement; the style
   supplies appearance and asset variants.
2. **Task DSL (`<task_id>.yaml`)**: the manifest names its `workspace_type`,
   canonical instruction and paraphrases, optional metadata, task-to-workspace
   `region_bindings`, optional extended-observation descriptions, and
   `scenario`. The scenario lists task objects, workspace objects to omit,
   and initial articulation states keyed by entity ID. It describes scene
   ground truth, not task behavior, and does not select a specific layout or
   style.
3. **Task behavior (`<task_id>.py`)**: a `RobotTaskGymnasium` subclass defines
   task observations and evaluates reward, success, and failure. Keeping this
   separate from YAML lets one scenario compose with compatible workspace
   variants.
4. **Robot and mount**: the robot YAML describes a connected modular-block
   tree; the mount YAML binds its base to a workspace mount frame. An `arm`
   uses positive integer cube counts in `size_units` (10 cm grid pitch), while
   each `joint` selects a motor profile. The runtime resolves these documents
   into a `CompositeRobot`.
5. **Compose and evaluate**: select compatible layout/style documents, load
   the task scenario, place the mounted robot, and run a controller against
   the task environment. Each action interval produces observations and task
   evaluation; success, failure, or the episode limit ends the run.

The workspace DSL describes where things are and how they look; the task DSL
describes which task objects and initial states are present; Python defines
progress and completion; robot and mount documents define the robot and its
attachment.

At runtime, callers may select a layout, a style, both, or neither. Missing
selections are sampled from compatible documents, optionally with a seed. A
style is compatible with a layout only when it defines every `style_key` the
layout uses.

Schemas validate the YAML files when they are loaded:

- [byorobotsim/schemas/robot.embodiment.schema.yaml](byorobotsim/schemas/robot.embodiment.schema.yaml) — modular robot embodiment schema `6.0`
- [byorobotsim/schemas/workspace.layout.schema.yaml](byorobotsim/schemas/workspace.layout.schema.yaml) —
  reusable physical layout schema `2.0`
- [byorobotsim/schemas/workspace.style.schema.yaml](byorobotsim/schemas/workspace.style.schema.yaml) —
  reusable visual style schema `2.0`
- [byorobotsim/schemas/task.schema.yaml](byorobotsim/schemas/task.schema.yaml) — robot-agnostic task schema `3.0`
- [byorobotsim/schemas/robot.mount.schema.yaml](byorobotsim/schemas/robot.mount.schema.yaml) — robot instance and mount schema `1.0`

## Quick Start

Run all commands below from the repository root after completing both
installation steps.

### Inspect objects, workspaces, and task scenes

The viewer programs provide a quick way to inspect the authored assets before
running a simulation. The unified scene viewer always opens a fullscreen terminal browser and
interactive MuJoCo previews.

```bash
# List normalized object assets, then open one by its displayed ID.
uv run python examples/viewer/view_objects.py --engine mujoco --list
uv run python examples/viewer/view_objects.py --engine mujoco --object <asset-id>

# Preview a layout/style composition. Mounts show RGB XYZ frames;
# green patches mark object-spawn regions.
uv run python examples/viewer/view_scene.py --workspace 01_door \
    --layout layout01 --style style01

# Preview a task's composed workspace and scenario objects.
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 \
    --task open_door

# Open a Textual browser and switch task/workspace/layout/style without
# leaving the terminal. The selected MuJoCo window is replaced on activation.
uv run python examples/viewer/view_scene.py
# The same browser can start in workspace mode.
uv run python examples/viewer/view_scene.py --workspace 01_door
```

`view_objects.py` also supports `--engine sapien`. Use `--filter <text>` with
`--list` to narrow the object catalog. In `view_scene.py`, use
the cascading selectors to choose a task suite and task or a workspace, then
choose a compatible layout and style. Activate the selection with the button
or `Ctrl+Enter`; the current MuJoCo preview closes before the new one opens.

### Robot-only simulation

The robot example loads `byorobotsim/envs/robot/tabletop_arm_6dof.yaml`, resolves it into a
physical articulation, and commands random normalized joint targets.

```bash
# Interactive MuJoCo viewer for 10 seconds.
uv run python examples/robot/example.py --engine mujoco

# Headless MuJoCo rollout, useful on CI or remote machines.
uv run python examples/robot/example.py --engine mujoco --headless --duration 5 --seed 0

# Headless SAPIEN physics.
uv run python examples/robot/example.py --engine sapien --headless --duration 5
```

The final joint position, velocity, and torque are printed to the terminal.
Useful pre-physics inspection commands are:

```bash
uv run python examples/robot/visualize_voxel.py
uv run python examples/robot/visualize_robot.py
```

### Tabletop tasks

The robosuite tabletop launcher places the six-degree-of-freedom robot on a
table and runs one selected task. The available task IDs are `cube_lift` and
`cube_stack`. It records the overview and wrist cameras to MP4 files and accepts
`--task` to select the task.

```bash
# Run a short headless robosuite rollout.
uv run python examples/demo/robosuite.py --task cube_lift --headless --steps 100

# Run cube_stack with SAPIEN headless physics.
uv run python examples/demo/robosuite.py --task cube_stack --backend sapien --headless --steps 100
```

Set a different recording location with `--record-dir`:

```bash
uv run python examples/demo/robosuite.py \
  --task cube_stack --headless --steps 100 --record-dir runs/tabletop/stack_trial_001
```

The example samples random valid actions, so it demonstrates scene loading,
task-specific observations, and recording rather than a trained policy. Each
task determines its own success condition.

### Select a workspace layout and style

Use the door-manipulation task viewer to compose the same task with different
room layouts and visual styles. This static preview shows the authored scene,
scenario objects, and robot mount frames without requiring a robot setup that
fits every layout.

```bash
# Preview the baseline room and door treatment.
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 \
    --task open_door --layout layout01 --style style01

# Preview the same task in a different room layout and door style.
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 \
    --task open_door --layout layout02 --style style01
```

The terminal browser always opens; activate a selection to open its fullscreen
interactive preview. The reference-controller demo remains
available for its validated `L1_S1` robot setup:
`uv run python examples/demo/door_manipulation.py --task open --headless`.

## Creating a New Task

A scene task combines a robot YAML document, a typed workspace library with
compatible layout and style documents, a task manifest that joins them, and a
Python environment class that provides task-specific behavior.

For the current package layout, naming conventions, composed workspace
documents, and task ground-truth rules, see
[Robot task environments](docs/robot_task_environments.md). Use that guide when
composing a new environment under `byorobotsim/envs/`.

### 1. Add or choose a robot

Place robot documents in `byorobotsim/envs/robot/<robot_id>.yaml`. Start from
[`byorobotsim/envs/robot/tabletop_arm_6dof.yaml`](byorobotsim/envs/robot/tabletop_arm_6dof.yaml) or
[`byorobotsim/envs/robot/kitchen_arm_6dof.yaml`](byorobotsim/envs/robot/kitchen_arm_6dof.yaml).

Robots are intentionally constrained:

- use only `arm` and `joint` modules;
- set `schema_version` to `6.0`, `grid_unit` to `0.01`, and use a connected
  tree of `connections`;
- express arm cube counts as positive integers in `size_units`; set optional
  `size` to the fixed cube edge of 10 centimetres;
- select a `cybergear` or `robstride03` joint `profile` and its
  `rotation_face`; profile dimensions, masses, rated torques, and simulation
  torque caps live in `byorobotsim/sim/core/physics_defaults.json`;
  and
- do not override CyberGear controller gains, damping, or torque limits. ArmBot
  mass properties and shared CyberGear controller settings live in
  `byorobotsim/embodiments/arms/armbot/manifest.json`.

### 2. Add a workspace

Give the workspace type separate layout and style directories:

```text
byorobotsim/envs/workspace/my_workspace/
├── layouts/
│   └── layout01.yaml
└── styles/
    └── style01.yaml
```

The layout owns physical structure and stable task interfaces. For example,
`layouts/layout01.yaml` can define a work surface plus regions for a robot and
a task object:

```yaml
schema_version: '2.0'
id: my_workspace.layout01
description: My task workspace layout.
workspace_type: my_workspace
layout:
  ground:
    id: ground
    style_key: ground
    size_m: [4.0, 4.0, 0.1]
    pose:
      position_m: [0.0, 0.0, -0.05]
fixture_slots:
- id: work_surface
  type: box
  style_key: work_surface
  size_m: [1.6, 0.9, 0.1]
  mount:
    kind: surface
    target: ground
    surface: '+z'
    offset_m: [0.0, 0.0, 0.7]
mounts:
- id: primary_table_mount
  target: work_surface
  position_m: [-0.6, 0.0, 0.05]
  quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
regions:
- id: object_start
  kind: surface
  target: work_surface
  surface: '+z'
  position_uv_m: [0.2, 0.0]
  size_m: [0.2, 0.2]
  allows: [object_spawn]
```

The paired `styles/style01.yaml` defines every semantic `style_key` used by the
layout while remaining free to change appearance and lighting:

```yaml
schema_version: '2.0'
id: my_workspace.style01
description: Warm wood styling for the task workspace.
workspace_type: my_workspace
styles:
  ground:
    color_rgba: [0.18, 0.22, 0.28, 1.0]
  work_surface:
    color_rgba: [0.48, 0.28, 0.14, 1.0]
    texture:
      path: ../../../../../assets/textures/wood/029.png
      repeat: [2, 1]
lighting:
  ambient: [0.1, 0.115, 0.14]
```

Texture and asset paths are relative to the style file. A style can assign an
`asset.path` to an `asset` fixture slot instead of a primitive appearance. Point
normalized assets at their directory; the resolver selects `model.xml` for
MuJoCo and `model.urdf` for SAPIEN. See
[`byorobotsim/envs/workspace/robosuite`](byorobotsim/envs/workspace/robosuite) for a compact pair and
[`byorobotsim/envs/workspace/kitchen`](byorobotsim/envs/workspace/kitchen) for multiple interchangeable
layouts and styles with relative placement, textured fixtures, and normalized
assets.

### 3. Compose the task and mount the robot

Create `byorobotsim/envs/task/<suite>/<task_id>.yaml`. The task declares a workspace
type and canonical layout interfaces; it does not select a concrete layout or
style.

```yaml
schema_version: '3.0'
id: my_task
workspace_type: my_workspace
language:
  canonical: Move the object to the goal.
scenario:
  objects:
  - id: target
    asset:
      path: ../../../assets/objects/normalized/aigen_objs/apple/01
    placement:
      region: object_start
      offset_m: [0.0, 0.0, 0.05]
```

Every compatible layout must expose these site IDs, while its coordinates remain
layout-owned. A robot binding selects a declared atomic frame with `mount`. `initial_pose_rad` may be included under a mount-document robot instance to
override values from the robot document.

See [byorobotsim/envs/setup/README.md](byorobotsim/envs/setup/README.md) for separate hardware and mounting examples.
The separate mount document uses schema version `1.0` and a `robots` map.
The `robots` map is keyed by robot instance ID and may declare multiple
instances. `RobotTaskGymnasium` mounts all instances in one shared physics scene.
Its action space is a `Dict` from robot instance IDs to each robot's `Box` action
space, including single-robot tasks. `build_scene()` returns robot, mount, and
initial-pose dictionaries keyed by these IDs. `targets_to_action()` returns the
same grouped action format. Observation arrays retain their flat joint order;
`joint_ids_by_robot` and `action_ids_by_robot` identify each robot's entries.

### 4. Implement task behavior

Create `byorobotsim/envs/task/<suite>/<task_id>.py`. The class declares its manifest ID
with `TASK_ID`; its constructor resolves the task, robot, selected layout, and
selected style with `build_scene()` and passes the result to
`RobotTaskGymnasium`. Add task state to the observation space only when the
policy needs it, and return a `TaskEvaluation` every control step.

```python
"""Gymnasium environment for a custom workspace task."""

from __future__ import annotations

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import (
    RobotGymnasiumConfig,
    RobotTaskGymnasium,
    SimulationConfig,
    TaskEvaluation,
)


class MyTask(RobotTaskGymnasium):
    """Move the target object to a task-defined goal."""

    TASK_ID = "my_task"

    def __init__(
        self,
        *,
        workspace_layout: str | None = None,
        workspace_style: str | None = None,
        workspace_seed: int | None = None,
        engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load the task manifest and construct its workspace runtime."""
        robot, workspace, mounts, initial_pose = self.build_scene(
            robot_path="byorobotsim/envs/setup/robosuite/robot.yaml",
            mount_path="byorobotsim/envs/setup/robosuite/mount.yaml",
            workspace_layout=workspace_layout,
            workspace_style=workspace_style,
            workspace_seed=workspace_seed,
        )
        super().__init__(
            robot,
            workspace,
            mounts=mounts,
            initial_pose=initial_pose,
            engine=engine,
            sim_config=sim_config,
            gym_config=gym_config,
        )
        self.extend_observation_space({
            "target_position_m": spaces.Box(-np.inf, np.inf, shape=(3,), dtype=np.float32),
        })

    def observe_task(self) -> dict[str, np.ndarray]:
        """Return task-specific privileged observations."""
        position = self.runtime.entity_pose("target").position
        return {"target_position_m": np.asarray(position, dtype=np.float32)}

    def evaluate_task(self) -> TaskEvaluation:
        """Calculate post-action reward and termination state."""
        return TaskEvaluation(reward=0.0, success=False)
```

Values declared with `extend_observation_space()` are returned under
`observation["privileged_obs"]` when the environment uses
`RobotGymnasiumConfig(allow_privileged_obs=True)`. Privileged observations are
disabled by default; the remaining observations are robot joint state and any
configured RGB or depth cameras.

For an executable pattern, see
[`examples/task/demo/robosuite.py`](examples/task/demo/robosuite.py). Select a task with
`--task`, then supply actions through `environment.step(action)`.

Actions are normalized absolute joint targets in `[-1, 1]`, ordered by
`environment.joint_ids`. Convert a radian target with `environment.target_range`
as shown in the tabletop examples. `RobotTaskGymnasium` handles physics
stepping, resetting, common robot observations, and standard success/failure
termination.

### 5. Validate and exercise the task

Loading validates each YAML document automatically. Run your task headlessly
first, then add a focused unittest when behavior changes need regression
coverage:

```bash
uv run python examples/task/my_task.py --headless
uv run python -m unittest discover -s tests -p 'test_*.py'
```

Keep task tests deterministic and headless where possible. Camera observations
require `RobotGymnasiumConfig(enable_visual=True, ...)`; wrap an environment in
`CameraVideoRecorder` to write one MP4 per selected camera.

## Exporting a ROS 2 URDF

Export a robot document to a standalone URDF plus its meshes with:

```bash
uv run python tools/export_robot_urdf.py byorobotsim/envs/robot/tabletop_arm_6dof.yaml \
    --output build/tabletop_arm_6dof.urdf \
    --package-name tabletop_arm_description
```

The command writes `build/tabletop_arm_6dof.urdf` and `build/meshes/`. Install
those paths under the named ROS 2 package so its `package://` mesh references
resolve, or add `--relative-mesh-paths` when using the bundle outside a ROS
package.

## Generate task environments with coding agents

For the current agent-assisted workflow, see [Robot task environments](docs/robot_task_environments.md).
Use `$generate-workspace-sim` with a required Markdown workspace design brief;
the brief defines the workspace ID, shared geometry and interaction constraints,
each layout, each style, and any incompatible layout/style pairs. Reference
images are optional supporting material: keep them in a tracked project path
and identify their purpose in the brief, while recording all dimensions and
physics-critical behavior explicitly in Markdown.

When a required object does not exist in the asset library, use
`$generate-normalized-3d-object` to create a paired MuJoCo/SAPIEN asset before
the workspace skill localizes it into the generated workspace package. The
environment guide specifies the generated documents, renderer, and validation
steps.

## Further Reading

- [Simulator reference](byorobotsim/sim/README.md) — data model, engines, runtime API, and
  Gymnasium details.
- [Robot task environments](docs/robot_task_environments.md) — workspace and
  task-suite conventions for composing new environments.
- [CyberGear controller guide](docs/CYBERGEAR_CONTROLLER_GUIDE_EN.md) — shared
  controller limits and behavior.
- [Workspace editor technical design](docs/editor-app-technical-design.md) —
  editor architecture and integration notes.
- [Workspace editor README](tools/workspace_editor/README.md) — editor-specific
  information.

CUDA physics is available for MuJoCo and SAPIEN; see [CUDA simulation](docs/cuda_simulation.md) for device selection and performance limitations.

## ArmBot modeled scenes

See the [scene and task delivery catalog](docs/armbot-scenes/README.md) for complete model assets, structural variants, red/green region previews, and validation scope.
