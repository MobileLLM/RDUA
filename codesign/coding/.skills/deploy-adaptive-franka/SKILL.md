---
name: deploy-adaptive-franka
description: Deploy the installed Franka Panda directly or with optional freeform rigid arm-block supports that adapt its base placement for task reachability.
---

# Adaptive Franka base placement

Deploy the standard Franka directly on a workspace mount or add a freeform rigid
modular structure to improve its reachability. Choose the support topology,
dimensions, and placement to suit the selected tasks. A support is optional;
directly mounted Frankas are valid candidates for this experiment.

Read `/work/AGENTS.md` for the suite, tasks, layout/style, required `eef_tool`,
and budgets. Inspect every selected task and workspace YAML under
`/opt/codesign/inputs/`, the required profile under `/opt/codesign/tool_profiles/`,
`/opt/codesign/physics_defaults.json`, and the robot/mount schemas under
`/opt/codesign/sdk/byorobotsim/schemas/`. Installed reference assets are under
`/opt/codesign/embodiments/arms/franka-panda/`.

Deliver `/work/design/robot.yaml`, `/work/design/mount.yaml`, and one standalone
`controllers/<task_id>.py` for every selected task. Share the same hardware,
one to eight mounted instances, and reset poses across tasks.

## Hardware and rigid support

Use imported robot schema 7.0 with exactly
`source: {embodiment: franka-panda}`. Preserve Franka's links, joints, geometry,
inertias, gains, and limits. Replace only `panda_hand_joint` with one tool using
the suite's required `eef_tool`; preserve that profile's geometry and physics.
`mount_pose` is relative to retained flange `panda_link8` and does not inherit
the removed joint transform. Use metres and a unit WXYZ quaternion.

`base_structure` is optional. Omit the entire key when mounting Franka directly;
do not add a placeholder block or an empty/null structure. When authored mounts
leave tasks out of reach or poorly oriented, connected rigid arm blocks can
raise, extend, or redirect Franka's base placement. The structure changes
placement at design time and adds no controlled joints. This example includes
an optional support; its topology and dimensions are not a required template:

```yaml
schema_version: '7.0'
id: adaptive_franka
source: {embodiment: franka-panda}
base_structure:
  grid_unit: 0.01
  root_module: pedestal
  modules:
    - {id: pedestal, type: arm, size_units: [1, 1, 3]}
    - {id: beam, type: arm, size_units: [4, 1, 1]}
    - {id: seat, type: arm, size_units: [1, 1, 2]}
  connections:
    - {a: 'pedestal:+z', b: 'beam:-z'}
    - {a: 'beam:+x', b: 'seat:-x'}
  robot_attachment:
    structure_face: seat:+z
    robot_frame: base
    mount_yaw: 0.0
end_effectors:
  - id: end_effector
    profile: parallel_gripper  # Use the required eef_tool.
    replace_joint: panda_hand_joint
    mount_pose:
      position_m: [0.0, 0.0, 0.0]
      quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
frame_aliases: {tool: end_effector/tool0}
```

When adding a support, use only `arm` modules, at most 256, with positive integer
`size_units` up to 100 per axis. These are the same modules as in modular
robots: nominal 10 cm topology cubes use the existing ArmBot physical geometry,
mass, and measured spacing. Read actual compiled geometry for planning.
Module faces follow existing port anchors, including the first cube along a
multi-cube block's tangential dimensions. Construct offsets through connected
modules and their actual face positions.

Connections must form one tree and join opposing signed faces. IDs must be
unique, and each face can be used only once. `robot_attachment` connects the
Franka `base` mounting frame to an unused structure face with coincident contact
origins and opposing normals. Its optional `mount_yaw` rotates Franka about
that structure face's outward normal. There is no translation override.

## Mounts and reset poses

Use mount schema 1.0. Every instance reuses hardware key `robot`, has a distinct
action ID, and has exactly one primary workspace mount. Without `base_structure`,
mount Franka directly with `robot_frame: base`:

```yaml
schema_version: '1.0'
robots:
  franka:
    robot: robot
    mounts:
      primary:
        role: primary
        robot_frame: base
        mount: m1  # Select a mount present in the workspace.
        mount_yaw: 0.0
```

With `base_structure`, mount an unused face of `root_module` instead, for example
`robot_frame: base_structure/pedestal:-z`. The original Franka `base` frame
cannot anchor an assembly that includes a support.

The workspace mount supplies the assembly orientation, including wall/ceiling
mounts. Here `mount_yaw` rotates the whole assembly around that mount's outward
normal. Instance `initial_pose_rad` sets task-shared reset positions.

Validate both YAML files with
`byorobotsim.sim.core.document_validation.load_validated_document`, naming
`robot.embodiment.schema.yaml` and `robot.mount.schema.yaml`. Omit host-relative
`$schema` paths. A simulator reset also checks physical assembly loading.

## Controllers and trials

Each task file defines one concrete `MotionController` subclass. Set `TASK_ID`,
`planning_backend = "mujoco"`, and call
`super().__init__(context, MujocoPlanner(context))`. Implement a lazy `program()`
with inherited motion commands and inherit `control(obs)`. Keep helpers in the
task file; use observations for changing scene state and the episode seed for
explicit random generators.

Before control, call `planner.configure(arm_joint_ids, tool_body_id)`. Read IDs
from context. Tool body IDs must match
`context['planning']['zero_link_positions']`; the planner adds `robot/` internally.
Support bodies have the `base_structure__` prefix. Surviving Franka/tool joint
IDs remain unchanged; multiple instances use scoped IDs. Actions include every
instance and only controls described in context. Plan against the actual
combined assembly, including support collisions.

Use `from simulator import Simulator`. `obs = sim.reset(task_id)` submits the
hardware and mount YAML and populates `sim.context`; Python stays in the sandbox.
Construct the controller from context. While `not sim.done`, call
`reply = sim.step(controller.control(obs))` and set `obs = reply['observation']`.
Each step advances 0.02 simulated seconds. Check `sim.done` immediately after
reset. `sim.render()` returns authored-camera RGB. `sim.close()` returns the
cached terminal result or partial results for an unfinished episode.

Inspect `sim.last_result` for reward, success/failure, evaluator metrics, and
stop reason. Accepted resets consume trials, including invalid candidates;
seeds cycle across tasks and connections. Module cost prices support modules
only, using the existing per-module cost convention; it is zero when the support
is omitted. Respect reset/time budgets.

## Validation and submission

Assess each task's reachability, required tool orientation, clearances, joint
limits, loads, and motion paths. Account for support geometry and mount yaw.
Use direct placement when it works well. Add or reshape a support when moving
the base can improve reach or clearance, weighing those gains against support
collisions and module cost. Consider shared hardware across all selected tasks.
Keep improving the feasible or uncertain subset, including multiple-instance
handoffs when useful. Recheck affected tasks after shared hardware changes.

Exit early only when every selected task has a hard blocker or strong evidence
of infeasibility across allowed support designs and placements. One failed IK
attempt is inconclusive. Leave schema-valid hardware, mounts, and a controller
for each task; use valid hold controllers for blocked tasks. Perform a quick
reset if a runnable placement exists, close active trials, and report evidence
and unverified behavior.

Keep scratch files under `/work/` and the best candidate under `/work/design/`.
Final controllers must run from context and observations without scratch/YAML
dependencies. The host freezes the submission and performs final scoring and
video capture. Distinguish trial feedback from final evaluation and report
missing results explicitly.
