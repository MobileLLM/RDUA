# Simulator (`sim`)

`sim` is the reusable modular-robot simulation package. It turns a persisted
voxel robot document into a physically resolved ArmBot articulation, combines
it with an optional workspace, translates that scene to MuJoCo or SAPIEN, and
exposes a consistent runtime and Gymnasium API.

The package deliberately separates things that are easy to confuse:

- **Topology** describes how unit voxel modules connect; it has no metres,
  masses, or controller gains.
- **Physical articulation** resolves that topology into links, joints, meshes,
  collision shapes, and the shared ArmBot configuration.
- **Artifacts** are backend descriptions (MJCF or URDF) produced without
  allocating a native simulator.
- **Runtime** owns mutable native physics state, rendering, and controls.

MuJoCo is the default backend. SAPIEN 3 can be selected at runtime without
changing robot, workspace, or task documents.

## Start here

Install the repository environment, then run a bundled task:

```bash
uv sync
uv run python examples/demo/robosuite.py --task cube_lift --backend mujoco
```

For a robot-only Gymnasium environment, load a robot document, resolve it, and
use a context manager to release native resources:

```python
from byorobotsim.sim import (
    CompositeRobot,
    RobotGymnasium,
    RobotGymnasiumConfig,
    RobotSpec,
    SimulationConfig,
)

spec = RobotSpec.from_yaml("byorobotsim/envs/robot/example_robot.yaml")
robot = CompositeRobot.from_spec(spec)

with RobotGymnasium(
    robot,
    sim_config=SimulationConfig(timestep=1.0 / 1000.0, headless=True),
    gym_config=RobotGymnasiumConfig(control_timestep=1.0 / 20.0),
    initial_pose=robot.joint_pose_zero(),
) as environment:
    observation, info = environment.reset(seed=0)
    action = environment.action_space.sample()
    observation, reward, terminated, truncated, info = environment.step(action)
```

Use `engine="sapien"` to choose SAPIEN. SAPIEN can run CPU physics headlessly;
camera capture and interactive rendering need a supported Vulkan render device.

## Concepts and ownership

The following tree is the core mental model. An arrow means “owns,” “is
resolved into,” or “is translated into,” rather than Python inheritance unless
explicitly stated.

```text
Persisted input
├── robot YAML ──> RobotSpec
│   ├── VoxelRobot                         topology only
│   │   ├── VoxelModule
│   │   │   ├── ArmModule                  rigid grid of equal cubes
│   │   │   ├── JointModule                profiled one-housing revolute joint
│   │   │   └── ToolModule                 terminal profile-backed end effector
│   │   ├── VoxelConnection                directed module-tree edge
│   │   └── VoxelFace / RobotFace          named attachment ports
│   └── initial_pose_rad
│
├── workspace YAML ──> Workspace
│   ├── WorkspaceBody                      static or free rigid body
│   ├── WorkspaceArticulation              placed articulated object
│   │   └── ArticulatedAsset or UrdfAsset
│   │       ├── ArticulatedLink
│   │       └── ArticulatedJoint
│   └── WorkspaceRendering
│       ├── WorkspaceCamera
│       └── WorkspaceLight
│
└── task YAML ──> RobotTaskGymnasium.build_scene()
    ├── chooses one robot and one workspace
    ├── merges task initial_pose_rad over robot defaults
    └── resolves RobotMount records from separate mount bindings

RobotSpec ──> CompositeRobot                resolved immutable robot
├── PhysicalLink + GeometrySpec + InertialSpec
├── PhysicalJoint + JointControlConfig
├── MeshAsset
├── MountedCamera                           automatic tool wrist camera on a fixed base link
└── JointPose                               complete external joint-position map

CompositeRobot + Workspace + RobotMount
    └── Engine ──> RobotDescriptionArtifact / SceneDescriptionArtifact
        └── Runtime ──> mutable native state, controls, contacts, images
            └── RobotGymnasium / RobotTaskGymnasium
```

`VoxelRobot`, `CompositeRobot`, `Workspace`, artifacts, and specifications are
immutable value objects. Runtime state starts only after an engine creates a
native runtime.

## Robot model

### `RobotSpec`: persisted robot input

`RobotSpec.from_yaml(path)` validates a modular robot YAML document with
[`byorobotsim/schemas/robot.embodiment.schema.yaml`](../schemas/robot.embodiment.schema.yaml), then resolves it
into typed data. `RobotSpec.from_spec(robot_id, mapping)` does the equivalent
for an in-memory mapping. It contains:

- an ID;
- a `VoxelRobot` topology; and
- optional default `initial_pose_rad` values.

The document schema currently has version `6.0`. Robot modules are arms,
profiled revolute joints, and terminal tools:

```yaml
{
  "schema_version": "6.0",
  "grid_unit": 0.01,
  "root_module": "base",
  "modules": [
    {"id": "base", "type": "arm", "size_units": [1, 1, 2]},
    {"id": "elbow", "type": "joint", "profile": "cybergear", "rotation_face": "+z"},
    {"id": "forearm", "type": "arm", "size": 5, "size_units": [2, 2, 6]}
  ],
  "connections": [
    {"a": "base:+z", "b": "elbow:-z"},
    {"a": "elbow:+z", "b": "forearm:-z"}
  ],
  "initial_pose_rad": {"elbow": 0.0}
}
```

`arm` uses three positive integer `size_units` counts along X, Y, and Z.
The optional `size` must be exactly `10` centimetres and defaults to `10`.
`size_units: [2, 1, 1]` creates two rigidly connected 10 cm cubes. Each cube has its own
uniformly scaled visual mesh; the rigid assembly shares a collision envelope.
Version `6.0` replaces the former dimension triple: migrate old dimensions by
dividing each by the fixed 10 cm cube edge. Counts cannot be fractional.

A `joint` selects a centrally defined size, mass, and torque `profile`;
`rotation_face` selects its moving face and its outward normal defines the motor
axis. Joints expose a port at each face center. Arm voxel ports lie on the
selected outer face, centered on its first cube along each tangential dimension
(counting from the negative end). Connections name opposing module faces as
`<module_id>:<face>`. The connection graph
must be one connected tree, and `root_module` must identify a declared module.

The migrated examples retain each old motor and replace its former moving block
with a separate `<joint_id>_output` arm. This preserves the original assembly;
stored joint angles are negated to account for the new outward-positive axes.

The built-in profiles use canonical `[cross_x, cross_y, axis_length]`
dimensions. `rotation_face` rotates the last dimension onto the requested axis:

| Profile | Size units | Mass | Rated torque | Simulation limit |
| --- | --- | --- | --- | --- |
| `cybergear` | `[10, 10, 10]` | 0.413 kg | 4 N·m | 4 N·m |
| `robstride03` | `[11, 11, 11]` | 1 kg | 20 N·m | 12 N·m |

These shared simulation profiles are defined in
`byorobotsim/sim/core/physics_defaults.json`; robot documents cannot override their motor
limits or controller gains. The RobStride rating is retained as profile
metadata while its simulated effort remains within the shared 12 N·m
controller limit.

Robot YAML has no `cameras` field. Every `type: tool` automatically receives
a perspective wrist camera from its tool profile when the physical robot is
resolved. The camera is fixed to the tool base, follows its mounting direction
and twist, and remains independent of jaw motion. Its ID is
`<module_id>_wrist_camera`; inspect `robot.cameras` for the resolved cameras.
Defaults are 640×480 RGB, a 75° vertical field of view, and 0.005–5 m clipping.
The camera reuses the original Gloria M housing and fitted cradle meshes and
contributes 55 g of mass, plus a 12 g mounting pad on the parallel gripper. `<module_id>/wrist_camera` exposes its neutral +X-forward frame.
Camera IDs must not collide with workspace camera IDs. See the bilingual
[tool profile guide](../tool_profiles/README.md) for placement, migration,
and the annotated-tool/wrist-view rendering command.

### `VoxelRobot`: grid-unit topology

`VoxelRobot` is built from `VoxelRobotSpec` and contains only the connected
structural tree:

- `VoxelModuleSpec` and `VoxelConnectionSpec` are parsed topology records.
- `ArmModule` exposes a port for every exposed full-cell face.
- `JointModule` exposes `<face>:0` ports on its root cell and `<face>:1` ports
  on its moving cell.
- `ToolModule` exposes only its configured mount face.
- `VoxelConnection` records the oriented parent and child module faces and
  their frames.
- `VoxelFace` stores a face transform in voxel units; `RobotFace` is its stable
  `<owner>:<face>` reference.

It intentionally has no physical scale, pose, mass, material, collision data,
joint limits, or controller parameters. Use `module_faces()`, `children_of()`,
and `connection_transform()` when you need topology geometry. The static viewer
helper `show_voxel()` can inspect this layer without starting physics.

### `CompositeRobot`: physical articulation

Create a physical robot with `CompositeRobot.from_spec(spec)` for persisted
robots, or `CompositeRobot.from_voxel(voxel)` when only topology exists. It
uses the ArmBot link physics and shared controller defaults in
`byorobotsim/embodiments/arms/armbot/manifest.json`:

- `cell_size_m` is fixed at `0.1` m.
- `ArmModule` becomes one rigid `PhysicalLink` with box collision geometry and
  one visual mesh per cell.
- `JointModule` becomes root and moving `PhysicalLink` objects joined by one
  revolute `PhysicalJoint`.
- `ToolModule` resolves its profile links, optional jaw joints, and automatic wrist camera.
- Module connections become fixed `PhysicalJoint` edges.
- `MeshAsset`, `GeometrySpec`, and `InertialSpec` are resolved before either
  backend serializer runs.
- `JointControlConfig` carries the common damping, armature, limits, and torque
  limit; `ControllerProfile` provides common PD gains.

The resolved graph is flat and ordered, but remains mapped back to module/frame
pairs through `module_links`. It also records mechanically attached pairs that
must be excluded from self-collision testing. Robot documents must not override
the shared CyberGear gains, damping, or torque limits.

`JointPose` is a complete mapping from every revolute joint ID to radians. It is
validated by `forward_kinematics()`: all and only movable joints must appear,
values must be finite, and limits are enforced. Useful operations are:

```python
zero = robot.joint_pose_zero()
link_poses = robot.forward_kinematics(zero)
report = robot.check_collisions(zero)       # requires trimesh + python-fcl
robot.require_collision_free(zero)          # raises if collision is found
robot.visualize(zero)                       # static, no physics runtime
```

### Robot mounting

`RobotMount` represents one robot face seated on a `WorkspaceFrame`; the
`primary` mount determines the robot root pose. `load_robot_mount()` resolves a
mount document’s binding and validates the face, opposite normals, direct workspace
surface, and available mounting area. `primary_robot_mount()` retrieves the
sole root mount; `resolve_robot_mount()` calculates the robot’s fixed world
pose. Secondary mounts must use rigid root-module faces and resolve to that
same pose, so they validate additional base attachment points without creating
closed kinematic loops.

Mount manifests select a named layout region for each robot instance. A selected
region must be a surface that allows `robot_mount` and has sufficient area for
the chosen robot face.

## Workspace model

`Workspace.from_yaml(path)` validates a direct workspace composition against
[`byorobotsim/schemas/workspace.schema.yaml`](../schemas/workspace.schema.yaml), then loads
its `workspace.layout.schema.yaml` and `workspace.style.schema.yaml` sources.
Inline resolved workspaces remain available for compact scenes.

Layouts own geometry, groups, absolute poses, RoboCasa-style relative
side/alignment placement, cameras, mount sites, and task sites. Poses accept
scalar-first quaternions, XYZ Euler radians, or axis-angle orientation. Styles
map semantic keys to primitive appearance or paired normalized assets.

Box and sphere `appearance` records may include a texture file. The path is
resolved relative to the workspace YAML document and `repeat` supplies the two
positive material tiling factors. MuJoCo serializes these files as textured
materials; other backends retain `color_rgba` as the visual fallback.

A normalized `object` points to one directory under
`assets/objects/normalized/` that contains both `model.xml` and `model.urdf`.
The parser validates that pair once, then the MuJoCo backend selects the XML
model and SAPIEN selects the URDF model. This keeps environment documents free
of backend-specific source choices.

```text
Workspace
├── bodies: Mapping[str, WorkspaceBody]
│   └── fixed or dynamic rigid body; visuals, collisions, inertia, world pose
├── articulations: Mapping[str, WorkspaceArticulation]
│   ├── ArticulatedAsset: resolved link/joint tree with meshes
│   └── UrdfAsset: deferred URDF path, package directory, and scale
├── mount_surfaces: Mapping[str, WorkspaceSurface]
│   └── WorkspaceFrame(entity_id, optional link_id, local_pose) + size
├── task_sites: Mapping[str, WorkspaceSurface]
│   └── layout-owned spawn or interaction region
└── rendering: WorkspaceRendering
    ├── ambient light
    ├── WorkspaceCamera (optionally parented to a workspace frame)
    └── WorkspaceLight (directional or point, optionally parented)
```

`WorkspaceBody` is a static or dynamic rigid object. Dynamic bodies require an
`InertialSpec`. `WorkspaceArticulation` places an `ArticulatedAsset` or
`UrdfAsset`, optionally fixes its root, and supplies initial passive joint
positions. `ArticulatedAsset` validates a single connected link tree composed
of `ArticulatedLink` and fixed, revolute, or prismatic `ArticulatedJoint`
records. `WorkspaceFrame` refers either to a body or to one named link in an
articulation. `WorkspaceSurface` declares a mountable rectangle within such a
frame. Layout YAML exposes these as `robot_mount_sites` and `task_sites`.

`WorkspaceRendering.main_camera_id` selects a declared workspace camera for
interactive viewing. Workspace cameras stay fixed in the world unless explicitly
parented to a workspace frame; robot cameras follow their resolved link.

## Task composition documents

A task manifest is validated by [`byorobotsim/schemas/task.schema.yaml`](../schemas/task.schema.yaml).
`RobotTaskGymnasium.build_scene()` uses the task class's `TASK_ID` and the
repository's `byorobotsim/envs/` directory, and
expects this layout:

```text
<repository>/byorobotsim/envs/
├── task/<category>/<task_id>.yaml
├── workspace/<workspace_type>/layouts/<layout_id>.yaml
├── workspace/<workspace_type>/styles/<style_id>.yaml
└── robot/<robot_id>.yaml
```

The task declares a scenario, `workspace_type`, language, and task region bindings.
`build_scene(robot_path=..., mount_path=...)` takes hardware and mounting
separately. Callers may also supply `workspace_layout`,
`workspace_style`, or a seed. The result remains
`(robot, workspace, mounts, initial_pose)`.

A hardware input is a modular robot YAML validated by
`byorobotsim/schemas/robot.embodiment.schema.yaml`.

```yaml
$schema: byorobotsim/schemas/robot.embodiment.schema.yaml
schema_version: '6.0'
grid_unit: 0.01
modules:
    - id: base
      type: arm
      size_units: [1, 1, 1]
connections: []
```

The separate mount manifest declares instances, their hardware input keys,
optional initial joint positions, and bindings to workspace regions:

```yaml
schema_version: '1.0'
robots:
    point_reach_arm:
        robot: robot
        mounts:
            ground_plate:
                role: primary
                robot_face: base_yaw_joint:-z
                region: primary_ground_mount
```

A single `robot_path` uses the hardware key `robot`. A mapping such as
`robot_path={"arm": "hardware/robot.yaml"}` supplies named hardware inputs.
Paths are relative to the caller's working directory. Mount documents can declare
multiple instances; the runtime currently rejects more than one explicitly.
Example setups are under `byorobotsim/envs/setup/point_reach` and `byorobotsim/envs/setup/tabletop`.
Door-room and workstation tasks have no default setup and require caller inputs.

The importer normalizes URDF links, joints, limits, geometry, and optional SRDF
collision exclusions into the same `CompositeRobot` representation used by the
modular DSL. Missing URDF inertials are conservatively estimated from collision
geometry, and joint effort limits are capped by the shared controller profile.

## Engine architecture

The lifecycle is stateful at the engine boundary and pure before it:

```text
Robot YAML -> RobotSpec -> VoxelRobot ─┐
                                       ├-> CompositeRobot
Embodiment manifest -> URDF/SRDF ──────┘
  -> Engine.serialize_robot() -> RobotDescriptionArtifact
  -> Engine.serialize_scene() -> SceneDescriptionArtifact     (optional task scene)
  -> Engine.create_runtime() -> BaseRuntime
  -> reset / set_targets or set_torques / step / capture / close
```

`get_engine("mujoco")` or `get_engine("sapien")` returns a fresh engine. An
engine owns the current resolved robot, its robot artifact, an optional scene
artifact, and at most one runtime.

```python
from byorobotsim.sim import SimulationConfig, get_engine

engine = get_engine("mujoco")
robot_artifact = engine.serialize_robot(robot)
print(robot_artifact.format, engine.robot_xml)
runtime = engine.create_runtime(SimulationConfig(headless=True))
try:
    runtime.set_targets({"elbow": 0.25})
    runtime.step(100)
finally:
    engine.close()
```

Call `serialize_scene(workspace, mounts=...)` after `serialize_robot()` when
creating a full task scene. Serializing another robot closes the active runtime
and replaces the retained robot/artifact. Creating a new runtime replaces the
old runtime only after the new native runtime has been created successfully.
There is no public “compile” or preparation phase; native loading belongs to
`create_runtime()`.

### Artifacts

`RobotDescriptionArtifact` carries backend XML, packaged binary assets, and
stable maps from neutral IDs to native link, joint, and actuator names, together
with joint-control metadata. The robot artifact has no gravity, timestep,
mount, camera selection, initial pose, or control mode.

`SceneDescriptionArtifact` combines that robot artifact with a `Workspace`, a
backend scene representation, the resolved robot-root pose, and whether that
root is fixed. MuJoCo uses MJCF for both robot and scene; SAPIEN’s robot
artifact is URDF and its scene artifact directs native SAPIEN construction.

### `BaseRuntime` contract

Both native runtimes implement the same public operations:

- `set_targets()` / `set_target()` accept position targets in radians.
- `set_torques()` / `set_torque()` accept direct torque commands in N·m.
- `step(steps)` advances whole physics ticks; `reset()` restores initial native
  state; `close()` releases resources.
- `joint_ids`, `joint_states`, `get_joint_state()`, and `get_joint_meta()`
  provide ordered, normalized robot joint state.
- `entity_pose()`, `body_state()`, `articulation_joint_state()`,
  `set_entity_pose()`, and `set_articulation_joint_positions()` access workspace
  state.
- `contacts()` and `entities_in_contact()` expose normalized scene contacts.
- `camera_ids` and `capture_camera()` provide RGB `CameraFrame` objects.

`SimulationConfig` supplies the physics timestep (default `1/1000 s`), gravity,
friction, PD gains, headless flag, optional graphics request, and interactive
render frequency. SAPIEN simulates every physics tick but refreshes its
interactive viewer at `interactive_render_fps` (default `60 Hz`), avoiding a
full GPU render for every 1 kHz physics tick. Target commands use the shared
effort-limited PD calculation. Direct torque commands bypass PD but are clamped
to the resolved physical joint’s torque limit. `RenderingUnavailableError` is
raised when capture is requested from a physics-only runtime.

## Gymnasium API

`RobotGymnasium` provides a conventional Gymnasium environment around a
robot-only runtime. `RobotTaskGymnasium` adds workspace mounting and task hooks.

### Actions, observations, and timing

With the default `joint_action_space="absolute_joint"`, arm actions use
`Box(-1, 1, ...)` within a `Dict` keyed by robot instance ID. This applies to
single-robot environments too; standalone robots use `robot.name` as the key,
and tasks use the mount manifest's instance IDs. Each value is an **absolute
position target**, linearly mapped to that joint’s native limits. Each robot's
vector follows `environment.action_ids_by_robot[robot_id]`, with logical gripper
controls after arm joints.
Convert a desired target back to a normalized action like this:

```python
action = environment.targets_to_action(targets_rad)
observation, reward, terminated, truncated, info = environment.step(action)
```

With `joint_action_space="delta_joint"`, arm actions are direct per-step joint
increments. They use `Box(-0.0625, 0.0625, ...)` by default: radians for
revolute joints and metres for prismatic joints. Set
`RobotGymnasiumConfig(joint_delta_limit=...)` to choose a different bound.
Logical gripper actions always remain normalized in `[-1, 1]`.

Task scenes can mount multiple robots on declared workspace regions. Actions
must have exactly the declared robot IDs and finite vectors of the expected
shape. Every robot's targets are applied before the shared physics interval.
See `byorobotsim/envs/setup/README.md` for a runnable two-robot example. The `robot_ids`,
`joint_ids_by_robot`, and `action_ids_by_robot` info fields identify ownership
without changing the flat observation arrays.

The default observation is a dictionary containing `float32` arrays in the
same joint order:

```text
joint_position          (joint_count,)
joint_velocity          (joint_count,)
joint_effort            (joint_count,)
camera_rgb              optional Dict[camera_id, uint8[height, width, 3]]
camera_depth            optional Dict[camera_id, float32[height, width]]
```

Joint positions and velocities use each joint's native coordinate: radians and
radians per second for angular joints, or metres and metres per second for
linear joints. Joint effort is torque for angular joints and force for linear
joints. The accompanying `info["joint_coordinate_types"]` identifies each
joint's coordinate type.

`RobotGymnasiumConfig.control_timestep` must be an integer multiple of
`SimulationConfig.timestep`; every `step()` holds its target for exactly that
many physics steps. `max_episode_time_sec` produces truncation when reached.
The standard `info` includes simulation time, joint IDs, and physics steps per
action. `timestep_info` reports the active timing values.

### Cameras and video

Declare visual use explicitly:

```python
from byorobotsim.sim import CameraVideoRecorder, RobotGymnasiumConfig

gym_config = RobotGymnasiumConfig(
    control_timestep=1.0 / 20.0,
    enable_visual=True,
    visual_observation_camera_ids=("door_overview", "end_effector_wrist_camera"),
)

with CameraVideoRecorder(
    environment,
    camera_ids=("door_overview", "end_effector_wrist_camera"),
    output_dir="runs/open_door/trial_001",
) as recorder:
    observation, info = recorder.reset()
    observation, reward, terminated, truncated, info = recorder.step(action)
```

Visual mode enables graphics in the supplied simulation config. Selected
camera images are placed in `observation["camera_rgb"]`; `camera_frame(id)` can
also retrieve any declared camera’s current image. The recorder writes one MP4
per camera ID at the control frequency and requires `imageio[ffmpeg]`.

### Writing a task environment

For a robot-only task, subclass `RobotGymnasium`; for a scene task, subclass
`RobotTaskGymnasium`. The base control loop remains unchanged. Typical hooks
are `on_reset()`, `before_step()`, `after_step()`, `compute_reward()`,
`is_terminated()`, `is_truncated()`, and `get_task_info()`.

`RobotTaskGymnasium` instead asks one method to evaluate each completed control
interval:

```python
from byorobotsim.sim import RobotTaskGymnasium, TaskEvaluation

class MyTask(RobotTaskGymnasium):
    def evaluate_task(self) -> TaskEvaluation:
        touching = self.runtime.entities_in_contact("target_a", "target_b")
        return TaskEvaluation(
            reward=1.0 if touching else 0.0,
            success=touching,
            metrics={"touching_target": touching},
        )
```

`TaskEvaluation` contains a finite reward, success flag, optional failure flag,
and arbitrary metrics. Success or failure terminates the episode. Task
environments keep task-specific state separate from the basic joint and camera
observations. Set `RobotGymnasiumConfig(allow_privileged_obs=True)` to include
that state under `observation["privileged_obs"]`; it is omitted by default. To
declare privileged inputs, call `extend_observation_space()` during
initialization and return exactly those values from `observe_task()`.
`JointTargetGymnasium` is a small robot-only reward example.

## Module map

The following describes every implementation file under `byorobotsim/sim/` and its intended
responsibility.

```text
byorobotsim/sim/
├── __init__.py                         public package exports
├── core/
│   ├── __init__.py                     public model exports
│   ├── voxel.py                        voxel module/tree specs and topology resolution
│   ├── faces.py                        named port geometry and face-token parsing
│   ├── robot.py                        RobotSpec, physical robot, meshes, collision checks
│   ├── workspace.py                    workspace bodies, articulations, frames, rendering
│   ├── mount.py                        task mount validation and robot-root pose resolution
│   ├── camera.py                       neutral camera projection specs and resolved tool mounts
│   ├── spatial.py                      quaternion, transform, look-at, and inertia helpers
│   ├── types.py                        shared vector, quaternion, transform, and AABB types
│   ├── document_validation.py          YAML loading, schema validation, clear errors
├── engines/
│   ├── __init__.py                     engine public exports
│   ├── registry.py                     `get_engine()` backend factory
│   ├── base/
│   │   ├── __init__.py                 shared engine/runtime public exports
│   │   ├── artifact.py                 robot and scene artifact data contracts
│   │   ├── engine.py                   stateful `BaseEngine` lifecycle contract
│   │   ├── runtime.py                  state/config records and `BaseRuntime` contract
│   │   ├── scene.py                    engine-neutral scene validation
│   │   ├── naming.py                   deterministic backend native names
│   │   └── viewer.py                   minimal interactive-viewer contract
│   ├── mujoco/
│   │   ├── engine.py                   MuJoCo engine implementation
│   │   ├── runtime.py                  MuJoCo native loading, physics, state, cameras
│   │   ├── serializer_robot.py         CompositeRobot -> MJCF artifact
│   │   ├── serializer_scene.py         robot + workspace -> full MJCF scene
│   │   ├── camera.py                   neutral-to-MuJoCo camera pose conversion
│   │   ├── viewer.py                   MuJoCo viewer lifecycle
│   │   └── __init__.py                 MuJoCo exports
│   └── sapien/
│       ├── engine.py                   SAPIEN engine implementation
│       ├── runtime.py                  SAPIEN native physics, scene, state, cameras
│       ├── serializer_robot.py         CompositeRobot -> URDF artifact
│       ├── serializer_scene.py         scene preparation for SAPIEN runtime
│       ├── viewer.py                   SAPIEN viewer lifecycle
│       └── __init__.py                 SAPIEN exports
├── gym/
│   ├── __init__.py                     Gymnasium public exports
│   ├── base.py                         normalized joint-target Gymnasium control loop
│   ├── task.py                         workspace-aware task base and TaskEvaluation
│   └── recording.py                    named-camera MP4 Gym wrapper
└── rendering/
    ├── __init__.py                     rendering package marker
    └── static_viewer.py                topology/robot inspection without native physics
```

## Backend and extension rules

Keep new engine-neutral concepts in `byorobotsim/sim/core/` or `byorobotsim/sim/engines/base/`. Backend
packages may import the resolved core model and base contracts, but core must
not import MuJoCo or SAPIEN. A new backend implements `BaseEngine`, translates
the same ordered `CompositeRobot` graph, supplies a `BaseRuntime`, and preserves
the neutral runtime operations and stable IDs.

Serializers are translations, not a second source of physical truth. Put robot
mass, geometry, limits, controller defaults, collisions, and camera resolution
in the resolved core model; then consume them consistently in both backends.

## Useful commands

```bash
# Entire simulator test suite
uv run python -m unittest discover -s tests -p 'test_*.py'

# One focused module
uv run python -m unittest tests.test_sim_extraction

# Repository-level simulation example
uv run python examples/robot/example.py

# Task examples
uv run python examples/demo/robosuite.py --task cube_stack
uv run python examples/task/wipe_window.py --headless
```

See `examples/` for complete task construction and rollout code, and `byorobotsim/schemas/`
for the authoritative persisted-document shapes.

### Mounted task initialization and failures

`RobotTaskGymnasium` fits robot joints to secondary rigid attachments before the
first physics step and on reset. Workspace initial joints remain fixed during
this solve. Bounded, deterministic multistart inverse kinematics includes passive
robot joints and matches both translation and orientation to 1e-6 metres/radians.
Configured `initial_pose_rad` values are branch-selection seeds; they are not
hard constraints. Initial motor targets match the solved pose.

The solver rejects robot self-collisions. At runtime it also rejects candidate
branches with reported robot scene penetration above 1 mm. MuJoCo refreshes these
contacts when setting a pose; SAPIEN contacts describe the last physics step, so
its pre-step scene collision check is not a collision-free guarantee. Supply an
appropriate branch seed for that backend. The L1/S1 door setup supplies an outward
elbow seed and is fitted to the selected task's door angle.

Failure to find a compatible assembly raises `MountInitializationError` (a
`ValueError`) from `sim.core.mount_initialization`. This is a bounded numerical
search, not a proof of unreachability or a general collision-free motion planner.
Primary mounts still require a fixed workspace root; moving links may be targets
of secondary attachments. Direct engine runtime use does not invoke the task IK.

Position actions remain bounded motor targets, not kinematic teleports. Conflicting
targets can legitimately produce holding effort or move the passive workspace
joints; disagreement alone is not an error. After each task control interval,
non-finite attachment residuals or separation above 1 cm / 0.1 radians raise
`MountConstraintError` (a `RuntimeError`). Further task steps require reset. These
tolerances allow numerical compliance and do not model material strength or
physical mount breakage. Failures within an interval are detected at its end.
