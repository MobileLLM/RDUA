# Floating-hand annotation integration with byorobotsim

This is an implementation plan for the two-stage workflow in
[the annotation plan](../codesign/target_annotation/plan.md). Stage 1 generates
executable annotations using a floating hand; Stage 2 scores candidate arms using
the saved constraints. No simulation implementation is added by this document.

## Recommendation

Build a single-hand, CPU MuJoCo annotation adapter under
`codesign/target_annotation/`. Reuse byorobotsim's physical articulation model,
scene composition, task classes, runtime observations, and success evaluators.
Add Cartesian root control through a specialized engine/runtime and retain the
normal joint controls for the fingers.

Use Piper first, consistent with the agreed annotation embodiment and current
codesign TCP conventions. A Franka hand can use the same architecture, but needs
its own installed asset, finger controls, collision geometry, gains, and calibrated
TCP. Do not treat Piper and Franka annotations as interchangeable grasps.

The initial adapter can live entirely in the main repository. It does not require
a fake arm, changes to task YAML, or changes to byorobotsim's persisted modular
robot or mount schemas. Native floating-hand support can be considered later if
the adapter demonstrates a need for a shared API.

## What already works, and where integration is needed

| Existing component | Observed behavior | Integration consequence |
| --- | --- | --- |
| `sim/core/robot.py`: `CompositeRobot` | Represents modular and imported articulations; `voxel` can be `None` | A standalone hand is a valid physical robot representation |
| `sim/core/embodiment.py`: `load_embodiment` | Loads standalone URDFs | Reuse its geometry, inertia, joint, and mesh import |
| `sim/engines/mujoco/serializer_scene.py` | Emits a free root when there is no primary mount | Serialize the hand with `mounts=()` |
| `sim/gym/task.py`: `RobotTaskGymnasium.build_scene` | Loads hardware through a mount manifest | Provide a separate annotation scene-building hook |
| `sim/gym/composition.py`: `compose_robots` | Requires primary mounts for robot mappings | Pass one `CompositeRobot` directly to the base task environment |
| `sim/gym/base.py`: `RobotGymnasium` | Actions control physical joints and logical grippers | Keep finger actions; add root targets outside this joint action vector |
| `sim/engines/mujoco/runtime.py` | Exposes object poses, contacts, articulation state, cameras, stepping, and reset | Reuse these for observations, assertions, and recording |
| Task-specific `evaluate_task` methods | Evaluate outcomes using runtime state | Preserve the original task class and lifecycle |

Read-only smoke checks loaded the installed Piper URDF and compiled it together
with the `put_red_cube_from_shelf1_to_desk` workstation scene, without a mount. The
scene had two finger actuators and `fixed_robot_root=False`. This establishes
scene construction, not successful manipulation or controller stability.

The raw Piper URDF import produced no logical `gripper_controls`: the installed
Piper uses `config.json`, while generic embodiment metadata is read from
`config.yml`. Explicitly adapt that metadata. Also use the scene serializer's
namespaced bodies: directly compiling the unscoped standalone robot artifact
fails because the asset has a body named `world`.

## Proposed architecture

The [agent implementation plan](codesign_target_annotation_agent.md) specifies the
five-attempt code-generation, execution, visual critique, and repair loop above
this environment adapter.

```text
VLM + camera observations + workspace/task documents
                       |
             annotation Python executor
                       |
          move_to / run / gripper / assertions
                       |
             annotation task adapter
              /                  \
 existing task class        floating MuJoCo engine/runtime
 success/reset hooks        free hand + mocap target + finger PD
              \                  /
                 existing workspace and objects
                       |
           program + constraints + execution evidence
                       |
                 codesign validator
```

All class and module names below are proposed implementation names.

Use the package layout in the agent plan's
[files and interfaces section](codesign_target_annotation_agent.md#files-and-interfaces-to-implement).
Hand configuration and the task adapter belong in `simulation/hand.py` and
`simulation/environment.py`; the specialized MuJoCo engine/runtime belong in
`simulation/mujoco/`. Program execution, motion primitives, agents, and recording
have separate packages under `codesign/target_annotation/`.

### 1. Hand description and task construction

Create a `HandSpec` containing the asset/profile identity, logical gripper control,
finger link IDs, root-to-TCP transform, opening limits, initial TCP pose, and
controller parameters. Load Piper geometry through `load_embodiment`, then create
a replaced immutable `CompositeRobot` with explicit `GripperControl` and TCP
frame metadata. Read the installed open/close mappings rather than inventing
finger joint conventions. Piper currently opens `joint7` and `joint8` to 0.035 m
each and uses a TCP offset of `[0, 0, 0.13]` from its asset root.

Use a small annotation mixin/factory around the registered task class. Override
`build_scene` to load the same canonical task YAML, call `resolve_workspace` with
the selected layout/style/seed, and call `compose_task_workspace`. Return one hand
`CompositeRobot`, the composed workspace, an empty mount tuple, and a finger
`JointPose`. Preserve `task_document` and `workspace_selection` metadata expected
by normal task construction. Do not supply a robot mapping: that would enter the
mounted multi-robot composition path.

This retains task-specific constructor setup, `on_reset`, goal tracking,
observations, and `evaluate_task`. Begin with the workstation task family and
reject unsupported task constructors explicitly. A task YAML describes the
scenario; its registered Python task class supplies the success evaluator.

### 2. Floating-hand engine and runtime

Override the task's `_create_runtime` hook to use a main-repository
`FloatingMujocoEngine` specialization. Serialize the robot and scene through the
existing serializers. Before compilation, create a replaced scene artifact with:

- The existing physical hand root free joint retained.
- A separate world-level, geometry-free mocap body.
- A compliant weld between the mocap body and hand root.

Construct a specialized `FloatingMujocoRuntime` from that artifact, retaining the
existing workspace metadata and native name mappings. Install it through the
engine's normal runtime ownership mechanism so closing the environment also
closes cameras, viewers, and native state. Compile once before the first reset;
do not replace a live model underneath cached body/joint/camera indices.

Expose `set_tcp_target(pose)` and `tcp_pose()` on this specialized runtime. Convert
the desired TCP pose to a hand-root pose using
`T_world_root = T_world_tcp * inverse(T_root_tcp)` and update the mocap target.
Read the actual TCP pose from the dynamic hand, not from the commanded target.
Use existing torque/PD control for the finger joints.

Interpolate target translation and quaternion orientation at physics substeps,
with configured linear/angular speed limits. The physical hand interacts with
objects through contact. Moving the target must not teleport the book or write
drawer joint positions. Permit direct state placement only for initialization,
reset, and explicitly labeled isolated validation snapshots.

A mocap weld supplies external support and can exert large forces. Record weld
parameters, contact forces where available, and tracking error; the rollout does
not establish the wrench capability of an eventual arm. Explicit wrench limits
or an external-force controller can be a later extension. Fail on non-finite
state, excessive penetration, or sustained tracking error rather than continuing
with an invalid rollout.

On reset, initialize both physical root and mocap target to the same collision-free
pose, clear root velocity, restore finger state, and clear pending motion commands.
Ensure the restored root pose is correct before observations and task reset hooks
run. Preserve scene defaults, clocks, and task bookkeeping.

### 3. Preserve the task control loop

The annotation executor sets a Cartesian target, then advances through the
existing `env.step` using the current finger action. Let the specialized runtime
interpolate the root target during the physics steps. This preserves camera cache
invalidation, task evaluation, reward bookkeeping, time limits, and termination.

Do not advance only through raw `mj_step` calls: task evaluation would not advance
with the simulation. Retain the normal control timestep and task-specific physics
timestep initially; tune them after measuring stability and throughput. The
workstation object tasks currently request a 0.00005-second physics timestep, so
the execution budget must account for many physics steps per action.

For example, `WorkstationTransferTask.evaluate_task` checks containment, intended
support, absence of robot contact, low object velocity, and 0.3 seconds of stability.
Reusing that evaluator prevents a simple geometric placement assertion from
replacing the benchmark's stronger success condition. Keep hand geometry under
the normal `robot/` naming so contact ownership remains compatible.

### 4. Motion executor and assertions

`move_to` plans in the floating hand's SE(3) pose space, with the current finger
opening and carried-object geometry. Start with a collision-checked straight
translation plus quaternion interpolation; use an SE(3) sampling planner when
that path is blocked. Plan in copied simulator state. Check the connecting motion
with sufficiently fine or adaptive collision sampling, not only waypoint poses.
Execute the resulting path through the physical root controller. Report planning
failure separately from execution/tracking failure.

`run` accepts ordered TCP poses and optional timing, interpolates the supplied
path, and enforces position/orientation tolerances against measured TCP state.
Reject a discontinuous start rather than silently adding an unrecorded approach.
Track geometric progress with adjustable speed by default. Use per-phase allowed
contact rules for intended grasp/support interactions; retain physical contact
response during drawer pulling and object transport.

A carried-object collision model is a planning approximation based on an observed
grasp transform. It must not weld the physical book to the hand. Detect slip or
loss of grasp and refresh or reject the approximation.

Expose simulator-backed predicates for Python assertions, including grasp state,
articulation progress, containment, and canonical task success. Define grasp
evidence from finger contacts plus relative-motion stability over a configured
interval; a close command alone is insufficient. Record conditions and measured
values, stop a failed attempt, and return a fresh camera observation to the VLM.
An assertion observes state; it never changes state to satisfy the condition.
Monitor throughout a primitive when the condition must hold continuously.

### 5. VLM execution and observation interface

Reuse shared agent clients, image types, and `controller.observations.ObservationAdapter`
where useful. Expose camera RGB, measured TCP pose, finger opening, task/workspace
documents, and structured primitive results. Keep simulator state access for
assertion evaluation inside the executor; explicitly label any additional
privileged geometry supplied to the VLM.

Add a dedicated annotation code-execution tool. The existing
`controller/tools/python_tool.py` intentionally permits calculations only and
does not expose simulator or motion execution. Preserve that contract. The new
worker should call the annotation executor through a narrow RPC interface for
motion, gripper control, observations, and predicates, so generated code does not
receive raw runtime handles. Apply per-attempt execution and simulation budgets.
Record assertion calls/results, including failures; ensure acceptance checks run
even if generated code catches an assertion or omits final task success.

Viser can provide an optional scene/trajectory viewer and debugging controls. It
is not responsible for physics or required for headless VLM annotation.

## Output and codesign integration

Record requested motions separately from actual execution. Save the program,
resolved constraints, reference frames, hand/TCP calibration, tolerances, allowed
contacts, gripper actions, primitive boundary states, actual TCP samples,
assertion results, task metrics, and scene/asset identities. Store an object-relative
frame's resolution policy: resolve at primitive entry or recompute as an
articulation moves. Blindly following a live moving-object frame can change the
meaning of a demonstrated path.

Use isolated copies of the recorded boundary states for initial Stage 2 checks.
Resolve annotations into the candidate scene, then retain the agreed scores:

- `move_to`: `1` for acceptable endpoint IK, otherwise `0`.
- `run`: `0` if either endpoint fails IK; `0.5` if both pass but planning finds no
  path within budget; `1` if a collision-free endpoint connection is found.

These scores remain geometric screening. They do not certify strict trajectory
tracking or that the candidate opened the drawer. Stage 1 assertions stay labeled
as Stage 1 evidence; physical assertions are `not_evaluated` in Stage 2 until that
candidate is executed. Do not infer success from restoring an annotated state.

Reuse relevant geometry export and IK integration in `codesign/tools/kinematics.py`
and `reachability.py`. Those paths currently assume a modular Piper end effector
and a 0.13 m TCP offset; make hand compatibility explicit before generalizing them
to imported hands. Checkpoint state restoration must use semantic IDs rather than
copying floating-hand `qpos` arrays into a differently structured candidate robot.

## Implementation order and acceptance checks

1. **Scene and hand adapter.** Load one registered workstation task with the
   standalone Piper, no mounts, camera observations, and working logical finger
   controls. Repeated reset must restore the same scene and collision-free hand
   pose. First exercise the existing shelf-to-desk book task; the shelf-to-top-drawer
   sequence is currently a conceptual example, so confirm or add its canonical
   task definition before claiming benchmark validation for that exact task.
2. **Cartesian control.** Implement the mocap engine/runtime, measured TCP, reset,
   and bounded interpolation. Manually execute lift/rotation/finger motions and
   inspect contacts and tracking error before introducing the VLM.
3. **Program execution.** Add `run`, collision-planned `move_to`, gripper commands,
   assertions, recording, and deterministic replay. Exercise book pickup/release
   and a registered drawer-opening task. Require canonical task success and retain
   failed attempts for diagnostics.
4. **VLM annotation.** Connect cameras/documents to the dedicated code worker and
   allow iterative execution/revision. A generated successful program must replay
   from reset with recorded assets, controller settings, and scene selection.
5. **Codesign consumption.** Load saved primitive constraints and boundary scenes,
   evaluate the agreed IK/planning scores, and return per-primitive diagnostics
   with separate assertion evidence. Keep score aggregation and full arm execution
   as explicit later decisions.

The initial scope is one hand and CPU MuJoCo. SAPIEN, GPU runtimes, multiple
floating hands, and native persisted floating-embodiment schemas require separate
integration work. Automated tests are outside this planning change; the checks
above are acceptance scenarios for implementation.
