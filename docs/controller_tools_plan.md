# Controller tools protocol and cube-stacking pipeline

Status: the package/domain reorganization is implemented. Protocol/result validation
extensions, automatic runtime setup, and the complete stacking pipeline below remain
proposed; this refactor does not validate a stacking run. See
[the current tool guide](vlm_manipulation_tools.md) for implemented APIs.

## Starting point before the package refactor

- `controller/vlm_tools.py` defines registration, input JSON schemas, and incremental
  executions. Outputs are JSON-compatible but lack per-tool schema validation.
- `controller/manipulation/registry.py` combines SAM3, grasp, IK, configuration,
  client ownership, and registration. Geometry, artifacts, and trajectory execution
  are already separate modules worth preserving.
- `TrajectoryExecution` already executes one target per simulator step, requests
  another chunk from measured joints when truncated, and checks final joint error.
- `controller/joint_tools.py` provides inspection and bounded joint/gripper commands.
  Gripper command state should have one owner shared with motion execution.
- `controller/observations.py` adapts images for agents; it is not a tool definition.
- `examples/experiments/cube_stack_setup.py` already exports/registers a single Gloria robot and
  waits for readiness. This setup is example-specific and has no collision scene.
- `examples/experiments/cube_stack_vlm.py` wires real tools into a VLM loop, but its deterministic
  smoke mode only holds joints. It is not a validated stacking pipeline.

## Proposed package boundaries

```text
controller/
    vlm.py
    observations.py                 # agent observation adapter stays here
    integrations/
        byorobotsim.py              # asset export and sensor adapter; runner only
    pipelines/
        cube_stack.py              # explicit task state machine using registered tools
    tools/
        __init__.py                 # small public API
        protocol.py                # ToolDefinition, ToolExecution, ToolTick, ToolResult
        registry.py                # registration, validation, dependency resolution
        runtime.py                 # episode lifecycle, shared services, command state
        contracts.py               # poses, refs, errors, execution status
        artifacts.py                # typed, episode-scoped large data
        geometry.py                 # frame transforms and common geometry
        services/
            manipulation.py        # session around existing HTTP Client
            robot.py               # RobotSpec and resolved RobotBinding
        perception/
            sam3.py                # segmentation input/output models and implementation
            extract_object.py      # segmentation + calibrated depth projection
        grasping/
            predict_grasp.py       # candidates and calibrated tool poses
            gripper.py             # open/close primitive and completion evidence
        motion/
            ik.py
            trajectory.py          # planning and typed action chunks
            execution.py           # execution, continuation, cancellation
            joints.py              # joint inspection and debug commands
```

Each tool module owns its request model, output model, and definition factory.
Shared contracts hold only genuinely shared types. The server package retains GPU
backends and HTTP wire contracts; controller tools do not duplicate its HTTP client.
Domain modules never import `VLMController` or simulator objects.

## Registration and automatic setup

Proposed application API (illustrative, not currently available):

```python
with ToolRuntime(context=context, config=tool_config) as runtime:
    runtime.register(
        extract_object,
        predict_grasp,
        solve_ik,
        plan_trajectory,
        execute_trajectory,
        move_to,
        set_gripper,
    )
    controller = VLMController(
        context,
        planner=planner,
        actor=actor,
        tools=runtime.registry,
        initial_logical_actions=initial_logical_actions,
    )
```

Registration declares dependencies without network side effects. Entering the
runtime and registering tools schedules their dependencies; registry preparation
at controller construction resolves them once before the control loop. An explicit
`runtime.prepare()` supports early diagnostics. Local tools require no server;
SAM3 requires no robot registration. Avoid both eager GPU dependencies and a long
robot preparation call hidden inside the first motion tick.

`ToolConfig` contains service address/timeouts, optional `RobotSpec`, camera
configuration, execution limits, and scene policy. `RobotSpec` supplies exported
URDF/assets, active/locked joints, tool/base links, joint mapping, gripper identity,
and calibrated `tool_from_grasp`. Registration cannot infer these from tool names.
The runner's simulator integration produces this data; no environment reference
enters the controller or tool context.

One `ManipulationSession` per runtime:

1. Check service readiness and required capabilities with a bounded deadline.
2. Discover `/v1/grippers`; verify the requested gripper and calibration/version.
3. Register the kinematic specification using existing `Client.register`, then
   await readiness. Alternatively validate an explicitly supplied existing ID.
4. Produce a `RobotBinding` with resolved IDs, maps, transforms, and versions.
5. Create a configured collision scene, retaining its owner/revision. Inject fresh
   measured joints and base pose into every motion request.
6. Close owned resources on exit. Delete only episode-owned scenes and retire only
   registrations whose ownership permits it; never retire caller-supplied IDs.

Cache preparation within a runtime by specification/asset content fingerprint,
not only path. Changed assets or gripper calibration invalidate the binding.
If the server loses registration, invalidate pending plans before bounded
re-registration and replanning. Never silently replay an old plan after recovery.

The current server exposes gripper discovery, not arbitrary gripper registration.
For supported grippers, initialization means validation and binding during robot
registration. Adding a new gripper requires server-side assets/model support and
an explicit future API; it cannot be implemented by inventing a client endpoint.
URDF paths must be server-readable; remote asset upload is not currently supported.

## Tool protocol and validated contracts

Extend the existing incremental protocol rather than replace it with a second loop:

- `ToolDefinition`: stable name/version, description, input model, output model,
  dependency declarations, effect (`read`, `plan`, `act`), and execution factory.
- `ToolExecution`: `advance(observation) -> ToolTick`, plus `cancel(reason)` for
  pending execution cleanup. Completion is terminal and cannot emit more actions.
- `ToolTick`: exactly one action command, terminal result, or pending-work status.
  A pending status produces a bounded hold if asynchronous service work is enabled;
  the simulator clock and episode budget must still be accounted for.
- `ToolResult`: success with validated output, or structured failure containing
  `code`, `message`, `retryable`, and optional validated diagnostic details.
- `ToolContext`: immutable public metadata plus explicit runtime services. Keep
  service handles outside the deep-copied JSON/public controller metadata.

Use typed models as the source for schemas and runtime validation. Validate both
arguments and outputs at the registry boundary. Provider-facing input schemas and
actor-readable output descriptions derive from these models. Keep provider-specific
schema conversion in the agent adapter; do not make every tool depend on it.
Existing lightweight server contracts remain authoritative for wire payloads.

Common conventions:

- `Pose`: position in metres, unit `quaternion_wxyz`, explicit reference frame.
  `T_A_B` maps B-frame coordinates to A-frame coordinates.
- `ObservationRef`: episode ID, capture step/time, selected camera IDs and
  calibration versions. RGB, depth, intrinsics, and extrinsics must be aligned.
- `ArtifactRef`: opaque ID with kind, episode, capture provenance, and version.
  Arrays remain in an artifact store; actors receive summaries and references.
- `JointState`: named measured positions (radians/metres), timestamp, robot binding.
- `ActionChunk`: ordered named joint targets, control timestep, start joint state,
  target pose, binding/scene versions, truncated flag, and planning provenance.
- `ExecutionReport`: completed/interrupted/failed, consumed steps/chunks, measured
  endpoint errors, and collision scope. Motion completion is not grasp/task success.

Pin referenced artifacts for active operations so LRU eviction cannot remove their
inputs. Release them at completion/cancellation. Reject cross-episode references,
wrong kinds, stale calibration, and invalid/nonfinite values explicitly.

| Tool | Actor input | Validated successful output |
| --- | --- | --- |
| `segment_object` | camera, text, detection options | mask refs, scores, boxes, observation ref; zero detections allowed |
| `extract_object` | cameras, text, optional detection selection | object candidates with object/points/mask refs, point count, frame, bounds, provenance |
| `predict_grasp` | points ref, candidate limits | grasp ref, ranked candidate IDs, native grasp poses, world tool poses, scores, collision scope |
| `solve_ik` | target poses or grasp candidate refs | per-candidate feasibility, joint solutions, candidate mapping, collision scope |
| `plan_trajectory` | target pose or candidate ref, chunk limit | plan ref, action-chunk ref, truncation, duration, start-state and scene metadata |
| `execute_trajectory` | plan ref, continuation policy | execution report after all requested motion/settling, or structured failure |
| `move_to` | target pose or candidate ref | execution report; composes plan and execute with automatic continuation |
| `set_gripper` | gripper name, open/close, bounded settling options | commanded state, measured evidence if available, timeout/contact status |
| `inspect_joints` | no arguments | measured positions, limits, last gripper commands |

Raw images/depth are supplied by observations, not copied into model arguments.
Python callers use the same contracts through observation/artifact references.
`extract_object` requires depth and calibration: unlike RGB-only segmentation it
must not claim success for a selected object without a usable cloud. Return a
specific no-detection/ambiguous-object/insufficient-depth failure as appropriate.
Multiple detections are not silently treated as the same object.

Start with one calibrated camera. Multi-view support transforms points into one
world frame, checks capture timing and object association, and fuses only matching
instances. A text match alone is insufficient evidence to concatenate clouds.

Grasp candidates use the existing conversion:
`world_from_tool = world_from_object * object_from_grasp * inverse(tool_from_grasp)`.
Keep grasp score, IK feasibility, and collision validity as separate fields.

## Motion continuation and simulator execution

Planning must use measured joint configuration, not merely current tool pose:
multiple joint configurations can yield the same pose. Inject current joints from
observations; the actor only chooses the target and permitted options.

`plan_trajectory` never moves. `execute_trajectory` validates the entire chunk
before its first target: joint names, physical/rate limits, timestep, measured
start-state tolerance, binding version, and scene revision. On staleness, either
return a specific failure or replan if that policy was requested explicitly.

Execution emits one target per `control(obs)`/`env.step(action)` cycle. Only the
runner calls `env.step`; tools cannot step or inspect the simulator directly.
After the final emitted target, inspect the subsequent observation:

1. If truncated, request the next chunk toward the same target using fresh joints.
2. If complete, wait within bounded settling limits for measured endpoint tolerance.
3. Stop on tracking deviation, invalidated scene, timeout, cancellation, or budget.

The existing server has no persistent trajectory cursor. Continuation currently
means replanning from measurements, not resuming an exact server-side trajectory.
Bound chunk count, elapsed time, and lack of progress. Preserve logical gripper
commands and hold unaffected joints through a single runtime command-state owner.
Only one motion execution can control a given robot at once.

The actor normally sees one running `move_to` followed by its terminal report;
it need not issue a tool call per chunk. The viewer may expose chunk progress.
After interruption, a new execution must check/replan from current measurements,
never advance an old cursor as though unexecuted actions occurred.

## Complete cube-stacking pipeline

Implement `controller/pipelines/cube_stack.py` as a deterministic state machine
using the same registered tools. This gives a reproducible integration test before
asking a VLM to choose transitions. Then expose the identical tools to the actor
and provide the pick/place procedure in its task guidance.

1. **Observe:** extract red source and green destination from calibrated RGB-D.
   Estimate source geometry and destination top surface with uncertainty. Reject
   missing/ambiguous geometry and obtain another view when needed.
2. **Choose grasp:** predict candidates, construct approach poses using the
   calibrated gripper approach axis, check IK and collision feasibility, and choose
   a reachable candidate. Open the gripper.
3. **Approach:** `move_to(pregrasp)` and then a controlled grasp approach. Use a
   Cartesian/waypoint constraint for the final approach; endpoint-only planning
   does not guarantee an appropriate approach direction.
4. **Grasp:** close the gripper, wait for bounded settling, lift, and inspect fresh
   observations for evidence that the source moved with the hand. A close command
   alone is not evidence of grasp success. Retry within a configured attempt budget.
5. **Place target:** refresh destination geometry. Estimate the carried object's
   pose relative to the tool. If `T_tool_object` is that relation, compute
   `T_world_tool_goal = T_world_object_goal * inverse(T_tool_object)`.
   Set the object goal from the destination top plane and source dimensions;
   do not reuse the grasp pose as a placement pose.
6. **Transport:** move above the destination with clearance, then descend along a
   constrained placement path. Account for the carried object in collision checks.
7. **Release:** open, settle, and retreat clear of the stack.
8. **Verify:** use fresh observations to check placement/alignment and stability
   across multiple steps. The runner independently records evaluator task success.
   Controller completion and evaluator success remain distinct.

For this to be a reliable full pipeline, extend service contracts/backends where
needed: constrained approach/descent, carried-object collision geometry, and
explicit intended-contact policy for grasping/placement. The present endpoint
trajectory API does not represent these. Static scene obstacles alone do not
solve carried-object collision checking. Report limited collision coverage until
these capabilities exist; do not label the resulting plan fully collision checked.

## Implementation order and acceptance

1. **Protocol/package migration:** existing behavior now lives in `controller/tools`
   with domain-local definitions and schemas. Repository callers use the new paths;
   the old modules were removed instead of keeping compatibility imports. Typed
   input/output model extensions remain to be implemented. Verify existing controller and
   manipulation tests, schema rejection, duplicate registration, and error handling.
2. **Lifecycle:** extract simulator export/sensor wiring, add runtime dependency
   preparation, gripper discovery, robot binding, readiness deadlines, ownership
   cleanup, and fake-client tests for failure/recovery and initialization exactly once.
3. **Domain tools:** split SAM3/extraction/grasp/IK; add explicit gripper control and
   shared command state. Test geometry/frame provenance, ambiguous detections,
   missing depth, and artifact lifetime.
4. **Motion protocol:** separate planning/execution and add `move_to`; retain fresh
   measured-state continuation. Test stale plans, multi-chunk progress, failed
   tracking, cancellation, settling, and budget exhaustion with no extra action.
5. **Pick/place capabilities:** implement/test constrained approach, object-relative
   placement, contact policy, and carried geometry in server and adapters together.
6. **Real pipeline:** wire the deterministic cube state machine into the example,
   then run the VLM variant using the same registry. Preserve hold-only smoke mode
   as a plumbing check with its existing limited claims.

Use mocked transport tests for contracts and control sequencing, then a real
service/simulator integration run for grasp/motion quality. Record seed, robot and
backend versions, tool calls, chunks, images/video, failures, and evaluator outcome.
Demonstrate at least one execution spanning multiple chunks and measure stacking
success over a declared seed set. Neither mocked tests nor a successful endpoint
call constitute proof that the full cube-stacking task works.
