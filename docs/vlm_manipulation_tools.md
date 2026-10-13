# Manipulation tools for VLMController

`controller.tools.manipulation.create_manipulation_registry` connects actor tools
to the existing `manipulation_tools.client.Client`. It uses the HTTP client only;
GPU backends remain in the separate manipulation server environment.

All controller-side tool code lives under `controller/tools`. Each domain module
owns its input schema, `definition(tools)` registration factory, and implementation:
`perception/perceive.py`, `grasping/predict_grasp.py`, `motion/ik.py`, and
`motion/trajectory.py`. Incremental trajectory execution lives in
`motion/execution.py`; joint inspection and debug commands live in `motion/joints.py`.
The `manipulation` package prepares cached robot assets and assembles these tools
with their shared configuration, HTTP client, and artifact store. Tool names and execution behavior are unchanged.

Import common protocol types and `ToolRegistry` from `controller.tools`.
The former `controller.vlm_tools`, `controller.joint_tools`, and
`controller.manipulation` module paths have been removed; use
`controller.tools`, `controller.tools.motion.joints`, and
`controller.tools.manipulation`, respectively. Shared geometry and artifacts are
available from `controller.tools.geometry` and `controller.tools.artifacts`.

| Actor tool | Service endpoint | Behavior |
| --- | --- | --- |
| `perceive` | `/v1/sam3/batch` | Segment 1–4 cameras × 1–4 texts in one request and native model batch; associate measured surfaces and return world-space object clouds. |
| `grasp` | `/v1/grasps` | Generate candidate grasp poses and transform them to world-frame tool poses. Does not move or close the gripper. |
| `ik` | `/v1/ik` | Check target poses using measured joints; return solutions and collision scope without moving. |
| `trajectory` | `/v1/trajectory` | Plan and execute bounded trajectory chunks; `execute: false` requests planning only. |

SAM3 point-cloud results also report world-space visible centroids and robust
1st/99th-percentile bounds. These describe observed surfaces, not hidden geometry.
Grasp results name the approach direction, world tool pose, and an 8cm retracted
pregrasp pose. Native grasp +Z is the approach axis and +X is the closing axis.

`grasp` supports `learned` (the default), `axis_aligned_box`, and `parallel_jaw`.
Confidence ranks predicted grasp quality, not arm reachability. Candidates remain
collision unchecked until tested with IK/planning. Check both the contact target
and the pregrasp/clearance target. If the retained candidates are all unreachable,
request more learned samples and retain more candidates (for example,
`num_grasps=128, top_k=64`), or obtain a cloud from another view. A higher
confidence score does not guarantee a usable approach or placement path.

With pad-center and jaw-width calibration, learned grasps now prioritize
candidates with observed points in the closing region. `prediction_index`
preserves their original model index; use the returned list index for planning.
`observed_contact_support` is a coarse occupancy diagnostic, not proof of
antipodal contact or collision clearance. Unsupported candidates remain available
because occluded surfaces may be missing. If all lack support, refresh perception
or request more samples.

For an observed shallow learned prediction, optional `approach_depth` in `grasp`
advances candidates along their own approach axes (metres, 0–0.04, default 0).
Prefer supported candidates without compensation first, then a small justified
adjustment such as 0.01. The resulting reference includes the depth in all target
poses, pregrasps, previews, and placement; do not add it again in `trajectory`.
Scores remain the original model confidences. A blanket 2–4cm shift can move a
valid grasp past the object or into its support.

When supplied by the environment, `current_robot_state.gripper_state` and joint
tool results expose measured finger positions, velocities, and ranges separately
from commanded gripper values. Continue necessary closure while holding the arm
if fingers are still closing; a completed command interval is not completed
closure. Verify object motion during the lift before attempting placement.

`axis_aligned_box` uses observed world bounds and calibrated finger pads for
upright boxes aligned with the world axes, with visible top and sides. It tries
horizontal jaw axes and tilted downward approaches, prioritizing radial
approaches to reduce wrist folding. Avoid it for rotated, irregular, or heavily
occluded objects. Screen contact, short vertical clearance, and placement poses
before choosing a candidate.

`parallel_jaw` fits the calibrated pads to bounds in the frame specified by
`approach_direction_world` and `closing_axis_world`. Both vectors must be nonzero
and perpendicular. It generates one candidate and checks the observed width
against the registered opening. `contact_offset_world` can adjust the observed
contact center by up to 2cm per world axis. These explicit arguments are only
available with `parallel_jaw`. Geometric proposals still need IK, collision
checks, and verification that contact retains the object or handle.

The 3D viewer draws pose axes at the native grasp origin. When pad calibration
is available, its illustrative jaw marker is offset to the registered contact
center and uses the registered maximum jaw opening. It is a pose glyph, not a
mesh collision model. Without calibration, only pose axes are drawn.

Both `ik` and `trajectory` accept `offset_world` and, with a `grasp_ref`,
`pregrasp_distance` and `support_points_ref`. A support reference translates the
original grasp so the source bounds are centered over the support and their
bottom is 3mm above its top. This assumes the object has not slipped and its
orientation is preserved. Check pickup, clearance, and placement reachability
before choosing a grasp; refresh support perception before placing. A nonzero
world Z offset provides clearance above the calculated placement.

Joint-space pregrasp trajectories also validate the Cartesian continuation to
the unretracted grasp before choosing an endpoint IK branch. This applies to
both single and batch planning. The service receives `approach_pose` for a single
target, or an equally sized `approach_poses` list for a batch. It executes only
the requested pregrasp trajectory; the actor still commands the final approach
and gripper closing separately. A reachable pregrasp alone is not enough to
establish that the grasp is reachable from that posture.

The actor receives earlier subgoals' calls in `previous_tool_history`, allowing
references to survive subgoal changes. Earlier geometry can become stale. Full
tool outputs are retained for debugging; model payloads omit repeated service
version metadata and redundant pose representations.

`trajectory(cartesian=true)` follows short Cartesian segments with interpolated
orientation and continuous IK branches. It fails if a segment is infeasible;
it does not silently substitute an unconstrained joint path. Ordinary motion
first tries collision-checked joint interpolation to nearby equivalent revolute
solutions, then a bounded trajectory-optimization attempt. This avoids multi-turn
joint solutions and long graph-search retries monopolizing the service worker.
Execution resamples collision-check paths by cumulative joint distance, with
smooth acceleration/deceleration, instead of spending a control step on every
dense collision sample. `speed_scale` (0.05–1) reduces the configured rate for
precise approaches. The service checks the resampled commands for collisions.
IK and trajectory endpoints use 1mm / 0.01rad planning tolerances, leaving
tracking headroom beneath the automatic runner's 3mm / 0.03rad execution
tolerances. Holding inaccurate IK joint targets cannot remove Cartesian error.

## Setup

Run `uv sync --locked` in the repository root. The root project installs the
local `manipulation-tools` client package without its GPU/server extras. Start
the manipulation service separately as described in
[the service documentation](manipulation_server.md). SAM3 also needs the server's
SAM3 extra and checkpoint. Each tool's service errors are returned to the actor
as failed tool results, including the service error code and retryable flag.

Use `prepare_robot` and `setup_manipulation` for automatic setup, or register the
robot and prepare a collision scene before calling the lower-level
`create_manipulation_registry`. Registration, asset loading, and scene creation
are configuration work; the actor is not given tools to change them.

### Cached robot preparation

```python
from controller.tools.manipulation import (
    ExecutionConfig, prepare_robot, setup_manipulation,
)

prepared = prepare_robot(
    robot="robot.yaml",
    mount="mount.yaml",
    workspace=workspace,  # Resolved workspace defining the mount regions.
    cache_dir="./.cache",
)
tools = setup_manipulation(
    prepared=prepared,
    server_url="http://127.0.0.1:18765",
    scene=static_obstacles,
    execution=ExecutionConfig(chunks=1024),
)
```

`robot` accepts a modular robot YAML path, `RobotSpec`, or resolved
`CompositeRobot`. Automatic preparation currently supports one Gloria M gripper.
Prepare its generated assets first as described in [manipulation tools](manipulation_tools.md).
`mount` accepts a mount YAML path, resolved `RobotMount` or tuple of mounts, or a
world pose dictionary with `position` and `quaternion_wxyz`. A resolved world pose
needs no workspace argument. Workspace-relative mounts require the resolved
workspace; a mount file alone does not define a world position.

For a resolved robot, provide authored `initial_joints` when its initial pose
matters. YAML inputs obtain these defaults from the robot and mount declarations.
Otherwise defaults use the robot's zero pose and open gripper targets. Secondary
mount constraints are solved before export. Optional `active_joints` and
`joint_map` override the inferred non-gripper joints and identity name mapping.
The examples use `env.initial_pose`, never live measured positions, for defaults.

The default cache root is `./.cache`, relative to the working directory:

```text
.cache/
    robots/<hash>/
        manifest.json
        robot.urdf
        meshes/*.obj
        registration.json
        manipulation-metadata.json
    mounts/<hash>/
        manifest.json
        placement.json
```

Robot identity includes resolved geometry, mesh contents, registration inputs,
robot-specific metadata, and the exporter version. Placement has a separate key.
Manifests checksum generated files; incomplete or damaged entries are rebuilt
under a process lock. `registration.json` stores a relative asset root, while
`prepared.registration` supplies the absolute path required by the service.
`prepared.directory`, `prepared.metadata`, and `prepared.world_from_base` expose
the prepared artifacts. An exporter change that changes generated output must
increment `EXPORT_VERSION` in `preparation.py`.

The generic `evaluation/runner.py` runner uses this API automatically. It prepares the
resolved environment robot with authored initial joints, registers static scene
geometry, and provides fresh camera and robot pose observations. Use `--cache-dir`
and `--manipulation-url` to select the cache and service; `--joint-tools-only`
skips manipulation setup. `--manipulation-config` retains the explicit existing
registration override. Shared simulator adapters live in
`controller.tools.manipulation.simulation` and are also used by the examples.

`setup_manipulation` checks service readiness, registers the cached robot, waits
for preparation, and registers the supplied obstacle list with a unique session
ID. `scene=None` omits the scene; `scene=[]` registers an empty scene. It returns
a `ToolRegistry` for the controller. Each call assembles `ManipulationConfig` in
memory; runtime configuration does not change cached files. Camera calibrations
can be supplied separately and remain overridden by fresh observation calibration.

Service preparation still lives under the server's `paths.data_dir/service` and
is reused through its existing registration identity. The server must be able to
read the cached URDF and meshes. Moving the cache to another absolute path can
change service registration identity. Scenes retain the service's expiry policy;
call setup again for a new session rather than reusing old scene IDs.


```python
from controller.tools.manipulation import ManipulationConfig, create_manipulation_registry
from controller.vlm import VLMController


def build_controller(context, planner, actor, robot_setup, initial_logical_actions):
    config = ManipulationConfig(
        server_url=robot_setup["server_url"],
        kinematics_id=robot_setup["kinematics_id"],
        gripper_id=robot_setup["gripper_id"],
        joint_map=robot_setup["joint_map"],
        world_from_base=robot_setup["world_from_base"],
        tool_from_grasp=robot_setup["tool_from_grasp"],
        scene_id=robot_setup.get("scene_id"),
        session_id=robot_setup.get("session_id"),
        camera_calibrations=robot_setup.get("camera_calibrations", {}),
    )
    return VLMController(
        context,
        planner=planner,
        actor=actor,
        tools=create_manipulation_registry(config),
        initial_logical_actions=initial_logical_actions,
    )
```

Use a fresh registry per episode. `ManipulationTools(config)` exposes both
`.registry` and `.artifacts` when the application needs to inspect or seed large
artifacts. Both constructors accept `client=` for an existing service client.

Required robot configuration:

- `joint_map`: every registered active joint mapped to its public observation and
  action ID, e.g. `{"shoulder": "assistant/shoulder"}`. Include only physical
  joints, not logical gripper actions. The adapter reads their measured values
  from `context["joint_ids"]` and `obs["joint_position"]` on each planning call.
- `world_from_base`: actual pose of the registered base in the world. For a moving
  base, provide fresh `obs["manipulation_obs"]["world_from_base"]`; it overrides
  the configured fixed pose. The adapter does not infer a moving base pose.
- `tool_from_grasp`: the same calibration used in the robot registration. Grasp
  proposals use the native gripper frame; IK and trajectories target the registered
  tool link. Their conversion is
  `world_from_tool = world_from_object * object_from_grasp * inverse(tool_from_grasp)`.
- `scene_id` and `session_id`: optional registered scene and its owner. Without a
  scene, the service reports environment collisions as unchecked. Its result
  does not cover moving objects that are absent from the registered scene.

All poses contain `position: [x, y, z]` in metres and
`quaternion_wxyz: [w, x, y, z]`, with a unit quaternion. Base/grasp transforms are
required explicitly; identity is valid only when those frames actually coincide.

## Unified perception and observed geometry

Use `perceive` for both single-camera segmentation and multiview object clouds:

```json
{"action": "tool", "tool": "perceive", "args": {"cameras": ["front", "left", "right", "wrist"], "texts": ["red cup", "stapler"], "max_objects": 8}}
```

`cameras` and `texts` are always arrays, each with 1–4 entries. Cameras must be
unique. All images, aligned depth, and camera transforms come from the same
observation. The controller sends one `/v1/sam3/batch` request containing four
images and two texts; the server encodes the images together, encodes the texts
once, and runs a single grounding batch of eight image/text pairs. Each image is
sent once. `max_objects` applies per camera/prompt, defaults to 8, and accepts
1–100. `confidence_threshold` defaults to 0.5.

`output.results` follows prompt order. Each entry contains:

- `index`, `text`, and `views` in camera order. Each view includes `status`
  (`ok` or `no_detection`) and `detections` with `detection_id`, score, pixel box,
  `mask_ref`, and an optional source `points_ref`.
- `objects`, each containing an `object_id`, contributing `detection_ids`,
  `cameras`, `association_status`, and an optional **world-space** `points_ref`,
  actual stored `point_count`, and observed geometry. Pass this reference to
  `grasp`. Single-view objects remain usable.
- `ambiguities`, listing competing or inconsistent matches kept separate.

`association="auto"` is the default. It groups only detections from the same
prompt with sufficient bidirectional surface proximity and compatible depth-aware
mask reprojection. Every pair in a group must agree, and a group may contain only
one detection per camera. This prevents transitive chains and competing matches
from silently merging distinct objects. Geometry tolerances are independent of
`voxel_size` (default 0.002 metres, range 0.0005–0.01). Non-overlapping surfaces may
remain separate even if they belong to the same object. `association="none"`
disables grouping. Cross-prompt deduplication and persistent tracking are not
performed; IDs belong only to this result.

Fusion voxel-averages measured world points. If this would leave fewer than 32
points, it preserves the source samples instead to satisfy the grasp input
contract. Output clouds are capped at 16,384 points. Geometry summaries describe
those stored samples, not hidden object surfaces.

Each camera gets one preview containing prompt panels stacked in prompt order,
so four cameras still fit the four-image tool-preview limit. Masks and clouds
remain in episode-local artifacts, not base64 in actor history. The result also
contains `perception_ref`, `observation_step`, and request/version provenance.
Artifact capacity is checked against actual detection counts before any writes;
reduce cameras, prompts, or `max_objects` if the result would exceed capacity.

For ambiguous matches, inspect previews and retry `perceive` with a more specific
prompt or a subset of cameras.

Zero detections is a successful result with empty object lists. Missing depth or
invalid calibration yields masks with `points_unavailable`; it never fabricates
3D geometry. Missing/invalid RGB or a failed/malformed server response fails the
request explicitly rather than silently omitting a requested camera.

`perceive` is the only registered perception tool. `sam3`, `multiview`, and
`fuse_detections` are internal helpers and are not available to the actor.

To generate `points_ref` values as well, provide aligned
`obs["camera_depth"][camera]` and calibration of the same camera image:

```python
calibration = {
    "intrinsics": [[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]],
    "resolution": [640, 480],
    "world_from_camera": {
        "position": [0.0, 0.0, 1.5],
        "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
    },
    "near_m": 0.01,
    "far_m": 10.0,
}
```

These numbers illustrate the format; supply real calibration. Camera coordinates
are optical coordinates: x right, y down, z forward. Depth must be axial z depth
in metres, not ray distance or a normalized depth buffer. Camera conventions must
be converted before supplying `world_from_camera`.

Use `config.camera_calibrations[camera]` for a fixed camera, or supply the complete
calibration in `obs["camera_calibration"][camera]` for the current observation.
The latter overrides static configuration and supports moving cameras. Resolutions
must match; calibration is not resized automatically. Invalid depth, nonpositive
depth, and near/far clipping values are excluded. At least 32 valid masked points
are needed; clouds above 16,384 points are deterministically subsampled.

SAM3 works with RGB alone. If calibrated depth is unavailable or projection fails,
the segmentation result includes `points_unavailable` and no `points_ref` for that
object. It never fabricates a 3D cloud. Depth-enabled cameras must be configured in
the environment; this integration does not change camera rendering settings.

## Grasp and IK

Use the selected `perceive` object's `points_ref` directly with `grasp`.
Capture steps remain in outputs to help identify stale references after motion.

Exact RGB/prompt segmentation requests are cached in a bounded episode-local
cache. Every use reprojects the mask using current depth and calibration, so a
moving camera or changed depth cannot reuse an old world transform.

Support-relative placement uses the original grasp's object cloud and assumes
that the object has not rotated or slipped relative to the gripper. Visually
verify retention and orientation after pickup and carrying. If the object shifts,
the original bounds no longer describe its held geometry; regrasp or plan an
explicit world-frame `final_pose` using fresh observations and the measured tool
pose rather than relying on the original support-relative placement.

Pass a `points_ref` returned by SAM3:

```json
{"action": "tool", "tool": "grasp", "args": {"points_ref": "points_2", "top_k": 8}}
```

Reference strings in these examples are illustrative. The actor must use the
actual references returned by earlier calls. The cloud includes its camera-frame
coordinates and captured world transform, so later observations cannot silently
change the frame used for those points. Scene objects can still move; the actor
must request fresh segmentation when old geometry is no longer applicable.

Alternatively, the application can call
`tools.artifacts.store_points(points, frame_id="object", world_from_object=pose)`
to register observed geometry. The actor can also provide measured `points`
directly, but must then include `frame_id` and `world_from_object` in its arguments.
Inline points and `points_ref` are mutually exclusive.

Grasp output contains `grasp_ref`, native poses, confidence scores, and
`world_tool_pose` for each candidate. These proposals remain collision unchecked.
No gripper closing action is part of this tool.
Grasp results include an orthographic point-cloud preview of up to eight candidate
poses in the cloud's native frame. Red/green/blue axes denote native X/Y/Z; numeric
IDs match the candidate list. The preview is neither gripper collision geometry
nor evidence that a candidate is reachable. The actor retains at most six tool
preview images per subgoal, labeled with call IDs and tool-call steps.

```json
{"action": "tool", "tool": "ik", "args": {"grasp_ref": "grasps_3", "indices": [0, 2]}}
```

IK also accepts `targets`, a list of explicit world-frame tool poses. Robot IDs,
joint measurements, base pose, and collision scene are injected by the adapter;
the actor cannot override them. With selected grasp candidates, IK solution index
zero refers to the first selected candidate, not necessarily grasp index zero.
The output includes `grasp_indices` to preserve that mapping. If no solution is
reachable, the result is an error with the service's solution details retained.

## Trajectory planning and execution

```json
{"action": "tool", "tool": "trajectory", "args": {"grasp_ref": "grasps_3", "grasp_index": 2}}
```

Alternatively pass `final_pose` as a world-frame tool pose. Setting `execute` to
`false` makes this a planning-only call: the result includes a `trajectory_ref`
for the returned action chunk, with no environment action emitted. A later
execution request replans from current measurements; stored plans are not replayed
from potentially stale joint states.

Execution starts planning on its first `advance(obs)`, then yields one physical
joint-target mapping per environment step. `VLMController` converts these to
normalized robot actions, preserving logical gripper commands and holding all
other joints at their measured positions. It does not clip invalid trajectory
targets: the full chunk is checked for joint names, physical limits, target-rate
limits, and the environment's control frequency before emitting its first action.

The service's `truncated` flag means the chunk does not cover the entire motion.
After applying the last action in such a chunk, the execution requests another
chunk from fresh measured joints. The actor is not invoked between those chunks.
Planning uses `1 / context["control_timestep"]`, never a model-selected frequency.

After the final nontruncated chunk, execution waits for measured joints to reach
the last target. It can hold that target for a bounded number of settling steps.
Success reports `endpoint_reached` and joint errors; it does not claim object
grasp, release, or task success. The actor still decides whether the subgoal is
finished using tool results and new images. A separate gripper primitive is needed
to physically open or close the hand.

Configuration defaults:

| Option | Default | Meaning |
| --- | --- | --- |
| `chunks` | 16 | Maximum target samples per service request; the actor can override within 1–4096. |
| `max_chunks` | 32 | Maximum service planning calls for one trajectory execution. |
| `max_joint_angle_target_change` | 2 | Service target-rate limit; angular joints use rad/s. |
| `joint_tolerance` | 0.01 | Maximum absolute joint error; radians for angular joints, metres for linear joints. Tune for the embodiment. |
| `max_settle_steps` | 20 | Maximum extra target-holding steps after the final chunk. |
| `tool_position_tolerance` | null | Optional measured TCP translation tolerance in metres, required in addition to joint settling when proprioceptive tool pose is supplied. |
| `tool_rotation_tolerance` | 0.03 | Measured TCP orientation tolerance in radians when tool-pose checking is enabled. |
| `deadline_seconds` | 120 | Server operation deadline; the default HTTP read timeout is five seconds longer. |

`evaluation/runner.py` automatic setup uses the simulation execution policy: 1024-sample
chunks, 0.8 rad/s, 0.003 joint tolerance, 120 settling steps, and 0.003m measured
tool tolerance. It also enables bounded joint tracking correction. Explicit
manipulation JSON retains its own execution settings.

Environment budget exhaustion interrupts the active execution without issuing
another service request or action. Service errors, invalid chunks, and exhausted
execution limits produce tool failures for the actor to inspect or replan.

## Artifacts and testing

`ArtifactStore` retains up to 256 entries by default and evicts least recently
used entries. References are private to one registry/episode. An expired or
incorrectly typed reference produces an explicit tool error. Configure a larger
store for longer histories; SAM3 requires capacity for at least twice the requested
`max_objects` so new masks and clouds are not evicted within the same response.

```bash
uv run --locked python -m unittest tests.test_manipulation_registry tests.test_vlm_controller tests.test_vlm_agents tests.test_vlm_runner
```

Adapter tests use the actual lightweight client's endpoint/encoding methods with
a fake request transport and validate outgoing bodies against the service's
request models. They exercise RGB-D projection, frame conversion, all four tools,
multi-step motion, replanning from measurements, error propagation, gripper holds,
and environment budgets. They do not require GPU inference or claim to validate
the quality of a learned grasp or collision geometry.
