# Manipulation server and candidate 12 demo

The local v1 service loads one trained GraspGenX model and serializes preparation,
grip sampling, collision filtering, and cuRobo IK on one GPU worker. The Python
client uses only the standard library and works in the simulation environment.

## Run

Complete the asset and Gloria setup in [manipulation_tools](manipulation_tools.md),
then, from the repository root:

```bash
uv sync --project manipulation_tools --extra server --extra gpu --locked
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools --extra server --extra gpu --locked manipulation-server \
    --config manipulation_tools/configs/demo.yaml
```

The demo config listens on `http://127.0.0.1:18765`. The existing `local.yaml`
uses the default port 8765. Use one process, without `--workers` or reload.
`GET /health/live` responds while models load; `GET /health/ready` returns 503
until initialization succeeds. Native failures close GPU admission until restart.
Open `/docs` for interactive request schemas, or `/openapi.json` for the API.

Restart the service after changing its Python code, including request contracts;
an editable install does not reload a running process. Controller setup checks
the live trajectory schemas for `continuation_poses` and
`continuation_pose_sequences` and stops with `incompatible_server` if they are
missing. Repeated `malformed_input` / `extra_forbidden` errors for these fields
mean the service is running an older schema; restart it using the command above.

Run the actual modular workstation example in the **simulation** environment:

```bash
MUJOCO_GL=egl uv run python manipulation_tools/examples/workstation_demo.py
```

It reads `codesign/baseline/candidates/workstation_assistant/layout01__style01/0012`,
resets `put_phone_on_stand` with seed 0, exports the resolved physical articulation
as local YAML, URDF, and mesh files, and exports all 377 workspace collision
geometries as a frozen world mesh. It registers the local six-joint
arm with locked Gloria jaws, waits for preparation, and queries:

1. Scene-free IK (world collision status is `unchecked`).
2. IK with the desk scene and its immutable revision.
3. The same target with an additional blocking box in another session.
4. Scene-free IK again, checking that the blocking box is removed.
5. Learned grasps for both standard and Gloria grippers.
6. A composed reachable-grasp request for the phone.

Outputs go to `manipulation_tools/data/validation/workstation_server/`:
`inputs.json`, `transcript.json` (complete request/response pairs and timings),
`registration.json`, `summary.json`, PNG snapshots, and `demo.gif`.
The script checks successful returned configurations using independent MuJoCo FK.
`--export-only` produces the local files and input fixture without needing a server.
It does not execute a controller or evaluate task completion.

In the recorded candidate 12 run, the initial tool pose solves without a world
scene (MuJoCo FK error `5.76e-8` m), but neither it nor the phone pregrasp solves
against the complete 377-geometry workstation mesh. The blocked scene also
rejects the pose, and a subsequent scene-free solve succeeds. Thus the candidate
demo exercises scene-aware collision rejection and scene reset; it does not
demonstrate a collision-free phone manipulation configuration. The separate
Franka fixture demonstrates successful scene-aware IK and reachable grasps.

A second robot/nonidentity-base fixture runs in the server environment:

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/examples/franka_demo.py
```

This writes `manipulation_tools/data/validation/franka_server.json` with the
requests and responses, plus `franka_server.png` with four world-frame views:
clear-scene IK, a warm repeat, rejection by the blocking box, and scene-free
IK after reset. The robot is drawn from the URDF collision meshes using
independent forward kinematics; successful panels check that the rendered hand
position reaches the requested target. The blocked panel shows the starting
pose because the server returns no valid joints for that target.

## Interactive Franka walkthrough

Start the manipulation server, then run:

```bash
uv run --project manipulation_tools --extra server --extra gpu --extra visualization --locked python \
    manipulation_tools/examples/franka_demo.py --viser
```

Open `http://127.0.0.1:8080`. The Viser viewer shows the loaded robot, prepared
robot and target, clear-scene IK, warm repeat, blocked-scene rejection, scene
reset, clear and obstacle-aware trajectory chunks, object samples, and reachable grasps. Previous/Next and the step dropdown
let you revisit each stage. Disable **Follow new results** to stay on a stage
while the server continues. Select a reachable grasp to see its returned robot
configuration, tool target, grasp frame, confidence, and ranking score.
IK stages are independent configurations; trajectory stages show the successive
joint targets of a planned motion at `--control-frequency` (default 10 Hz).
`--chunks` limits the returned prefix (default 16), and
`--max-joint-angle-target-change` bounds target changes in rad/s (default 2).
Use `--planning-obstacles obstacles.json` to replace the default planning box
with a JSON array of scene obstacles. Planning obstacles appear only in their
trajectory stages, including replay. Rejected solves show the starting pose;
yellow points show the grasp input cube.

Replay a saved report without contacting the manipulation server:

```bash
uv run --project manipulation_tools --extra server --extra visualization --locked python \
    manipulation_tools/examples/franka_demo.py \
    --replay manipulation_tools/data/validation/franka_server.json
```

Replay uses the local `franka.urdf`; keep it consistent with the recorded robot.
New reports save the exact grasp input points. For older reports the viewer
labels the cube points as reconstructed from the demo seed. Use `--viser-port`
to choose another viewer port, and `--url` for the manipulation server address.
The viewer remains open until Ctrl+C. Running without `--viser` keeps the original
JSON and PNG output workflow.

Rendering uses [Viser's URDF helper](https://viser.studio/main/api/auxiliary/extras/);
viewer code lives separately in `examples/franka_viewer.py`.

## Minimal client flow

```python
from manipulation_tools.client import Client, ManipulationError

client = Client("http://127.0.0.1:18765", connect_timeout=5, read_timeout=125)
robot = client.register_file("/path/to/robot.yaml")
client.wait_ready(robot["kinematics_id"])
scene = client.scene(session_id="desk", obstacles=[{
    "name": "desk", "kind": "box", "dimensions": [2.6, 0.8, 0.04],
    "pose": {"position": [0, 0, 0.73], "quaternion_wxyz": [1, 0, 0, 0]},
}])
result = client.ik(
    kinematics_id=robot["kinematics_id"], gripper_id="gloria_m",
    current_joints=initial_joints, world_from_base=world_from_base,
    targets=[target], scene_id=scene["scene_id"], session_id="desk",
)
print(result.request_id, result["solutions"])
```

A robot YAML contains the registration configuration:

```yaml
asset_root: ../assets
urdf: robots/my_robot/robot.urdf
base_link: base
tool_link: hand__tool0
gripper_id: gloria_m
active_joints:
    - shoulder
    - elbow
default_joints:
    shoulder: 0.0
    elbow: 0.0
locked_joints: {}
```

`asset_root` resolves relative to the YAML file; `urdf` resolves relative to
that root. Mesh filenames in the URDF resolve relative to the URDF directory,
including `../meshes/...` when the resolved path stays inside the asset root.
The server reads files directly; it does not upload or copy source assets.
All referenced files must be accessible to the server. The client resolves a
relative YAML filename against its own working directory and sends the absolute
filename. Direct `client.register(asset_root="/absolute/root", urdf="...", ...)`
is also supported; its root must be absolute.

Scene meshes use the same filesystem convention with an absolute root:

```python
scene = client.scene(session_id="desk", obstacles=[{
    "name": "desk", "kind": "mesh",
    "asset_root": "/path/to/assets", "mesh": "scenes/desk.obj",
}])
```

The complete runnable scripts supply the variables above from actual geometry.
`Result` is a dataclass with `request_id`, `versions`, and `data`; indexing accesses
`data`. Errors expose `code`, `status`, `request_id`, and `retryable`. Submissions
are never retried automatically. Connection and read timeouts are independent.

## Wire conventions

All positions use metres; angular joints and errors use radians. Quaternions
are **w, x, y, z**, normalized when their norm differs from one by at most 0.001;
larger errors, NaN, infinity, unknown fields, and unsupported contact policies
are rejected. `T_A_B` means the pose of frame B expressed in A. Targets and scene
obstacles are world-frame; grasp point clouds and returned proposals are in the
request's named object frame. `tool_from_grasp` is `T_tool_grasp`, including the
mount and native grasp-frame mapping. Composition is:

```text
T_world_tool = T_world_object * T_object_grasp * inverse(T_tool_grasp)
T_base_tool = inverse(T_world_base) * T_world_tool
```

Every solve names both a registered body and a compatible gripper. Joint dictionaries
must name exactly the active joints and respect URDF limits. Locked joints are
immutable. Returned IK rows preserve target order, including failures. A failed
IK row has `success: false` and `joints: null`; it is a normal HTTP 200 result.
FK verification requires at most 5 mm position and 0.05 rad orientation error.

Set `return_best_effort: true` on `/v1/ik` to also return a `best_effort` candidate,
including when `success` is false. The service examines all 32 optimized seeds,
prefers constraint-feasible endpoints, and minimizes the maximum normalized pose
error using `position_tolerance_m` (default 0.005) and `rotation_tolerance_rad`
(default 0.05). These non-negative tolerances rank candidates; they do not change
the existing strict `success`/`joints` contract or disable collision avoidance.
Zero ranking tolerances use machine epsilon as the normalization scale.

The candidate contains named `joints`, world-frame registered-tool `pose_world`,
`position_error_m`, `rotation_error_rad`, `feasible`, and `collision_status`.
Feasibility includes native joint and collision constraints independently of
pose convergence. If every seed is infeasible, the closest finite candidate is
returned for diagnosis with `feasible: false`; never execute it as a valid solution.
Without a scene, its world collision status remains `unchecked`. The result is
the best sampled endpoint under this ranking, not a global optimum certificate.
Codesign requests this option, independently verifies the resulting fingertip
pose, and applies its own per-target tolerances before accepting the endpoint.

The solver uses 32 seeds, one target at a time within a bounded batch. The API
accepts 1–64 IK targets, 32–16384 cloud points, 1–128 samples and at most 64 returned
grasps. Request deadlines include queue wait and are capped by configuration.
A timed-out native call retains exclusive ownership until it returns. Expired
queued work is removed or skipped. GPU kernels are never claimed to be cancelled.

## Endpoint reference

| Method and path | Input | Result |
| --- | --- | --- |
| GET `/health/live` | None | Process liveness |
| GET `/health/ready` | None | Backend readiness, queue depth, model load time |
| GET `/v1/grippers` | None | Standard/Gloria IDs, frames, asset hashes |
| POST `/v1/kinematics` | `config_path` to YAML, or asset root/URDF/links/joints/gripper mapping | Immutable ID, preparation status (202) |
| GET `/v1/kinematics` | None | Retained registrations |
| GET `/v1/kinematics/{id}` | None | queued/preparing/ready/failed, collision coverage, diagnostics |
| DELETE `/v1/kinematics/{id}` | None | Retire from new admission; retain cached preparation |
| POST `/v1/scenes` | Session ID, world-frame box/sphere/mesh obstacles, TTL | Immutable scene ID/revision |
| GET `/v1/scenes/{id}` | `session_id` query | Owned unexpired scene |
| DELETE `/v1/scenes/{id}` | `session_id` query | Remove scene; in-flight calls retain scene metadata |
| POST `/v1/sam3` | Base64 image, `text`, threshold and object limit | Masks and boxes for one prompt |
| POST `/v1/sam3/batch` | `image` or 1–4 `images`, 1–4 `texts`, shared threshold and per-pair object limit | One request; `images` runs a native Cartesian-product batch and returns image-major rows with `image_index` and `text_index` |
| POST `/v1/grasps` | Gripper, object-frame points, sampling budget | Poses, confidence; collision unchecked |
| POST `/v1/ik` | Body/gripper IDs, targets, named joints, base pose, optional scene/session | FK-verified solutions and collision scope |
| POST `/v1/trajectory` | Body/gripper IDs, current joints, optional current tool pose, final tool pose, base pose, optional scene/session, frequency/chunks/target rate | Collision-aware absolute joint-target chunk, truncation flag, full-plan step count/duration |
| POST `/v1/trajectory/batch` | Shared trajectory state/options and 1–64 `final_poses` | Ordered, indexed independent candidate plans; one batched IK solve for joint paths |
| POST `/v1/reachable-grasps` | Grasp input, body/current joints, object/base poses, scene/session | Ranked pairs and rejection counts |

Every operation includes a request ID and loaded backend/asset versions; solves
also include robot/gripper versions and scene revision where applicable.
See [trajectory chunks](../manipulation_tools/README.md#trajectory-chunks) for
the trajectory request defaults, units, execution timing, and collision scope.
Structured errors use `malformed_input`, `input_too_large`, `unknown_id`,
`incompatible_ids`, `backend_not_ready`, `queue_full`, `deadline_exceeded`,
`backend_failure`, `source_changed`, or `unsupported_capability`.

## Collision and grasp semantics

Robot preparation uses cuRobo's supported `RobotBuilder` with density-2 inscribed
voxel spheres. Every declared collision link must have spheres before a robot
is collision-ready. This checks **link coverage**, not exact mesh-volume coverage:
sphere approximations can miss corners and thin features. Welded link groups and
adjacent rigid bodies are excluded from self-collision, along with declared
exclusions; preparation reports the full exclusion map. No exclusions are learned
from colliding sample configurations.

`forbid_all` is the only supported scene-contact policy. Successful scene-aware
IK means the fitted robot spheres passed native world checks at that
configuration. It does not prove a collision-free trajectory. No scene means
world collisions are explicitly `unchecked`. Native cuRobo self-collision checks
remain enabled in standalone/batched IK, trajectory optimization and graph
feasibility, including direct paths, Cartesian continuations and retimed action
targets. Responses report `self_collision_check: enabled`, even without a scene.
Self-collision uses the fitted spheres and declared structural exclusions; it
does not establish exact mesh-level clearance.
World state is replaced for **every** operation, including scene-free queries.

Reachable grasps first check the open native gripper collision mesh against the
scene using FCL, then convert frames and solve arm IK. Sphere obstacles are
triangulated for that mesh check. Grasp confidence, mesh rejection, IK success,
and ranking remain separate. The score is confidence minus 0.1 times mean joint
travel plus 0.1 times minimum normalized joint-limit margin. An empty result is
normal. Finger-closing contact, intended target contact, grasp quality, and
approach trajectories remain unchecked. Include the target mesh in the scene
when all target intersections should be forbidden; a point cloud alone does not
establish volumetric contact validity.

## Storage and resource bounds

Robot registrations and generated preparation persist under
`paths.data_dir/service`; source files remain in their original folders.
IDs hash the resolved configuration, URDF and referenced mesh contents, and
backend versions. Identical registrations reuse an ID. Editing the YAML
configuration, URDF, or meshes and registering again creates a new version.
IK responses expose `source_fingerprint` instead of the former `artifact_id`.
Source hashes are checked before and after preparation and solves; changed or
missing files return HTTP 409 `source_changed`. Keep sources unchanged during
operations. These checks detect edits but do not lock external files or create
atomic filesystem snapshots.

Preparation is asynchronous on the same worker. Solver eviction unloads native
state but keeps disk preparation reloadable. Retirement blocks new requests;
old preparations remain on disk. Scenes expire after 3600 seconds by default
(60–86400 allowed); expired metadata is reclaimed on scene creation. Scene
removal and robot retirement never delete user source files. Session IDs isolate
local callers; they are not remote authentication.

This replaces the ZIP API: `upload`, `delete_artifact`, `/v1/artifacts`, and the
upload/extraction runtime limits have been removed. Legacy persisted robot and
scene records are ignored; register their local files again. Existing uploaded
files and preparation directories are left on disk for manual migration.

Default admission is eight waiting jobs, two cached robot solvers, and two cached
gripper samplers. JSON input is limited to 2 MiB. URDF and mesh paths must stay
inside their declared asset root, including symlink targets. Trees support
fixed/revolute/continuous/prismatic joints; closed loops and mimic joints are
rejected (export coupled jaws as explicitly locked joints). Default GPU-request
deadline is 120 seconds, preparation/startup 300 seconds, and worker shutdown
wait five seconds. These are admission limits, not latency guarantees.

Runtime settings are optional alongside the existing `paths` mapping. Unknown
settings fail validation. v1 binds only to loopback. Select the GPU with
`CUDA_VISIBLE_DEVICES`; `runtime.device` is zero within that selected visibility.

## Checks

```bash
uv run --project manipulation_tools --extra server --extra test --locked python \
    -m unittest discover -s manipulation_tools/tests
```

CPU orchestration tests use an explicitly injected backend double. Normal server
startup always uses the real backends; there is no implicit mock fallback.
Context7 was unavailable during implementation; pinned backend source and actual
HTTP/native runs were used for API compatibility checks.
