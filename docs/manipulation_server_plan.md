# Manipulation server implementation plan

This expands step 4 of `MANIPULATION_TOOLS_PLAN.md`. The local v1 server and HTTP client are now implemented; see
[the server guide and candidate 12 demo](manipulation_server.md) for supported
contracts, commands, validation, and collision-model limitations. The milestones
below preserve the implementation/acceptance checklist. Design-loop and controller integration
follow server delivery as separate work.

The historical upload milestones below have been superseded by local YAML/URDF
registration with filesystem asset roots. The current service has no artifact
upload API; the server guide describes path resolution and migration.

## Starting point

- The isolated Python 3.12 environment, pinned backends, asset downloads, and
  Gloria preparation/native registration are implemented.
- `scripts/validate_backends.py` has loaded GraspGenX and cuRobo in one process
  on one GPU, generated standard-gripper grasps, and verified IK with FK.
- `scripts/validate_gloria_m.py` provides the Gloria inference/frame fixtures.
- `server/config.py` currently accepts only the four configured paths;
  `server/setup.py` checks prerequisites without loading backends.
- Backend adapters, HTTP routes, robot/scene registries, and client methods
  still need implementation. Existing inference does not establish scene
  collision validity or learned grasp quality.

## Architecture and scope

Start with one HTTP process, one selected GPU, and one serialized GPU worker.
Load the trained GraspGenX model once; cache samplers by `gripper_id` and cuRobo
solvers by `kinematics_id` within configured limits. Keep HTTP handling responsive while
GPU work runs. Do not use multiple HTTP workers, which would duplicate models
and GPU allocations.

Use an ASGI HTTP framework with validated request schemas and generated API
documentation; FastAPI/Uvicorn is the proposed stack. Confirm dependency
compatibility and consult current library documentation through Context7 during
implementation before locking versions. Keep HTTP dependencies in the `server`
extra. Provide a separate lightweight `client` extra if the selected HTTP client
requires dependencies; the base package remains free of GPU imports/dependencies.

Bind to `127.0.0.1` by default. Remote access/authentication and multi-GPU service
deployment are later work. Version one supports URDF kinematic trees, fixed or
supplied mobile-base poses, and declared tool frames. Whole-body base planning,
closed-loop mechanisms, and motion trajectories are outside this stage.

## 1. Freeze contracts and configuration

Define shared, GPU-independent wire contracts and fixtures before adapters.
Use metres, radians, named joints, explicit frame IDs, and `quaternion_wxyz`.
Define `T_A_B` as the pose of B expressed in A. Specify quaternion normalization
tolerance, batch limits, finite-number validation, solver budgets, and response
ordering. Keep grasp confidence, collision status, and IK success separate.

Extend configuration with optional runtime settings while preserving existing
path-only files and setup behavior: host/port, device, queue capacity, deadlines,
upload/input limits, and model/solver cache limits. Reject unknown settings.
Resolve paths against the config file as today. Choose and document bounded
defaults using measured GPU memory and latency, rather than arbitrary promises.

Every operation returns a request ID and relevant backend, asset, robot,
gripper, and scene versions. Errors include a stable code, readable message,
and retryability. Distinguish malformed inputs, unknown IDs, backend not ready,
queue full, deadline exceeded, backend failure, and unsupported capability.
An IK solve with no successful solution is a normal result, not an HTTP failure.

Gate: reviewed schemas and examples for every endpoint; existing setup tests
still pass with both old and extended configuration.

## 2. Register bodies and define resource identities

Grippers and body kinematics are separate immutable resources. A `gripper_id`
selects the GraspGenX description, jaw configuration, grasp frame, meshes, and
contact policy. A `kinematics_id` selects a registered body model: URDF/meshes,
base and tool links, active and locked joints, limits, defaults, and the
prepared cuRobo configuration. A body can support multiple compatible grippers
through an explicit mount transform and tool-frame mapping.

The client registers the body before solving. It uploads or references a
self-contained bundle and calls `POST /v1/kinematics`; the server validates and
hashes the complete bundle and configuration, creates an immutable
`kinematics_id`, and returns a preparation handle. Preparation states are
`queued`, `preparing`, `ready`, and `failed`; only a `ready` ID can be used by
IK or reachable-grasp requests. Changed content creates a new version and ID;
existing solvers are never mutated. Identical content may reuse a prepared ID.

Built-in and prepared grippers are listed by `GET /v1/grippers`. Each solve
must pass both IDs explicitly. The server resolves both IDs to immutable
snapshots before queueing work and returns the IDs and versions in every result.
Unknown, failed, evicted, or incompatible IDs fail before GPU execution. Cache
eviction may unload a solver but leaves the registration reloadable. Retirement
blocks new requests while allowing in-flight work to finish.

## 3. Extract persistent backend adapters

Move reusable initialization and execution logic out of validation scripts into
`backends/`, preserving the scripts as independent validation entry points.
Set checkpoint/gripper/cache locations before native imports. Validate pinned
sources, required assets, and CUDA availability before reporting readiness.

The grasp adapter owns one model and caches native samplers, initially for
`franka_panda` and `gloria_m`. The IK adapter initially uses known backend robot
configurations and converts named joints explicitly. Verify returned solutions
with FK against declared tolerances; expose solver diagnostics and unchecked
collision status until scene-aware checks exist.

Gate: real grasp and IK requests run repeatedly without model reload; standard
and Gloria grippers work in the same process. Record cold/warm latency and memory.

## 4. Deliver the first runnable server and client

Implement these routes first:

| Route | Behavior |
| --- | --- |
| `GET /health/live` | Process is responsive, independent of model readiness. |
| `GET /health/ready` | Per-backend readiness and overall ready/not-ready status. |
| `GET /v1/grippers` | Registered grippers, frames, and asset versions. |
| `GET /v1/kinematics` | Registered body IDs, versions, readiness, and tool links. |
| `POST /v1/kinematics` | Register a body bundle; return `kinematics_id` and preparation status. |
| `GET /v1/kinematics/{id}` | Preparation status and diagnostics. |
| `POST /v1/grasps` | Object-frame point cloud, gripper, bounded sampling settings; poses and scores. |
| `POST /v1/ik` | `kinematics_id`, `gripper_id`, tool targets, named joints, base pose; solutions and errors. |

The first milestone may preload body registrations, but must expose their
`kinematics_id` values and use the same lookup path as uploaded bodies. Reject scene-aware options until implemented;
do not accept and silently ignore them. Inline point clouds are the initial
object input; mesh inputs arrive with artifact upload support.

Use a bounded queue shared by inference and preparation. A request deadline
includes queue wait. Remove expired queued jobs; an already running GPU call
may finish after the HTTP deadline, but retains exclusive worker ownership
until completion. Discard its expired response. Do not claim cancellation
interrupts CUDA kernels. Mark failed GPU state unhealthy and require restart
if safe recovery cannot be established. Close admission and bound shutdown wait.

Implement synchronous Python client methods with configurable base URL,
connection/read deadlines, typed results, and structured errors. Avoid automatic
retries of submissions with side effects unless idempotency is supported.
Keep imports usable from the simulation environment without GPU packages.

Add the `manipulation-server` entry point and update installation/run examples:

```bash
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools --extra server --extra gpu --locked manipulation-server \
    --config manipulation_tools/configs/local.yaml
```

Gate: actual HTTP requests through the client generate standard/Gloria grasps
and FK-verified IK. Health stays responsive during inference; queue saturation,
expired requests, startup failure, and clean shutdown behave as documented.
This is the first usable server milestone, not completion of all step-4 scope.

## 5. Register arbitrary supported robot bundles

Add `POST /v1/artifacts` for bounded self-contained URDF/mesh bundle uploads.
`POST /v1/kinematics` registers the bundle and returns `kinematics_id`; preparation
returns a handle/status immediately. GPU preparation shares the worker queue.
The client then polls `GET /v1/kinematics/{id}` until `ready`, selects a
`gripper_id`, and passes both IDs to `/v1/ik` or `/v1/reachable-grasps`.

Validate archive traversal, symlinks, extracted size, asset references, and
unsupported joints. Never resolve client-provided paths outside stored bundles.
Hash asset contents and configuration for immutable version IDs. Persist prepared
artifacts; keep GPU solver caches bounded and expose eviction/reload behavior.

Registration declares base/tool links, active and locked joints, limits,
default configuration, attached gripper, and mounting transform. Track
kinematics-ready and collision-ready separately. Use the pinned backend's
supported preparation path for collision geometry and verify coverage.

Gate: two distinct robot configurations operate without restart; mesh/joint
mapping failures are useful errors; simulator or independent FK agrees with
the registered model. Missing collision coverage never yields collision-ready.

## 6. Add immutable scenes and collision-aware requests

Add `POST /v1/scenes` with session ownership, explicit transforms, bounded
primitive/mesh obstacle geometry, and immutable scene IDs/revisions. Define
retention/expiry and explicit deletion semantics for scene/artifact storage.
References from retained registrations/scenes prevent premature artifact deletion.

Requests pin a scene revision. Reset or replace native world state per operation
under worker ownership, including when transitioning back to a scene-free solve.
Separate sessions must never inherit each other's obstacles. Scene ownership
provides isolation for this local service; it is not remote authentication.

Define target-object contact policy before implementing checks: intended finger
contact, forbidden palm/environment contact, and any approach checks must have
distinct semantics. Only report validity for the geometry/check actually used.
Reject unsupported obstacle types/contact policies. Preserve explicit
`unchecked` when no scene check is requested.

Gate: obstacle fixtures change results as expected; alternating and concurrent
sessions do not leak world state; returned results identify exact scene revisions.

## 7. Compose reachable grasps and publish examples

Add `POST /v1/reachable-grasps`: generate candidates, apply supported gripper
collision checks, convert grasp frames, batch IK, and rank surviving pairs.

```text
T_world_tool = T_world_grasp * inverse(T_tool_grasp)
T_base_tool = inverse(T_world_base) * T_world_tool
```

Return component scores and rejection counts for grasp filtering, collision
checks, and failed IK. Document weights for confidence, joint travel, and
joint-limit margin. Bind the whole operation to one robot/gripper version,
scene revision, and deadline. Provide a client example covering upload,
registration, preparation polling, scenes, grasps, IK, and the combined query.

Gate: frame fixtures with nonidentity mounts/base poses pass; real-model
reachable-grasp requests work for Gloria and a standard gripper, and two robots.
IK success establishes a configuration, not a collision-free execution path.

## Validation and handoff

Use CPU tests for schema failures, transform math, archive boundaries, registry
versions, queue/deadline behavior, session isolation, and HTTP/client errors.
Use backend doubles for deterministic orchestration tests, then real-GPU HTTP
checks for capability acceptance. Reuse existing asset/frame fixtures and keep
backend-only and Gloria validation runnable.

Finish with a documented fresh-setup run, client-only import/install check in
the simulation environment, repeat requests without reload, measured latency
and memory, and an updated validation record. Report learned grasp quality
separately; finite inference output does not establish quality.

After server acceptance, plan assembly export, design feasibility artifacts,
and explicit controller network-contract changes. Those integration changes
and any motion-planning endpoint remain separate from this implementation.
