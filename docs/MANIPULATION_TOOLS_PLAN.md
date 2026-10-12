# Manipulation tools implementation plan

Status: steps 1–3 implemented in `manipulation_tools/`: isolated project, pinned
backends with preserved GraspGenX modifications, GPU-validated environment, and
Gloria preprocessing/native registration. Gloria passed geometry/frame checks,
trained inference, and a standalone prescribed MuJoCo pinch/lift; learned grasp
quality and full robot/evaluator integration are not established. See
`manipulation_tools/assets/grippers/gloria_m/README.md` for commands and results.
Original sibling checkouts remain intact. The HTTP service and design/control
integration remain pending.

## Objective

Provide one persistent tool server for GraspGenX grasp generation and cuRobo
inverse kinematics (IK), owned by MobilizeAnything. Support multiple robot
URDFs, the grippers already supported by GraspGenX, and the additional
`gloria_m` gripper from SwarmAgent. Expose a lightweight client for the design
agent and, through an explicit controller-contract extension, the control loop.

## 1. Prepare the directories

Use the following layout, with paths relative to the MobilizeAnything root:

```text
MobilizeAnything/
├── manipulation_tools/
│   ├── ext/
│   │   ├── curobo/                     # Git submodule
│   │   ├── GraspGenX/                  # Git submodule
│   │   └── sam3/                       # Git submodule
│   ├── pyproject.toml                 # Independent server project
│   ├── uv.lock
│   ├── configs/
│   │   └── local.yaml
│   ├── scripts/
│   │   └── prepare_gloria_m.py
│   ├── assets/
│   │   └── grippers/gloria_m/          # Registration metadata and provenance
│   ├── patches/
│   │   └── graspgenx/                 # Only if native lookup needs a patch
│   ├── src/manipulation_tools/
│   │   ├── server/
│   │   ├── backends/
│   │   ├── client/
│   │   └── preprocessing/
│   ├── tests/
│   └── README.md
├── controller/
└── evaluation/
```

- Keep the server in its own uv project and virtual environment. Install local
  editable dependencies from `ext/curobo` and `ext/GraspGenX`, relative to
  `manipulation_tools/`.
- Provide a client-only installation path without importing or installing the
  GPU backends in MobilizeAnything's simulation environment.
- Configure a writable data directory for checkpoints, generated geometry,
  registered robot bundles, and caches. Exclude these large/runtime artifacts
  and virtual environments from Git.
- Resolve paths from configuration or the project location, not the caller's
  working directory. Keep the existing sibling SwarmAgent checkout available
  as the Gloria source and simulator dependency.

Deliverable: a documented project skeleton with explicit dependency and asset
paths, without breaking existing evaluation commands.

## 2. Add cuRobo and GraspGenX as Git submodules

Before moving or replacing any checkout, inspect its remote, current commit,
local commits, uncommitted changes, and external path references. Preserve all
existing work. In particular, do not remove the current sibling checkouts until
their consumers have been identified and migrated or deliberately retained.

1. Select the remote and exact tested commit for each dependency. If required
   local changes are not in an accessible remote, preserve them and resolve
   their reproducible distribution before declaring the migration complete.
2. Add `.gitmodules` entries and Git submodule references at `manipulation_tools/ext/curobo` and
   `manipulation_tools/ext/GraspGenX`.
3. Configure the server's editable dependencies and lock its environment.
4. Audit dependency paths after relocation. The GraspGenX-to-cuRobo sibling
   relationship remains valid, but other optional dependencies, including the
   end-to-end demo's Newton checkout, must not be assumed to exist under `ext/`.
5. Document recursive clone/submodule initialization and dependency updates.
6. Verify model loading and a basic cuRobo FK/IK call using the selected stack.

Prefer the minimal inference/IK dependencies over installing the entire
GraspGenX simulation demo stack. Record backend revisions in server metadata.
Keep any project-specific patches versioned and reproducibly applicable rather
than relying on an undocumented dirty submodule.

Deliverable: reproducible submodules and a working isolated server environment.

## 3. Prepare Gloria M and its registration metadata

### Source and mappings

Use these existing SwarmAgent assets:

```text
byorobotsim/embodiments/grippers/gloria_m/
├── manifest.json
├── urdf/Gloria_M.urdf
└── meshes/
```

The current mapping is:

| State/representation | Left jaw | Right jaw |
| --- | --- | --- |
| Original URDF joint | `joint1` | `joint2` |
| SwarmAgent manifest joint | `left_jaw` | `right_jaw` |
| Open position, metres | `0` | `0` |
| Closed position, metres | `-0.05` | `+0.05` |

Preserve the manifest's adapter, mounting rotation, and `tool0` relationship.
The adapter references a mesh outside the Gloria directory; resolve and package
that dependency when preparing the mounted assembly. Do not assume the raw
gripper URDF and simulator assembly have identical root frames.

### Preprocessing script

Implement `prepare_gloria_m.py` with configurable source and output directories.
It should be repeatable, detect stale generated assets using source hashes, and
produce a self-contained gripper bundle without changing the source assets.

1. Validate the URDF, mesh paths, scale, joint limits, and joint-name mapping.
2. Establish the canonical GraspGenX frame and record transforms to the original
   gripper base, simulator adapter, and tool frame.
3. Reuse or extract the existing GraspGenX configuration-wizard geometry logic
   to derive the inner-finger sweep boxes at open and halfway-closed states.
   Inspect the geometry; whole-gripper bounding boxes are not a substitute.
4. Generate the native `config.json`, including open/closed configurations,
   sweep-volume parameters, gripper type, bounds, and canonical rotation.
5. Generate the meshes and caches required by the selected native inference
   and collision-checking paths.
6. Write registration metadata with ID `gloria_m`, source hashes, preprocessing
   version, joint mapping, frame transforms, and generated artifact references.
7. Produce a preview for checking axes, jaw motion, and sweep-volume placement.

### Registration patch

Make `gloria_m` discoverable by the normal GraspGenX name-based lookup, as well
as by the tool server's gripper registry. Prefer installing the generated bundle
through an existing supported asset-root mechanism. Preserve access to the
standard grippers when adding the custom asset root.

If native lookup requires a code change, maintain a small versioned patch under
`manipulation_tools/patches/graspgenx/`, tied to the pinned submodule revision.
Patch application must detect already-applied or incompatible changes and must
not overwrite user edits. A service-only alias is insufficient: native
GraspGenX inference must also accept `gloria_m`.

Deliverable: one preparation command after which callers can use
`gripper_id="gloria_m"` without supplying sweep-volume parameters manually.

Acceptance checks: native lookup, open/closed geometry, frame-transform
consistency, an actual inference call, and a representative simulated grasp.
Report grasp quality separately from successful asset registration.

## 4. Implement the server and client

The detailed delivery sequence and acceptance gates for this stage are in
[`docs/manipulation_server_plan.md`](docs/manipulation_server_plan.md).

### Runtime

Expose one HTTP service with a persistent GraspGenX model and cached cuRobo
robot/solver instances. Start both capabilities with the proposed command:

```bash
uv run --project manipulation_tools manipulation-server \
    --config manipulation_tools/configs/local.yaml
```

This is the intended interface, not a command that exists yet. Document a
separate first-time setup/preprocessing command. Startup checks configured
assets and reports backend readiness after loading; it must not silently serve
incomplete capabilities as fully ready.

Use one configured GPU initially, a bounded request queue, timeouts, and bounded
solver caches. Serialize access to mutable solver state and isolate scenes by
session and revision. Choose shared-process or supervised-worker backends after
dependency compatibility is verified; both remain behind one public service.
Bind locally by default. Include request IDs, backend versions, timing, and
structured failures in responses and logs.

### API contract

| Endpoint | Input | Output |
| --- | --- | --- |
| `GET /health/ready` | None | Backend and asset readiness |
| `GET /v1/grippers` | None | Available gripper IDs and metadata |
| `POST /v1/kinematics` | URDF/mesh bundle and body configuration | Versioned `kinematics_id`, joint mapping, preparation status |
| `POST /v1/scenes` | Session, obstacle geometry, transforms | Immutable scene revision/ID |
| `POST /v1/grasps` | Gripper ID, object mesh or point cloud, optional scene | Grasp poses, scores, collision-check status |
| `POST /v1/ik` | `kinematics_id`, `gripper_id`, target poses, named current joints, optional scene | Solutions, success flags, pose errors, diagnostics |
| `POST /v1/reachable-grasps` | `kinematics_id`, `gripper_id`, object, current state, scene | Ranked grasp/IK pairs and rejection diagnostics |

Define upload or registered-artifact references for large inputs; do not assume
client-local paths are visible on the server. Validate payload sizes, finite
coordinates, transforms, IDs, and joint names. Long robot preparation may return
a preparation handle with a status-query operation; specify this before coding
the client contract.

Body registration happens before solving. The returned immutable `kinematics_id`
must be paired with an explicit `gripper_id` on every IK or reachable-grasp
request. Registration includes the base link, tool links, active/locked joints,
default joint configuration, attached gripper, and mounting transform. Reuse
cuRobo's robot builder for collision-sphere preparation when needed, validate
the generated coverage, and distinguish kinematics-only from collision-aware
readiness. Hash the complete asset/configuration bundle for caching.

Initial robot scope is supported URDF kinematic trees with selectable end
effectors. Solve mounted/mobile robots at a supplied base pose. Reject unsupported
joint structures explicitly; whole-body base optimization and closed-loop
mechanisms are outside the first version.

### Frames, units, and result semantics

- Use metres, radians, explicitly named `quaternion_wxyz`, and named joints.
- Define `T_A_B` as the pose of frame B expressed in A.
- Convert a generated grasp into a robot tool target as:

  ```text
  T_world_tool = T_world_grasp × inverse(T_tool_grasp)
  T_base_tool = inverse(T_world_base) × T_world_tool
  ```

- Return frame IDs, scene revision, and robot/gripper versions with results.
- Keep model confidence separate from collision validity and IK success.
- Report absent scene checks as unchecked, never collision-free.
- Treat failed IK as no solution found within the solve budget, not proof that
  a target is unreachable.
- Define target-object contact policy explicitly: intended finger contact and
  forbidden palm/environment collisions require different handling.

The combined operation generates grasps, checks gripper geometry against the
scene, converts frames, runs batched IK, and ranks successful pairs using grasp
score, joint travel, and joint-limit margins.

Deliverable: a lightweight Python client and examples for registering a robot,
listing grippers, generating Gloria grasps, solving IK, and requesting reachable
grasps through the same server.

## MobilizeAnything integration

### Design loop

```text
Propose robot and mount
→ export/register the assembled robot
→ generate object grasps and task targets
→ evaluate sampled targets with batched IK
→ inspect diagnostics and revise the design
→ run the existing simulator evaluation
```

Verify whether the public robot assembly API already exports a suitable URDF
bundle. If it does not, implement an export adapter and check its forward
kinematics and joint mapping against the simulator. Include mount transforms
and attached gripper geometry in the registered assembly.

Store feasibility results under the candidate's experiment artifacts, with
versions and inputs sufficient for reproduction. Report sampled solve rates,
reachable grasp counts, joint-limit margins, and failure diagnostics. Preserve
the existing evaluator as the source of task-success results.

### Control loop

Preserve `Controller(context)` and `control(obs) -> actions`. Add static server,
robot, gripper, calibration, and joint-mapping metadata to context. All changing
world state submitted to the tool must come from permitted observations.

The current `codesign/baseline/.agents/controller.md` prohibits network access. Update
that contract explicitly to permit the configured manipulation client, without
providing hidden simulator state or evaluator access. This is required harness
integration work, not a permission implicitly available to existing controllers.

Construct geometry from permitted task observations or calibrated depth and
segmentation. Verify availability of depth, intrinsics, and camera transforms;
RGB alone does not supply a metric point cloud. Request grasps at planning
transitions, cache the chosen target, and replan when observations invalidate it.
Use deadlines and a bounded fallback that holds the current commanded pose.

Convert physical arm targets to the existing normalized action interface in
declared action order. Handle logical gripper commands separately: the current
`joint_targets_to_action` helper rejects logical grippers. Log tool latency and
failure status, and account for existing episode wall-time limits and concurrent
evaluation workers.

IK verifies configurations, not paths. General approach, lift, and transport
execution requires a validated motion controller or a follow-on cuRobo motion
planning endpoint returning timed trajectories. Do not claim an IK solution
alone is an executable collision-free motion.

## Validation and completion criteria

- Fresh recursive checkout plus documented setup produces a usable server.
- Existing local changes and existing MobilizeAnything evaluation behavior are
  preserved during dependency migration.
- Native GraspGenX and the service both resolve `gloria_m` by name.
- At least two robot configurations and both Gloria and a standard gripper
  operate without restarting the server.
- FK verifies returned IK solutions within declared pose tolerances; invalid
  assets, unknown IDs, bad frames, and solver failures produce useful errors.
- Concurrent clients cannot mix scene state; queue and request deadlines work.
- Design-loop feasibility artifacts and one representative controller/simulator
  integration demonstrate the input/output mapping. Any missing motion-planning
  stage is reported explicitly.

Implement in the numbered order above. GPU validation, Gloria geometry checks,
and end-to-end execution are completion gates; scaffolding or mocked responses
alone do not establish working backends.
