# Manipulation tools

`manipulation_tools` is MobilizeAnything's separate Python package for manipulation
backend setup, grasp-generation assets, and gripper preprocessing. It brings
GraspGenX (learned grasp proposals) and cuRobo (GPU robot kinematics and IK) into
one isolated environment, with pinned backend sources, reproducible downloads,
protected local patches, and validation scripts.

The package provides the `manipulation-server` HTTP service and dependency-free
Python client, in addition to setup, backend validation, and Gloria preparation.
The server supports local YAML/URDF robot definitions, asynchronous preparation,
scene registrations, grasp generation, collision-aware IK, and ranked reachable
grasps. See the [server and candidate 12 demo](../docs/manipulation_server.md) for
run commands, full input/output examples, collision scope, and visualizations.
Design/controller integration remains separate work.

## SAM3 text-prompted image segmentation

The official SAM3 source is pinned as a submodule at `ext/sam3` within this
package. Use Python 3.12 and install the optional `sam3` extra alongside `gpu`:

```bash
git submodule update --init manipulation_tools/ext/sam3
uv sync --project manipulation_tools --extra server --extra gpu --extra sam3 --locked
# Requires approved access to https://huggingface.co/facebook/sam3.
# Authenticate locally with hf auth login, or export HF_TOKEN in this shell.
uv run --project manipulation_tools --extra server --extra gpu --extra sam3 --locked python \
    manipulation_tools/scripts/setup_sam3.py --config manipulation_tools/configs/local.yaml
CUDA_VISIBLE_DEVICES=1 uv run --project manipulation_tools --extra server --extra gpu --extra sam3 --locked \
    manipulation-server --config manipulation_tools/configs/demo.yaml
```

The downloader uses the checkpoint revision in `backends.json` and writes
`data/checkpoints/sam3/sam3.pt` plus provenance. Set `SAM3_CHECKPOINT` to an
existing trusted local checkpoint to use it instead. The server never downloads
weights during a request. In the default single-GPU mode, it loads SAM3 lazily on the first valid `/v1/sam3` request
and reuses the model in the existing serialized GPU queue. Missing installation
or weights return `503 sam3_unavailable` without disabling the manipulation
backends. `/health/ready` includes a separate `backends.sam3` flag, initially false;
overall readiness still describes the core manipulation backends. First-request
latency includes loading; set `deadline_seconds` up to the runtime's configured
limit if needed. SAM3 shares GPU memory with GraspGenX and cuRobo.

`POST /v1/sam3` accepts JSON:

```json
{
    "image": "<base64 PNG or JPEG bytes, without a data URL prefix>",
    "text": "mug",
    "confidence_threshold": 0.5,
    "max_objects": 32,
    "deadline_seconds": 120
}
```

It returns `request_id`, `versions`, `width`, `height`, `text`, `elapsed_seconds`,
`box_format: "xyxy_pixels"`, `mask_format: "png_base64"`, and `objects` sorted by
descending score. Each object has `score`, `box: [xmin, ymin, xmax, ymax]` in
original-image pixels, and `mask`, a base64 grayscale PNG at the original image
size (0 = background, 255 = object). An empty `objects` list is a successful
no-match result. Coordinates follow stored image pixels; EXIF orientation is not
applied. Inputs are limited to 4,194,304 pixels and the configured HTTP body limit
(2 MiB by default, including base64 overhead). `max_objects` is capped at 100.
Malformed images or prompts return 422; the existing queue/deadline errors apply.
Response versions include the SAM3 source revision and checkpoint SHA-256.

The dependency-free client accepts a local path or image bytes:

```python
import base64
from pathlib import Path
from manipulation_tools.client import Client

client = Client('http://127.0.0.1:18765')
result = client.sam3('scene.jpg', 'mug', confidence_threshold=0.5)
for index, obj in enumerate(result['objects']):
    print(obj['score'], obj['box'])
    Path(f'mug-{index}.png').write_bytes(base64.b64decode(obj['mask']))
```

For multiple objects in one image, `POST /v1/sam3/batch` accepts `texts` (1–4
nonblank prompts) instead of `text`; the image and other options are shared:

```python
result = client.sam3_batch('scene.jpg', ['red cube', 'green cube'], max_objects=4)
for row in result['results']:
    print(row['index'], row['text'], row['objects'])
```

The response contains ordered `results`, with an `index` and the same segmentation
fields as a single request for each prompt, plus one request ID, version map, and
elapsed time for the batch. Empty detections stay in the results. `max_objects`
applies separately to each prompt. The entire batch occupies one worker job and
shares one deadline and one image encoding. Prompt decoding remains sequential,
with isolated prompt state; image features are not reused across requests or frames.
Existing `/v1/sam3` calls retain their response shape.

For multiple cameras, the same endpoint also accepts `images` (1–4) instead of
`image`. `texts` is applied to every image. Four images and two texts produce eight
rows in one HTTP request and one native SAM3 grounding batch:

```python
result = client.sam3_batch(
    images=['front.png', 'left.png', 'right.png', 'wrist.png'],
    texts=['red cup', 'stapler'],
    max_objects=8,
)
for row in result['results']:
    print(row['image_index'], row['text_index'], row['text'], len(row['objects']))
```

Rows are image-major: `index = image_index * len(texts) + text_index`. Each carries
its own dimensions, masks, and pixel boxes. Images are encoded together once;
text features are encoded once and shared across the Cartesian product.
`image` and `images` are mutually exclusive. The legacy `image` response retains
its original fields. All images are validated before model initialization.
The request remains subject to `runtime.input_bytes` (default 2 MiB); increase
that setting for larger multi-camera PNG payloads.

The controller's `perceive` tool handles camera observations, depth projection,
conservative association, previews, and point-cloud references. It is the only
perception tool exposed in the controller registry.
See [controller tool contracts](../docs/vlm_manipulation_tools.md).

On an A800 with a saved cube-stack frame and two prompts, three warm backend
measurements gave median separate-call time 258 ms versus batch time 191 ms
(about 26% lower), with identical masks, boxes, and scores. This excludes model
loading, HTTP transport, and controller/model decision time; full episode speedup
will depend on how much time segmentation and extra tool turns consume.

Validate the real model independently of the HTTP server:

```bash
CUDA_VISIBLE_DEVICES=1 uv run --project manipulation_tools --extra server --extra gpu --extra sam3 --locked python \
    manipulation_tools/scripts/validate_sam3.py --config manipulation_tools/configs/local.yaml \
    --image scene.jpg --text mug --output manipulation_tools/data/validation/sam3/report.json
```

This integration retains PyTorch 2.6.0/CUDA 12.4 and torchvision 0.21.0.
Upstream SAM3 currently recommends newer PyTorch/CUDA; the image forward path was
checked locally on this stack. Video/training APIs are outside this integration.
SAM3 requires `timm>=1.0.17`, whereas GraspGenX pins `1.0.15`; the package's uv
override selects `timm==1.0.30` for both without modifying either submodule.
Use the locked uv environment to apply that override consistently.

## Trajectory chunks

`POST /v1/trajectory` (Python: `Client.trajectory`) plans a collision-aware tool
motion and returns `action_chunk`, a list of absolute joint-target dictionaries
in the registered active-joint order. Required inputs are `kinematics_id`,
`gripper_id`, `current_joints`, and `final_pose`. Poses use world-frame metres
and `quaternion_wxyz`. `world_from_base` defaults to identity. Optional
`current_pose` is checked against forward kinematics (5 mm / 0.05 rad); measured
`current_joints` are required because a Cartesian pose does not identify the
robot's joint configuration.

Native IK and planning retain self-collision checks with at least 5 mm padding
per collision link, preserving larger authored margins. This padding also
applies to cached robot descriptions when solvers are recreated; restart the
service after changing backend code. Scene sphere padding is unchanged. The
margin is reported in `collision_geometry.self_collision_margin_per_link_m`.
Inscribed collision spheres remain an approximation of the meshes.

Optional `continuation_poses` screens up to eight subsequent Cartesian targets
while selecting the endpoint IK branch. The checks chain from the preceding
check's joints and do not add those motions to the returned action chunk. Use
this to verify contact, lift and placement before committing to a grasp.
`Client.trajectory_batch` accepts `continuation_pose_sequences`, one sequence
per `final_poses` entry, preserving the requested candidate order.

Defaults are `control_frequency=10` Hz, `chunks=16` target samples, and
`max_joint_angle_target_change=2` rad/s. The first target is applied one control
period after the supplied current joints. Every target change, including the
first, is bounded by `max_joint_angle_target_change / control_frequency`
(0.2 rad by default). The planned path is slowed by subdividing joint segments,
not by clipping joint values. At most `chunks` actions are returned; no padding
is added except a single hold target for a stationary plan. `total_steps` and
`duration_seconds` describe the full retimed plan; `truncated` indicates that
the chunk does not cover it. Submit another request from measured current joints
to replan the next chunk. A failed plan returns `success=false` and no actions.

Register box, sphere, or mesh obstacles using `Client.scene`, then pass its
`scene_id` and owning `session_id` to the planner. Omitting a scene clears any
previous planner world. Native cuRobo self-collision checks remain enabled in IK,
trajectory optimization and graph feasibility, including scene-free requests.
Sampled trajectories and returned targets are checked against the robot's
collision-sphere model, not exact continuous mesh collision. Target-rate bounds do not guarantee
physical motor velocities, accelerations, or safe hardware execution.

The Franka demo now records empty-scene and obstacle-aware plans:

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/examples/franka_demo.py --chunks 16 --control-frequency 10
```

Use `--planning-obstacles obstacles.json` to supply a JSON array in the same
format as `/v1/scenes`'s `obstacles` field. Mesh paths must be readable by the
server. The default demo supplies a small box near the arm path; an unreachable
or obstructed goal returns no actions rather than falling back to unsafe IK.

## Empty-scene ArmBot demo

`examples/armbot_demo.py` uses the same candidate 12 ArmBot and Gloria M gripper
as `examples/workstation_demo.py`, but exports only the robot. It never loads a
workstation task, mount, desk, phone, or workspace collision mesh. The robot is
placed at an identity-oriented base 10 cm above a visual grid; the registered
scene contains no obstacles. The tool goal is computed by FK from a small
change to the initial arm configuration rather than using a workstation target.
The robot exporter exports the source visual geometry with vertex normals and
per-component RGBA colors. Viser uses the visual meshes and their materials,
without a uniform blue override or rendering the collision envelopes. If an
older exported bundle appears uniformly colored, re-export it and restart the
viewer. Re-exporting changes the robot registration fingerprint; run the live
demo again before relying on an old report's version metadata.

Use the simulation environment to export the robot, then the manipulation
environment to run the API demo and its Viser viewer:

```bash
uv run --locked python manipulation_tools/examples/armbot_demo.py --export-only
uv run --project manipulation_tools --extra server --extra gpu --extra visualization --locked python \
    manipulation_tools/examples/armbot_demo.py \
    --robot-config manipulation_tools/data/validation/armbot_server/bundle/robot.yaml --viser
```

Start the manipulation server separately, as for the Franka demo. The default
server URL is `http://127.0.0.1:18765`; the viewer uses port 8081. The walkthrough
shows empty-scene IK, a warm repeat, scene omission, trajectory targets, Gloria M
grasp generation on a free-floating 4 cm cube, and ranked reachable grasps. The
cube is only a grasp input, not a scene collision obstacle. Robot self-collision
checking remains enabled. `--skip-grasps` runs just IK and trajectories; the
trajectory defaults and flags match the Franka demo. Generated bundles and
reports stay under the ignored `manipulation_tools/data/validation/armbot_server`.

Replay the saved report without the server or simulation environment:

```bash
uv run --project manipulation_tools --extra server --extra gpu --extra visualization --locked python \
    manipulation_tools/examples/armbot_demo.py \
    --replay manipulation_tools/data/validation/armbot_server/report.json
```

Keep the exported bundle available for replay. `--robot-config` can select a
relocated copy of the registration YAML. `--robot` selects another modular
ArmBot source at export time; the default source matches the workstation demo.

See the [usage and API guide](../docs/manipulation_tools.md) for CLI options,
Python interfaces, configuration, and the implementation status of HTTP APIs.

From the MobilizeAnything root:

```bash
uv sync --project manipulation_tools --extra server --locked
uv run --project manipulation_tools --extra server --locked manipulation-setup \
    --config manipulation_tools/configs/local.yaml --init-data
uv run --project manipulation_tools --extra server --locked python -m unittest \
    discover -s manipulation_tools/tests
```

Setup exits 1 if prerequisite paths are missing. Exit 0 means only that
prerequisite paths exist and storage is writable; it does not mean
models loaded or assets passed validation. Configuration or filesystem errors
exit 2. `manipulation-setup` remains a prerequisite-only check; runtime readiness is reported by `/health/ready`.
Without `--init-data`, setup does not create directories. The writable check
uses an automatically removed temporary file inside an existing data directory.

The project selects Python 3.12 independently of the Python 3.13 simulation
project. The lock covers the foundation and optional GPU dependencies. The GPU extra
requires Python 3.10–3.12 (its dependencies are omitted on newer Python versions
so the base client package remains installable in the simulation environment). The intended
`manipulation-server` command is deliberately not installed yet.

The base installation has zero runtime dependencies and reserves a client
namespace without importing GPU packages. To install that package into a
separate client environment, use its interpreter explicitly:

```bash
uv pip install --python /path/to/client/venv/bin/python -e /absolute/path/to/MobilizeAnything/manipulation_tools
```

Do not install the `server` extra or future GPU dependencies into the simulation
environment. HTTP client operations, local file registration, and robot preparation
status are future work; this is currently only the installation
boundary.

All paths in `configs/local.yaml` resolve relative to the configuration file.
An absolute `--config` therefore works from any working directory. Copy the
configuration and use absolute paths when placing it outside this checkout.
The default locations are:

| Purpose | Location relative to this project |
| --- | --- |
| cuRobo editable source | `ext/curobo` |
| GraspGenX editable source | `ext/GraspGenX` |
| Bundled Gloria embodiment | `assets/grippers/gloria_m` |
| Checkpoints, geometry, robots, grippers, caches | `data/` |

`data/` and the isolated `.venv/` are ignored by Git. Custom storage should be
outside version control. The source embodiment and provenance/reference metadata
are versioned under `assets/`; generated geometry stays in `data/`. Source meshes
are ordinary files, including the adapter, with no links to sibling repositories.
`assets/grippers/gloria_m/provenance.json` records the original SwarmAgent revision
and file hashes. Only the manifest's adapter path was changed when bundling it.
The supplied config and assets are used from this checkout; the editable client
install alone does not set up the GPU environment or generate gripper assets.

## Install the GPU environment

Initialize the pinned submodules after a clone (or clone with `--recurse-submodules`),
then apply the preserved changes **before** resolving or installing dependencies:

```bash
git submodule update --init --recursive
uv run --no-project python manipulation_tools/scripts/apply_backend_patches.py
uv sync --project manipulation_tools --extra server --extra gpu --locked
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/fetch_backend_assets.py \
    --config manipulation_tools/configs/local.yaml
CUDA_VISIBLE_DEVICES=1 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_backends.py \
    --config manipulation_tools/configs/local.yaml \
    --output manipulation_tools/data/backend-validation.json
```

For multiple GPUs, set `CUDA_AVAILABLE_DEVICES` to a comma-separated list of
physical GPU indices (or GPU/MIG UUIDs):

```bash
CUDA_AVAILABLE_DEVICES=0,1 uv run --project manipulation_tools --extra server --extra gpu --extra sam3 --locked \
    manipulation-server --config manipulation_tools/configs/local.yaml
```

This starts one isolated process per selected GPU. Each process sees its assigned
GPU as logical `cuda:0` and initializes GraspGenX, cuRobo, and SAM3 at startup.
Readiness waits for all replicas, including SAM3; missing SAM3 assets fail startup
in this mode. Robot-specific cuRobo solvers and planners are created when a robot
is prepared or used, then retained in each GPU's bounded caches. Registration
prepares the shared robot configuration once; another GPU can load it without
repeating robot preparation.

Requests share one bounded queue (`runtime.queue_capacity` counts waiting requests
across all GPUs). Each GPU runs one request at a time. For IK, trajectories,
and reachable grasps, dispatch prefers an idle GPU whose cuRobo cache contains the
same `kinematics_id`. When that GPU is busy, another idle GPU can serve the request
and cache that robot too. Ties and requests without a robot ID use the least-used
idle GPU. Affinity follows actual cache residency, including evictions;
`runtime.solver_cache` and `runtime.sampler_cache` apply separately to each GPU.
Batches remain one job on one GPU; parallelism is across requests.

Deadlines include queue time. Timing out a running request does not release its
GPU until native execution finishes. A fatal native error fails the service closed
until restart. `/health/ready` reports each selected device and its cached
kinematics IDs. Shutdown drains waiting jobs, allows running work the configured
grace period, and stops the GPU processes.

`CUDA_AVAILABLE_DEVICES` takes precedence over `runtime.device`. If
`CUDA_VISIBLE_DEVICES` is also set, the selected physical IDs/UUIDs must be a subset
of it. An empty, duplicate, or malformed list is rejected. Setting just one device
also uses this process-isolated, eager-loading mode. With the variable unset, the
existing single-GPU mode and lazy SAM3 loading remain unchanged: select its GPU
with `CUDA_VISIBLE_DEVICES` and keep `runtime.device: 0`.

Setup requires Git LFS, a C/C++ build toolchain for SharedArray, and an NVIDIA
driver compatible with CUDA 12.4. cuRobo uses its CUDA runtime compilation backend.
The server environment pins PyTorch 2.6.0 and torchvision 0.21.0 from the CUDA 12.4
index. The environment is separate from both the simulator and old sibling venvs.
Always include `--extra gpu` in `uv run` for GPU commands: syncing without that
extra removes GPU packages from this venv.

The asset script fetches pinned Hugging Face repositories into `data/`, verifies
Git LFS objects, and refuses to change an existing checkout at a different revision.
Some upstream gripper mesh pointers lack LFS attributes, so materialization can
appear as staged mesh changes in that data checkout. Setup accepts these only
when their bytes and sizes exactly match the pinned LFS hashes; other edits are
rejected. These runtime repositories are not committed to MobilizeAnything.
The native GraspGenX environment variables are set before imports by the validation
script, preventing automatic downloads into the submodule. External callers must
likewise set `GRASPGENX_CHECKPOINT_DIR` to the checkpoint root and
`GRASPGENX_GRIPPER_CFG_DIR` to the gripper-description repository root.
Checkpoints and standard gripper meshes require several GB of storage/downloads.

The validation command loads the released generator and discriminator together
with cuRobo in one process, generates 16 grasps using native `franka_panda` lookup
on synthetic points, solves a Franka IK target, and independently checks
its FK against 5 mm / 0.05 rad tolerances. Its JSON report records package and
backend versions. Passing it does not establish grasp quality, collision safety,
Gloria registration, or HTTP service readiness.
See `VALIDATION.md` for the completed migration checks and measured results.

## Prepare the bundled Gloria M gripper

After installing the GPU environment and fetching standard assets:

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/prepare_gloria_m.py \
    --config manipulation_tools/configs/local.yaml
CUDA_VISIBLE_DEVICES=1 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_gloria_m.py \
    --config manipulation_tools/configs/local.yaml --render
```

Preparation writes `data/grippers/generated/gloria_m/` and registers a local
`gloria_m` symlink beside GraspGenX's standard grippers. The bundle contains
native/mounted URDFs, copied meshes, collision states, surface samples, sweep
volumes, frame transforms, and source/output hashes. Unchanged bundles are reused;
stale managed bundles are rebuilt, while edited outputs and registration conflicts
are rejected. `--source-dir` selects an alternative embodiment, `--output-dir`
changes the generated location, and `--no-register` leaves native lookup untouched.
Use `--skip-inference` to validate geometry and the prescribed physics smoke test
without loading the learned model. Frame conventions, measured validation results,
and conditioning limitations are documented in the
[Gloria README](assets/grippers/gloria_m/README.md).

## Preserved sources and updates

`backends.json` records exact source revisions, the patch checksum, before/after
file hashes, and asset revisions. Sources are pinned at:

| Source | Origin | Revision |
| --- | --- | --- |
| cuRobo | `https://github.com/NVlabs/curobo.git` | `78fd485fa82d9b9a063fb4985e371814587e666a` |
| GraspGenX | `https://github.com/NVlabs/GraspGenX.git` | `b9429097728cb1c430dd78b92edf17ba318aad03` |

`patches/graspgenx/0001-preserve-local-install.patch` preserves all three local
changes from the original GraspGenX checkout:

- Docker installs `cmake` (including the existing final-newline change).
- Package Python requirement is `>=3.10,<3.13`; the TensorRT extra is commented out.
- `.python-version` contains `3.10`. This is retained verbatim; invoking uv with
  `--project manipulation_tools` selects the server project's Python 3.12.

The patch script is idempotent and checks both pinned backend revisions and exact
file hashes. It refuses incompatible or partially patched files instead of
replacing user edits. The backend submodules are intentionally dirty with these
**documented** changes; the parent repository versions the patch, not a private
submodule commit. Do not commit the patch inside the submodule or advance its
Git link to an unpublished commit.

`patches/curobo/0001-multidimensional-collision-launch.patch` uses separate
sphere and obstacle launch dimensions for regular and swept collision checks.
This supports pair counts above Warp's scalar `wp.tid()` limit, including the
2,963,865,600-pair launch encountered with the cube-stack robot. It also pads all
IK joint-state tensors, including jerk and per-problem time steps, so requests
with different target counts can safely reuse the same solver. Collision
gradients and CUDA graph execution remain enabled. Run the patch installer and
restart the server after applying this fix; a worker that has latched a native
backend failure cannot recover until restarted.

The CUDA 12.4 PyTorch index, Python 3.12 server
selection, Python-version guards on GPU dependencies, and SharedArray build
dependency on `setuptools>=45,<78` are installation settings in this package's
`pyproject.toml`, rather than edits to backend source. Gloria registration also
uses GraspGenX's existing native lookup without changing its implementation.

To update a dependency, preserve any new local edits, select a public revision,
rebase the patch deliberately, update `backends.json` and the submodule Git link,
regenerate the lock, then rerun GPU validation. Do not use `git submodule update
--remote` as a setup step. A normal checkout uses the pinned Git links.

## Consumer audit

Both original sibling repositories are retained. At migration, neither had
commits absent from its remote-tracking refs; cuRobo was clean and GraspGenX had
only the three changes above. The original GraspGenX venv installs its sibling
checkout editable; the cuRobo venv records a local-source installation from its
sibling checkout. Neither venv was changed. MobilizeAnything's simulation project
continues to depend on sibling SwarmAgent; its dependency files were not changed.

The selected GraspGenX base install does not enable `end2end`, TensorRT, or Newton.
Some simulation/visualization packages still arrive transitively through its
upstream `scene-synthesizer[recommend]` dependency. Its end-to-end bootstrap
`end2end/setup_end2end_deps.py` fetches an older cuRobo revision (`057a96ff...`)
inside GraspGenX and reinstalls it: **do not run that bootstrap in this server
venv**. Newton is not present under `ext/` and is outside this migration. Existing
demo consumers can continue using the old sibling environment.

# Running the server
```
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools \
    --extra server --extra gpu --locked \
    manipulation-server --config manipulation_tools/configs/demo.yaml
```

### Batch candidate planning

`Client.ik(targets=[...], **robot_state)` solves up to 64 independent targets
in one cuRobo batch. Results preserve input order, including unreachable targets.
Solver caches use power-of-two batch capacities so variable request sizes can
reuse CUDA graphs.

`Client.trajectory_batch(final_poses=[...], **robot_state)` posts to
`/v1/trajectory/batch` with the same shared state and planning options as
`Client.trajectory`, except `final_poses` replaces `final_pose`. It returns an
ordered `trajectories` array, each entry carrying its `index`, `success`, action
chunk, and collision metadata. All alternatives start at the supplied measured
joints; they are not sequential waypoints. Ordinary joint-path candidates share
one batched IK solve. Direct collision-checked paths are tried for all candidates
before optimizer fallback; fallback runs only if no direct candidate succeeded.
Failure rows reflect this bounded search rather than a proof of infeasibility.
Cartesian paths retain sequential segment solving to preserve IK continuity.
The existing request deadline applies to the entire batch.

In the controller, batch IK and trajectory candidate calls look like:

```json
{"tool": "ik", "args": {"grasp_ref": "grasps_1", "indices": [0, 2, 5]}}
{"tool": "trajectory", "args": {"grasp_ref": "grasps_1", "indices": [0, 2, 5], "execute": false}}
```

Omit `indices` to check every grasp, or supply `targets` for explicit world poses.
Batch trajectories require `execute=false`; choose a successful candidate and
execute it with the existing `grasp_ref`/`grasp_index` or `final_pose` interface,
which replans from fresh measured state. A batch with some failures still returns
successful candidates; a batch with no successful candidates is a tool error.

### Reproducible sampling

Inference and planning requests accept an optional `seed` (integer from 0 to
4294967295). For example, pass `seed=42` to `Client.grasps`, `sam3`, `sam3_batch`,
`ik`, `trajectory`, `trajectory_batch`, or `reachable_grasps`. Omit it or pass
`None` to retain the previous behavior. Controller callers can set
`ExecutionConfig(seed=42)` when calling `setup_manipulation`, or set
`ManipulationConfig(seed=42)` directly; the controller forwards it to these
operations. Restart the service to load this implementation.

GraspGenX samples point indices and diffusion noise, so unseeded calls can
produce different grasps. Seeded calls reset Python, NumPy, and PyTorch RNGs
after lazy sampler construction and explicitly seed gripper collision-surface
sampling. Retry batches advance the RNG within a request rather than repeating
the same grasps. SAM3 image inference already uses evaluation mode without
intentional sampling; the seed is available for consistent request handling.
cuRobo has a default random seed, but persistent solvers advance their sampling
state. Explicitly seeded requests use caches separated by seed and reset the
native solver/planner sampling streams, including graph state, before solving.

This controls randomness; it does **not** promise bitwise determinism for every
GPU operation or across hardware/software versions. Use identical inputs,
checkpoints, robot geometry, scene, request batching, and software/hardware for
replay. CUDA kernels, solver warmup/cache state, and planning wall-clock limits
can still affect results; a seed does not remove deadlines. `num_seeds` in
cuRobo describes the number of optimization starting points, not the RNG seed.
