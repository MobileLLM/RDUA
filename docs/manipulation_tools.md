# Manipulation tools: usage and APIs

`manipulation_tools` provides an isolated environment for GraspGenX grasp
generation, cuRobo kinematics/inverse kinematics, and Gloria M asset preparation.
It currently exposes setup/preprocessing Python functions and command-line tools.
**The persistent HTTP server and HTTP client are not implemented.** There is no
installed `manipulation-server` command, listening port, or callable REST endpoint.
Installing the `server` extra adds PyYAML configuration support; it does not start
a service. Use the local commands and Python functions below today.

## Install and prepare the environment

Run all commands from the MobilizeAnything repository root. The GPU environment
uses its own Python 3.12 and `.venv` under `manipulation_tools/`, separate from the
simulation project's Python 3.13 environment. Prerequisites are uv, Git with
Git LFS, a C/C++ build toolchain, and an NVIDIA driver compatible with CUDA 12.4.
Checkpoints and standard gripper descriptions require several GB of storage.

```bash
git submodule update --init --recursive
uv run --no-project python manipulation_tools/scripts/apply_backend_patches.py
uv sync --project manipulation_tools --extra server --extra gpu --locked
uv run --project manipulation_tools --extra server --extra gpu --locked manipulation-setup \
    --config manipulation_tools/configs/local.yaml --init-data
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/fetch_backend_assets.py \
    --config manipulation_tools/configs/local.yaml
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/prepare_gloria_m.py \
    --config manipulation_tools/configs/local.yaml
```

Patch application must precede installation. It is idempotent and verifies pinned
backend revisions and file hashes. The preserved GraspGenX patch adds Docker
`cmake`, restricts Python to `>=3.10,<3.13`, disables its TensorRT extra, and
retains its Python 3.10 version file. This project's Python selection remains
3.12; cuRobo has no local patch. See the
[package README](../manipulation_tools/README.md) for installation details and
[backends.json](../manipulation_tools/backends.json) for exact source/asset pins.

Keep `--extra gpu` in subsequent GPU commands: uv can remove those dependencies
when syncing without that extra. Select an available GPU with
`CUDA_VISIBLE_DEVICES`; the process sees the selected device as logical GPU 0.

For configuration/setup only, omit `--extra gpu` from sync and setup commands.
For a client environment, the base package installs without runtime dependencies:

```bash
uv pip install --python /path/to/client/venv/bin/python \
    -e /absolute/path/to/MobilizeAnything/manipulation_tools
```

The `manipulation_tools.client` namespace currently contains no request methods.
The editable base install alone does not install GPU backends or prepare assets.

## Configure paths

The supplied `manipulation_tools/configs/local.yaml` contains:

```yaml
paths:
    data_dir: ../data
    curobo: ../ext/curobo
    graspgenx: ../ext/GraspGenX
    gloria_source: ../assets/grippers/gloria_m
```

Paths resolve relative to the configuration file, independently of the shell's
working directory. Use absolute paths when moving the config outside this
checkout. Exactly these four keys are required under `paths`; unknown keys and
empty/non-string values are rejected.

Gloria's manifest, raw URDF, housing/jaw meshes, and mount adapter are bundled
under `manipulation_tools/assets/grippers/gloria_m/`. All source mesh paths resolve
inside that directory. Its `provenance.json` records the original SwarmAgent
revision and file hashes; preparation needs no sibling SwarmAgent checkout.

Generated bundles, checkpoints, gripper assets, caches, and reports live under
the configured `data_dir`, which defaults to ignored `manipulation_tools/data/`.

## Command-line interfaces

### Check setup

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked manipulation-setup \
    --config manipulation_tools/configs/local.yaml
```

`--config PATH` is required. `--init-data` creates the storage root and its
`checkpoints`, `geometry`, `robots`, `grippers`, and `.cache` directories. Without
that flag, setup does not create directories. It checks backend source paths,
Gloria prerequisite files, and storage writability using a removed temporary file.
It prints a JSON report:

```json
{
    "prerequisites_present": true,
    "backend_readiness": "not_implemented",
    "checks": {
        "curobo": {"path": "/checkout/manipulation_tools/ext/curobo", "present": true, "missing": []},
        "graspgenx": {"path": "/checkout/manipulation_tools/ext/GraspGenX", "present": true, "missing": []},
        "gloria_source": {"path": "/checkout/manipulation_tools/assets/grippers/gloria_m", "present": true, "missing": []},
        "data_dir": {"path": "/checkout/manipulation_tools/data", "writable": true, "error": null}
    }
}
```

Exit code `0` means prerequisites exist and storage is writable, `1` means a
prerequisite/writability check failed, and `2` means a configuration, filesystem,
or missing configuration-dependency error. Setup does not load models or test GPU
readiness; `backend_readiness` remains `not_implemented` even after success.

### Prepare and register Gloria M

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/prepare_gloria_m.py \
    --config manipulation_tools/configs/local.yaml
```

| Argument | Meaning |
| --- | --- |
| `--config PATH` | Required configuration file. |
| `--source-dir PATH` | Override the bundled source embodiment. |
| `--output-dir PATH` | Override `data_dir/grippers/generated/gloria_m`. |
| `--no-register` | Generate a standalone bundle without native lookup or registry changes. |

Explicit source/output overrides resolve relative to the shell's working
directory. Preparation prints JSON containing `gripper_id`, the absolute bundle
path, its fingerprint, and `native_registration`.

The bundle contains native/mounted URDFs, copied meshes, open/half/closed collision
geometry, deterministic surface samples, sweep volumes, frame transforms,
`registration.json`, and a preview. Native registration creates a `gloria_m`
symlink under the downloaded standard gripper repository's
`gripper_descriptions/assets/x_grippers/` and updates `data_dir/grippers/registry.json`.
Standard grippers remain available. Recreate registration after moving a checkout.

Preparation reuses unchanged bundles and rebuilds stale managed bundles. It
rejects edited outputs, unknown files during replacement, unmanaged output
directories, overlapping source/output directories, and conflicting registrations.
Preserve custom variants in a separate output directory with `--no-register`.

### Validate backend inference and IK

```bash
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_backends.py \
    --config manipulation_tools/configs/local.yaml \
    --output manipulation_tools/data/backend-validation.json
```

Both `--config` and `--output` are required. This command loads released GraspGenX
generator/discriminator weights, generates native Franka grasps on synthetic
points, solves a Franka IK target with cuRobo, and checks independent FK within
5 mm and 0.05 rad. It verifies source revisions, patches, assets, and editable
imports, and writes a JSON report with package/GPU versions and results.

### Validate Gloria geometry, inference, and physics

```bash
CUDA_VISIBLE_DEVICES=0 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_gloria_m.py \
    --config manipulation_tools/configs/local.yaml --render
```

`--config` is required; `--bundle PATH` selects an alternative generated bundle,
`--render` adds render artifacts, and `--skip-inference` skips model loading while
retaining geometry/frame checks and the prescribed MuJoCo pinch/lift test.
Keep the GPU extra installed even with `--skip-inference`, because it supplies
the geometry/physics dependencies.

Reports are written under `data_dir/validation/gloria_m/`, including
`validation.json`, `simulation.json`, and `trace.json`. Inference adds
`inference.npz`; rendering adds `pinch.gif` and `hold.png`.
These checks establish working inference, frame agreement, and a representative
asset smoke test. They do not establish learned grasp quality or full robot
controller integration; scene collision checks for generated grasps remain unchecked.

## Implemented Python APIs

These are local Python functions, not remote calls. Configuration/setup requires
the `server` extra; preprocessing requires the geometry dependencies supplied by
the GPU environment. Backend adapters are currently a reserved namespace.

| Import | Signature | Result and behavior |
| --- | --- | --- |
| `manipulation_tools.server.config.Paths` | `Paths(data_dir, curobo, graspgenx, gloria_source)` | Frozen dataclass with four `Path` fields. |
| `manipulation_tools.server.config.load_paths` | `load_paths(config: Path) -> Paths` | Validate configuration and resolve paths; raises `ValueError`, YAML parsing errors, or filesystem errors for invalid inputs. |
| `manipulation_tools.server.setup.inspect_paths` | `inspect_paths(paths: Paths, *, initialize=False) -> dict` | Return the setup report above; optionally initialize storage. |
| `manipulation_tools.preprocessing.gloria.prepare` | `prepare(source: Path, output: Path) -> dict` | Prepare/reuse the bundle and return registration metadata, including fingerprint, source/artifact hashes, frame transforms, and joint mapping. |
| `manipulation_tools.preprocessing.gloria.register` | `register(output: Path, native_root: Path, registry: Path) -> None` | Register a prepared bundle using native GraspGenX lookup and a JSON registry; requires standard assets first. |

Example, executed in the manipulation environment after fetching standard assets:

```python
from pathlib import Path

from manipulation_tools.server.config import load_paths
from manipulation_tools.server.setup import inspect_paths
from manipulation_tools.preprocessing.gloria import prepare, register

paths = load_paths(Path("manipulation_tools/configs/local.yaml"))
report = inspect_paths(paths, initialize=True)
if not report["prerequisites_present"]:
    raise RuntimeError(f"Missing setup prerequisites: {report['checks']}")

bundle = paths.data_dir / "grippers/generated/gloria_m"
metadata = prepare(paths.gloria_source, bundle)
register(
    bundle,
    paths.data_dir / "grippers/gripper_descriptions",
    paths.data_dir / "grippers/registry.json",
)
print(metadata["fingerprint"])
```

For direct native GraspGenX calls, set `GRASPGENX_CHECKPOINT_DIR` to
`data_dir/checkpoints/graspgenx` and `GRASPGENX_GRIPPER_CFG_DIR` to
`data_dir/grippers/gripper_descriptions` **before importing GraspGenX**. Otherwise
native imports may download assets into the backend checkout. The existing
[backend validation script](../manipulation_tools/scripts/validate_backends.py)
shows model loading, `GraspGenXSampler.run_inference`, cuRobo IK, and FK verification
using the pinned backends. The persistent HTTP service wraps these operations; see the server guide below.

## Local HTTP service

The service keeps GraspGenX loaded and caches cuRobo solvers behind a loopback
HTTP interface. See the [server guide](manipulation_server.md) for commands,
request schemas, examples, and validation limitations.

Register robots with `client.register_file("/path/to/robot.yaml")`. The YAML
specifies `asset_root`, a root-relative URDF, base/tool links, active and locked
joints, defaults, and a supported gripper. Relative asset roots resolve against
the YAML directory; URDF mesh references resolve against the URDF directory and
must stay inside the root. Scene meshes likewise reference local asset roots.
The server reads these files directly; there is no ZIP upload or artifact API.
Files must be visible to the server. Registration fingerprints track source
contents and configuration; changed sources require registration again.

The usage sequence is readiness check, gripper discovery, robot registration,
preparation polling, optional scene registration, then grasp generation and IK
(or the combined reachable-grasps operation).

## Frames, units, and interpretation

Distances use metres, joint angles use radians, and quaternions use explicit
`wxyz` ordering. `T_A_B` is the pose of frame B expressed in frame A. Gloria's
canonical grasp frame differs from its simulator `tool0` frame; use the transforms
in the generated `registration.json` rather than treating them as interchangeable:

```text
T_world_tool = T_world_grasp × inverse(T_tool_grasp)
T_base_tool = inverse(T_world_base) × T_world_tool
```

Model confidence, collision validity, and IK success are separate quantities.
An absent scene check means unchecked. Failed IK means no solution found within
the solve budget. A successful IK result supplies joint targets, rather than a
validated trajectory. Intended finger/object contact and forbidden palm/adapter
or environment contact require different collision policies.

Gloria currently supports the released `sweep_volume_v2` conditioning only;
trained PointNet VAE and TSDF caches are not prepared. See the
[Gloria asset guide](../manipulation_tools/assets/grippers/gloria_m/README.md)
for geometry/frame details and the
[validation record](../manipulation_tools/VALIDATION.md) for measured results.
