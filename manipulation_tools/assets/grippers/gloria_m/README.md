# Gloria M

Gloria preparation and native registration are implemented. From the
MobilizeAnything root, after backend and standard-asset setup:

```bash
uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/prepare_gloria_m.py \
    --config manipulation_tools/configs/local.yaml
CUDA_VISIBLE_DEVICES=1 uv run --project manipulation_tools --extra server --extra gpu --locked python \
    manipulation_tools/scripts/validate_gloria_m.py \
    --config manipulation_tools/configs/local.yaml --render
```

The default source is this versioned directory: `manifest.json`,
`urdf/Gloria_M.urdf`, and `meshes/`, including `meshes/gripper_adapter.obj`.
All source mesh references resolve locally; no SwarmAgent checkout is required.
`provenance.json` records the original source revision and hashes. The raw URDF
and meshes were copied unchanged; the manifest's adapter path was changed from
the sibling arm directory to the bundled mesh. The unused upstream `link3.STL`
is retained for source completeness, but is not part of the assembly.

`--source-dir` overrides this bundled embodiment directory. Alternative sources
must keep their manifest and URDF mesh paths resolvable. `--output-dir`
overrides the generated bundle location; `--no-register` prepares a standalone
bundle. Default paths come from the config file, independent of the shell's
working directory. Explicit CLI overrides resolve from the shell's directory.

The command checks source hashes, preprocessing code/version, and output hashes.
An unchanged bundle is reused. Stale managed bundles are regenerated; edited
outputs, extra files during replacement, or conflicting native registrations
are rejected without overwriting user work. To keep a modified bundle, choose
another output directory and use `--no-register` for that variant.

## Bundle and registration

The default self-contained bundle is `data/grippers/generated/gloria_m/`:

- `config.json`: native open/close joints, canonical frame, sweep volumes, bounds.
- `gripper.urdf`: base-rooted native model with `joint1`/`joint2` names.
- `mounted.urdf`: adapter-rooted model with `left_jaw`/`right_jaw` names.
- `manifest.json` and `meshes/`: packaged simulator description, including the
  external adapter and separate housing/path visuals.
- `vis_mesh.obj`, `coll_mesh.obj`, and `collision_{open,half,closed}.obj`: canonical
  geometry with adapter included. The native collision mesh is the open state;
  use the appropriate state or articulated model for a moving gripper.
- `points.json`: deterministic real surface samples for open/closed states.
- `registration.json`: source/artifact hashes, mapping, frame transforms,
  contact policy, and preparation fingerprint.
- `preview.png`: open, halfway, and closed geometry with sweep overlays.
- `source.urdf.txt`: unchanged raw URDF for provenance, not the executable export.

Native registration adds a symlink named `gloria_m` beside the standard grippers
in the existing configured `gripper_descriptions` checkout. No backend patch is
needed and standard grippers remain available. `data/grippers/registry.json`
records the custom bundle for the future service. The generated directory is
self-contained; the registration symlink is local and should be recreated after
moving a checkout. Preparation does not modify the bundled source assets.

Native callers use the same environment setup as backend validation:

```python
import os
os.environ['GRASPGENX_CHECKPOINT_DIR'] = '/absolute/data/checkpoints/graspgenx'
os.environ['GRASPGENX_GRIPPER_CFG_DIR'] = '/absolute/data/grippers/gripper_descriptions'
from graspgenx.x_grippers import resolve_gripper_info
info = resolve_gripper_info('gloria_m')
# With a loaded released model/config:
# sampler = GraspGenXSampler(cfg, gripper_name='gloria_m', model=model)
```

The selected released model uses `sweep_volume_v2`. Its real sweep parameters,
meshes, and point samples are prepared here. TSDF and trained PointNet VAE caches
are **not** generated or supported. Native lookup supplies its usual unused
fallback tensors and prints warnings for those two missing caches. The validator
rejects other conditioning modes rather than treating those tensors as valid
representations. Grasp/IK HTTP operations are not implemented yet.

## Geometry and frames

All distances are metres. `T_A_B` means the pose of frame B expressed in A.
Canonical GraspGenX +X follows raw-base +Z (jaw separation), +Y follows raw-base
−Y, and +Z follows raw-base +X (approach). The canonical origin remains at the raw
base origin. The adapter and simulator tool frame are not this origin.

The manifest supplies the authoritative mounted assembly transforms. The raw
URDF rounds the left-jaw rotation to −3.1416; preparation verifies agreement to
1e-5 in transform elements and exports the manifest's exact half-turn. Its
virtual tool sphere and obsolete MuJoCo contact tags are omitted from physical
geometry. The manifest's mass, inertia, adapter rotation, tool relationship,
controller settings, mount metadata, and collision exclusions are retained.
Module-face placement still depends on the assembled robot's mount configuration.

`registration.json` records `T_grasp_base`, `T_grasp_adapter`, `T_grasp_tool`, and
`T_tool_grasp`. Convert a native predicted pose with:

```text
T_world_tool = T_world_grasp × inverse(T_tool_grasp)
```

The native `fingertip` field is the **sweep center**, approximately
`[0.000153, 0.00008373, 0.118750]`; it is not the simulator's `tool0`, whose raw
base position is `[0.1295, 0, 0]`. Use the recorded transforms for tool targets.

Sweep construction adapts the pinned GraspGenX wizard's inner-finger box method:
select opposing planar contact surfaces, restrict to the distal 20 mm and at
least 2 mm beyond the palm, inset the tip by 0.5 mm, and inscribe pad rectangles.
The sweep uses the gap along X and the overlap of those pads along Y/Z. The
resulting dimensions are about `100 × 11.738 × 19.5` mm open and
`50 × 11.738 × 19.5` mm halfway closed. Closed gap is zero within mesh precision.
The full gripper bounds are stored separately, never substituted for the sweep.
The exported bundle conservatively marks symmetry false because the complete
housing/adapter geometry and small offsets are not exactly symmetric.

## Validation

On 2026-10-02, the A800 GPU check loaded the released model, resolved Gloria and
Franka natively, and returned 16 finite Gloria poses/scores from 64 proposals on
a sampled box. This establishes inference, not learned grasp quality; scene
collision checks on those generated grasps remain unchecked.

Exported native/mounted URDF FK agreed within `1.61e-16` in transform elements;
MuJoCo FK agreed within `2.22e-16`. FCL confirmed both inset inner sweep boxes do
not intersect the gripper, including its palm and adapter. All exported URDF
mesh paths resolve inside the bundle.

A separate headless MuJoCo test used the packaged geometry, inertias, manifest
jaw gains/force limits, and a dynamically welded moving fixture. A prescribed
centered pinch lifted a `35 × 20 × 25` mm, 30 g box by `0.1165` m for a `0.12` m
fixture lift. Both fingers maintained contact during the final 0.5 s hold, with
no forbidden palm/adapter/object or gripper/table contacts. Contact friction was
0.8; MuJoCo used convex mesh collisions. This is an asset/mapping smoke test,
not a learned-grasp benchmark or full robot/evaluator integration.

Reports, trace, inference arrays, and render artifacts are in
`data/validation/gloria_m/`: `validation.json`, `simulation.json`, `trace.json`,
`inference.npz`, `pinch.xml`, `pinch.gif`, and `hold.png`. `--render` is optional;
`--skip-inference` runs only geometry/physics checks and explicitly records
inference as not run. The validation code and 20 package tests cover repeatability,
source preservation, stale rebuilds, edited-output protection, joint validation,
registration conflicts, source geometry, and frame agreement.

The small `config.reference.json` and `registration.reference.json` files here
are historical snapshots from validation before the source was bundled, for
review/provenance. Their source paths and fingerprints reflect that earlier
layout. Runtime consumers
must read their generated bundle, whose fingerprint detects later source changes.
