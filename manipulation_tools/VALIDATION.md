# Dependency migration validation

## SAM3 integration (2026-10-10)

- Official SAM3 submodule pinned at `0570b3a5be9c4e694f23d85232fb55f4a6f1f7fc`.
- Locked server/GPU/SAM3 environment installed with Python 3.12.14,
  PyTorch 2.6.0+cu124, torchvision 0.21.0, and shared `timm==1.0.30`.
- All 53 manipulation-tools tests passed, including seven SAM3 tests covering
  HTTP contracts, validation, missing checkpoints, score ordering, binary mask
  encoding, client requests, and no-match responses.
- SAM3 image encoder and text-prompt decoder executed on an A800 with untrained
  weights and bfloat16 autocast; output shapes were scores `[0]`, boxes `[0,4]`,
  masks `[0,1,48,64]` for a 64x48 image. This is execution compatibility only,
  not a real segmentation-quality check.
- Existing trained GraspGenX inference and cuRobo IK passed with the shared timm
  override: 16 grasps, FK position error `4.30e-8` m, rotation error `0` rad.
  The report is at ignored `data/sam3-integration-backends.json`.
- Real SAM3 checkpoint download returned HTTP 401 (`GatedRepoError`). Trained
  SAM3 inference and a live checkpoint-backed `/v1/sam3` call remain unverified
  until approved Hugging Face credentials or a local checkpoint are available.
  Run `scripts/setup_sam3.py`, then `scripts/validate_sam3.py` as documented in
  the README. No tokens are recorded in code or validation reports.

## Original migration

Validated on 2026-10-02 with Python 3.12.14, an NVIDIA A800-SXM4-80GB,
driver 570.86.10, system CUDA toolkit 12.8, and the revisions in `backends.json`.

| Package | Installed version |
| --- | --- |
| PyTorch | 2.6.0+cu124 |
| GraspGenX | 1.0.0, editable migrated checkout + preserved local patch |
| cuRobo | 0.8.0.post1.dev43, editable migrated checkout |
| cuda-core | 0.7.0 |
| warp-lang | 1.17.0 |

`scripts/validate_backends.py` passed in a single process with both capabilities
loaded on the same GPU:

- Released generator and discriminator loaded: 141,156,167 parameters total.
- Native `franka_panda` lookup and trained inference returned 16 finite grasp
  poses and scores for a synthetic point cloud (seed 42).
- Franka IK solved a target at `[0.4, 0, 0.4]` metres with quaternion wxyz
  `[1, 0, 0, 0]`. Independent FK, after selecting active joints by name,
  measured position error `4.30e-8` m and rotation error `0` rad at float32
  precision, within the declared 0.005 m / 0.05 rad tolerances.
- cuRobo used its `cuda_core` runtime compilation backend with CUDA graphs.
- The upstream single/batched/differentiable FK example also passed.
- `uv pip check` reported all installed packages compatible.
- All 13 foundation, patch-protection, and asset-integrity unit tests passed.
- Repeated patch application and asset fetching passed; Git LFS verified both
  pinned asset repositories.

The raw report and log are runtime artifacts at `data/backend-validation.json`
and `data/backend-validation.log`. Reproduce with the commands in `README.md`;
random solver choices and timings can vary.

PointNet++ emits an optional-extension warning on import. The released weights
use `ptv3vanilla`, which ran successfully without that extension. TensorRT,
PointNet++ models, and the GraspGenX end-to-end simulation demo are not validated.

Grasp generation on synthetic points establishes functioning inference, not
grasp quality. Scene collision checks are unchecked. Gloria registration,
multiple robot configurations, HTTP concurrency, and controller/simulator
integration remain later plan gates.

## Gloria M (step 3)

Gloria preparation, native name lookup, real-model inference, inner-volume
collision checks, exported/MuJoCo FK, and a representative prescribed pinch/lift
passed. All 20 package tests passed. See
[Gloria details](assets/grippers/gloria_m/README.md) for measured geometry,
frame semantics, limitations, and reproduction commands. These newer checks
supersede the earlier statement that Gloria registration was pending; the
original backend-only validation remains scoped as described above.
