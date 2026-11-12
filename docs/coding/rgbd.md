# RGB-D coding experiments

Select `--input-type rgbd` to replace ground-truth scene inputs and runtime state
with calibrated RGB-D and robot proprioception:

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL --robot-kind franka --input-type rgbd
```

`ground_truth` is the default and retains the existing DSL export, privileged
observations and MuJoCo planning context. Input type is recorded in `config.json`
and `result/report.json`.

## Preparation

The host validates the benchmark privately. `codesign/coding/inputs/` selects
either the existing DSL/asset export or seeded RGB-D scenario capture. RGB-D
preparation composes each task's scenario and runtime preview visuals, with no
visible candidate robot. It captures every authored workspace camera at 512×512
for each trial seed before the design clock starts, without consuming trials.
Scoring seeds are never used for input capture. A workspace with no camera fails
preparation. Depth is explicitly enabled even for cameras authored with it off.

The public `inputs/manifest.json` contains only language goals, task IDs, permitted
mount IDs, camera IDs, capture locations and sensor conventions. Each view has
`rgb.png`, float32 `depth.npy`, `calibration.json` and `depth_preview.png`.
Mount identifiers are required by the existing deployment API; mount transforms,
target entities and attachment geometry are withheld. Robot/tool assets and
schemas remain public as the agent's own hardware interface.

Preview capture uses benchmark `compose_task_preview`, including seeded
`preview_workspace` hooks. Task authors must keep those hooks consistent with
runtime reset visuals. Live trial and final frames always come from actual
runtime state, including candidate robots and current task dynamics.

## Runtime contract

RGB-D controllers define one concrete `BaseController` subclass per task and
implement `control(obs)`, with `planning_backend = None` and
`requires_privileged_obs = False`. The existing ground-truth `MotionController`
and mandatory scene-backed `MujocoPlanner` contract is retained for ground-truth
runs. A sensor-based controller can implement local perception/planning itself.

| Channel | RGB-D contents |
| --- | --- |
| Context | Task ID, timing, robot joint IDs/action bounds/target ranges, episode seed, camera IDs |
| Observation | Robot joint position/velocity/effort and `rgbd[camera_id]` |
| Camera frame | RGB, axial metric depth, valid-depth mask, intrinsics, optical-to-world transform, clipping limits, time |
| Step diagnostics | Simulation time |
| Terminal feedback | Aggregate reward, success/failure, steps, timing/effort accounting and stop reason |

Depth values are metres along optical +Z. Zero is invalid; the mask also excludes
near/far clipping endpoints. Optical coordinates use +X right, +Y down, +Z forward
and integer pixel centres. `camera_to_world` maps optical XYZ into world metres.
The public `rgbd` module provides `load_capture(directory)` and
`point_cloud(frame, stride=...)`; the latter returns world XYZ and aligned RGB.

`Simulator.reset` and `step` return all camera frames. `Simulator.observe()` reads
current sensors without advancing time or consuming a reset. `render_rgbd(camera)`
returns one calibrated frame; `render(camera)` preserves RGB-only inspection.
Camera selection is restricted to the selected workspace's authored IDs.

## Information boundary

RGB-D exports contain no environment/task DSL, scene meshes/textures, scene MJCF,
planning assets, ground-truth object poses, privileged observations or contact
identities. Context construction does not call the scene planning exporter.
Observation fields are explicitly allowlisted on both trial and final worker
paths, even if an environment unexpectedly adds fields. Detailed terminal
evaluator metrics remain in private host logs and the host's final report.
Errors sent through the trial socket use fixed error codes; full exceptions
stay private. Unknown operations or extra request fields are rejected.

The existing Bubblewrap namespace hides the repository, private logs, benchmark
implementations and host simulator process. Only public inputs, own work and
explicit service endpoints are mounted. Offline final workers receive the same
sensor contract without credentials or simulator/inference sockets. Controllers
cannot acquire the scene model by changing a client flag or requesting another
input mode. This boundary protects simulator data; it does not erase knowledge
already present in a model or deducible through physical interaction and task
feedback.

Final controllers must be standalone: freezing retains hardware/mount YAML and
each task's Python file. Embed required perception code/constants in the task
file. Final scoring has no external inference service.
