# Input type

`--input-type` controls the information available to the design agent and its controllers. Choose `ground_truth` (default) for benchmark scene descriptions and privileged state, or `rgbd` for calibrated cameras and robot proprioception. This setting applies during both design trials and final scoring.

## Compare the information boundary

| Information | `ground_truth` | `rgbd` |
| --- | --- | --- |
| Assignment | Selected suite, task/workspace DSL, layout, and style documents. | Task IDs and natural-language goals in `inputs/manifest.json`. |
| Scene geometry before design | Selected scene assets and authored geometry/transforms. | Robot-free, calibrated 512 × 512 captures for each task, trial seed, and authored camera. |
| Mounts | Authored mount definitions in workspace inputs. | Permitted mount IDs only; no mount transforms. Infer geometry from images and depth. |
| Hardware inputs | Required tool profile, hardware schemas, physics defaults, and selected imported-arm assets where applicable. | Same hardware interface; robot/tool assets remain available. |
| Live observations | Benchmark observations with privileged scene/task state enabled. Exact fields depend on the task. | Only `joint_position`, `joint_velocity`, `joint_effort`, and `rgbd[camera_id]`. |
| Controller context | Joint/action metadata, timing, seed, cameras, and portable `planning` geometry. | Joint/action metadata, timing, seed, and cameras; no scene planning geometry. |
| Trial step diagnostics | Simulation time and contacts. | Simulation time. |
| Terminal trial feedback | Reward, success/failure, timing, effort, stop reason, and detailed evaluator metrics. | Aggregate reward, success/failure, timing, effort, and stop reason; detailed metrics stay on the host. |
| Final host report | Full scoring measurements. | Full scoring measurements, kept outside the sensor controller's input boundary. |

Neither mode exposes live environment handles, task implementation modules, or evaluator objects to the agent. The [sandbox](sandbox.md) runs physics and evaluation on the host and transfers data through explicit interfaces.

## Ground-truth inputs

The runner copies only the selected suite/task documents, layout/style, and allowlisted scene assets into `/opt/codesign/inputs/`, preserving relative asset references. `/work/AGENTS.md` lists the relevant paths and task IDs. The agent can use those files to reason about task constraints, workspace geometry, permitted mounts, and required contacts.

At reset, `sim.context` includes `planning`: scene XML and referenced assets exported for an independent local MuJoCo model. The client materializes portable assets for controller use. This model is separate from the host's simulation; read changing state from observations.

With `--controller-api motion`, use `MotionController` and `MujocoPlanner`. With `--controller-api base`, the same scene data and privileged observations remain available, but the supplied motion/planner APIs are removed. Implement your own algorithms using that data. See [controller type](controller_type.md).

## RGB-D inputs

RGB-D mode requires at least one authored workspace camera. Before the design session starts, the host captures every camera for every task and trial seed without a visible candidate robot. `/opt/codesign/inputs/manifest.json` lists goals, task IDs, permitted mount IDs, camera IDs, and capture directories. Each capture contains:

| File | Purpose |
| --- | --- |
| `rgb.png` | Color image. |
| `depth.npy` | Float32 metric axial depth; zero means invalid. |
| `calibration.json` | Camera intrinsics, optical-to-world transform, clipping distances, and timestamp. |
| `depth_preview.png` | Depth visualization for inspection, not metric reconstruction. |

During a trial, reset and step observations contain current frames, including the mounted robot and scene changes. `sim.observe()` reads current sensors and `sim.render_rgbd(camera_id)` reads one calibrated frame without advancing physics. Each live frame contains `rgb`, `depth_m`, `valid_depth`, `intrinsics`, `camera_to_world`, `near_m`, `far_m`, and `time_sec`.

Depth measures optical +Z in metres; +X points right and +Y down. Pixel centres use integer coordinates. `camera_to_world` transforms optical points into world coordinates. Invalid samples, including clipping-boundary samples, have zero depth. Use the exported `rgbd.load_capture()` and `rgbd.point_cloud()` helpers to reconstruct points; see the [RGB-D capture guide](rgbd.md) for an example.

Scene DSL, scene meshes/MJCF, privileged object poses, contact identities, and detailed trial evaluator metrics are not exported. Camera calibration supplies a world frame but does not reveal scene geometry or workspace mount transforms. Estimate those from sensors; use your hardware assets for robot kinematics.

## Input type and controller API

Input type selects information; `--controller-api` selects supplied control software. Both are recorded independently in the run configuration.

| Combination | Required controller behavior |
| --- | --- |
| `ground_truth` + `motion` | Inherit `MotionController.control()`, provide `program()`, and construct an independent `MujocoPlanner`. |
| `ground_truth` + `base` | Directly inherit `BaseController` and implement `control(obs)` with your own planning/control logic. Privileged inputs remain available. |
| `rgbd` + `motion` | Implement a sensor `BaseController` with `planning_backend = None` and `requires_privileged_obs = False`. The motion SDK is exported, but the standard scene planner contract is unavailable. |
| `rgbd` + `base` | Directly inherit `BaseController` and implement the same sensor contract. Motion/planner modules are not exported. |

The offline evaluator enforces the corresponding controller contract on separate scoring seeds. Changing the input type does not change the chosen [hardware policy](hardware_policy.md), the physical task, or the shared-hardware requirement. See [the experiment guide](codesign.md) for commands and budgets.
