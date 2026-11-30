# RGB-D inputs

Add `--input-type rgbd` to the [run command](codesign.md). The design session receives task goals, calibrated images, and robot proprioception. The benchmark scene and task state stay on the host. Start with the [input comparison](input_type.md) for the ground-truth/RGB-D boundary and [controller types](controller_type.md) for the input/API combinations.

## Read the exported captures

Start with `/opt/codesign/inputs/manifest.json` inside the sandbox. It lists task IDs, language goals, permitted mount IDs, cameras, and capture directories. Before the design clock starts, the runner captures every authored camera at 512 × 512 for each task and trial seed. These previews contain no visible candidate robot. Mount IDs name allowed attachment points and come without mount transforms. Robot and tool assets describe the candidate's hardware.

Each capture directory contains `rgb.png`, float32 `depth.npy`, `calibration.json`, and `depth_preview.png`. Load the first three files and project valid pixels to world coordinates with the exported `rgbd` module:

```python
import json
from pathlib import Path

from rgbd import load_capture, point_cloud

root = Path("/opt/codesign/inputs")
manifest = json.loads((root / "manifest.json").read_text())
capture = manifest["tasks"][0]["captures"][0]
frame = load_capture(root / capture["directory"])
xyz, colors = point_cloud(frame, stride=4)
```

Depth is axial distance along optical +Z in metres. Optical +X points right and +Y down, with pixel centres at integer coordinates. Zero marks invalid depth, including samples at the near or far clipping boundary. `camera_to_world` transforms optical XYZ into world coordinates.

## Write and test a sensor controller

Each task file defines one concrete `BaseController` with `planning_backend = None` and `requires_privileged_obs = False`, and implements `control(obs)`. Use `context["actions"]` for each robot's action IDs, bounds, and physical joint target ranges. The [RGB-D deployment template](../codesign/.skills/templates/rgbd-skill.md) contains an example that holds the current joint positions.

| Channel | Data available to the controller or trial client |
| --- | --- |
| Context | Task ID, control interval, joint and action metadata, episode seed, camera IDs, and main camera. |
| Observation | `joint_position`, `joint_velocity`, `joint_effort`, and `rgbd[camera_id]` for every authored camera. |
| Camera frame | `rgb`, `depth_m`, `valid_depth`, `intrinsics`, `camera_to_world`, `near_m`, `far_m`, and `time_sec`. |
| Trial feedback | Simulation time while stepping. Terminal results include aggregate reward, success/failure, step count, timing, effort, and stop reason. |

Use the [trial API](simulator.md#run-a-trial) to step the controller. Reset and step return live observations, including any mounted robots and changes to the scene. `observe()` reads the current sensors and `render_rgbd(camera)` retrieves one camera frame.

## Trace the input boundary

[`inputs/rgbd.py`](../codesign/inputs/rgbd.py) renders previews through the benchmark's seeded task preview hooks. When adding a task, keep its `preview_workspace` hook consistent with reset visuals and provide at least one workspace camera. The runner enables depth for those cameras.

[`TaskSuite`](../codesign/task_suite.py) constructs controller context without scene planning geometry and allowlists the observation fields above for trials and final scoring. The host keeps scene DSL and meshes, object poses, contact identities, and detailed evaluator metrics. Full metrics are available in the host's final report. The offline worker receives the same sensor contract on the scoring seeds.
