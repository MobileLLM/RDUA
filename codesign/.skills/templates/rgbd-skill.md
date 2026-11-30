---
name: deploy-rgbd
description: Design shared robot hardware and standalone sensor-based controllers from calibrated RGB-D observations.
---

# Robot design from RGB-D

Read `/work/AGENTS.md` for the hardware policy, required `eef_tool`, deliverables
and budgets. Read `/opt/codesign/inputs/manifest.json` for task IDs, language goals,
permitted mount IDs and initial RGB-D captures. Each task/seed/camera directory
contains RGB PNG, float32 metric `depth.npy`, `calibration.json` and a depth
preview. `from rgbd import load_capture, point_cloud` loads and projects them.
Depth is axial distance along optical +Z in metres. Zero depth is invalid.
Optical axes are +X right, +Y down, +Z forward; integer image coordinates are
pixel centres. `camera_to_world` maps optical XYZ to world XYZ in metres.

The scene is available through pixels and depth. There is no environment DSL,
scene MJCF, portable planner model, object pose oracle, segmentation oracle,
privileged task state, contact identity list or detailed evaluator metrics.
Mount IDs are permitted attachment selectors, with no poses or geometry.
Infer obstacles, targets, robot placement and changes in the world from sensors.

## Hardware and mounting

Robot and mount schemas are under `/opt/codesign/sdk/byorobotsim/schemas/`.
Read `/opt/codesign/physics_defaults.json` and the required tool profile under
`/opt/codesign/tool_profiles/`. Robot/tool definitions describe your own hardware
and may be used for local kinematics. Do not assume a simulator planning context.
Validate documents with `load_validated_document` from
`byorobotsim.sim.core.document_validation`, using `robot.embodiment.schema.yaml`
or `robot.mount.schema.yaml`. Omit host-relative `$schema` fields.

- `modular`: use schema 6.0; deliver contiguous `robot_1.yaml` through
  `robot_n.yaml`. Use connected `arm`, `joint`, and `tool` modules, opposing
  connection faces, at most 256 modules and arm sizes at most 100 per axis.
  Each tool uses the required profile. Mount an unused root module face with
  `robot_face`, for example `base:-z`. Do not set `mount_yaw`.
- `franka`: use schema 7.0 and `source: {embodiment: franka-panda}`. Deliver
  `robot.yaml`. Replace `panda_hand_joint` with the required tool, using an
  explicit `mount_pose` relative to retained flange `panda_link8`. Preserve
  installed arm hardware. Mount using `robot_frame: base`; omit `base_structure`.
- `adaptive-franka`: use the Franka rules above and optionally add a rigid
  `base_structure` containing only `arm` modules. Connect Franka `base` through
  `robot_attachment` to an unused structure face. With a structure, mount an
  unused root face using `robot_frame: base_structure/<root_module>:<face>`.
- `ur5`: use schema 7.0 and `source: {embodiment: ur5-wsg}`. Deliver `robot.yaml`.
  Replace `ee_fixed_joint` with the required tool, relative to `wrist_3_link`.
  A nominal tool mount uses position `[0.0, 0.0823, 0.0]` and WXYZ quaternion
  `[0.7071067811865476, -0.7071067811865476, 0.0, 0.0]`. Preserve installed arm
  hardware and mount using `robot_frame: base`.

All policies use mount schema 1.0, at most eight instances, and shared hardware,
mounts and initial poses across tasks. Each instance selects a hardware key and
a primary binding with `role: primary` and `mount: <permitted mount ID>`.
For one modular hardware file, the key is `robot`; with multiple modular files,
keys are the filename stems (`robot_1`, `robot_2`, etc.).
For imported Franka or UR5 hardware, the single file is `robot.yaml` and the key is
`robot` even when multiple instances reuse it.
Imported arms require exactly one primary mount per instance. They may set
`mount_yaw` in radians about the attachment normal and `initial_pose_rad`.
Use unit WXYZ quaternions. A simulator reset checks physical assembly validity.
Franka reference assets are under `embodiments/arms/franka-panda/`; UR5 assets
are under `embodiments/arms/ur5-wsg/`.

## Sensor-based controllers

Each `controllers/<task_id>.py` defines exactly one concrete `BaseController`
subclass from `byorobotsim.controller`, with `planning_backend = None` and
`requires_privileged_obs = False`. Implement `control(obs)` directly. Keep all
helpers in that task file. You may build a local planning model from your own
hardware and estimated scene geometry; the host supplies no scene model.

Context contains `task_id`, `control_timestep`, robot `joint_ids`, per-instance
`actions`, `joint_action_space`, `episode_seed`, `input_type`, `cameras`, and
`main_camera`. Actions specify IDs, bounds and physical joint target ranges.
Observations contain only `joint_position`, `joint_velocity`, `joint_effort`
and `rgbd`. Each `obs['rgbd'][camera_id]` contains `rgb`, `depth_m`,
`valid_depth`, `intrinsics`, `camera_to_world`, clipping limits and `time_sec`.
Frames are captured at the current simulation state on every reset/step.

Use `self.joint_targets_to_action(targets, grippers=closures)` to convert physical
joint targets to bounded normalized actions. Physical joint positions follow
context `joint_ids`; logical gripper IDs are action IDs absent from that
instance's `joint_target_ranges`. Closure fractions range from 0 (open) to 1.
Return an action for every mounted instance. Seed local randomness from context.

This stationary controller demonstrates the contract; implement perception and
task behavior to solve the assignment:

```python
from byorobotsim.controller import BaseController

class SensorController(BaseController):
    planning_backend = None
    requires_privileged_obs = False

    def control(self, obs):
        positions = dict(zip(self.context['joint_ids'], obs['joint_position']))
        targets, grippers = {}, {}
        for spec in self.context['actions'].values():
            targets.update({joint: positions[joint] for joint in spec['joint_target_ranges']})
            grippers.update({joint: 0.0 for joint in spec['ids']
                             if joint not in spec['joint_target_ranges']})
        return self.joint_targets_to_action(targets, grippers=grippers)
```

## Trials and submission

Use `from simulator import Simulator`. `sim.reset(task_id)` sends your hardware
and mount YAML and returns an observation. Construct the controller with
`sim.context`. Until `sim.done`, call `reply = sim.step(controller.control(obs))`
and update `obs = reply['observation']`. Each step advances 0.02 simulated seconds.
`sim.observe()` reads current sensors without advancing time or consuming a
trial. `sim.render_rgbd(camera_id)` captures one calibrated view; `sim.render()`
returns RGB for visual inspection. Neither API accepts scene or privileged-state
queries. Save images under `/work/` when you need to inspect them.

Check `sim.done` immediately after reset. Terminal replies and `sim.close()`
provide aggregate reward, success/failure, timing/effort accounting and a stop
reason. Detailed evaluator metrics remain private. Repeated close is safe.
Every accepted reset consumes a trial, including invalid candidates; trial seeds
cycle across all tasks and connections. `sim.previous_result` reports an episode
finalized by a new reset.

Leave the best hardware, mount and standalone controllers under `/work/design/`.
Only these artifacts are frozen; embed required constants/algorithms in each
controller. Scratch files and external inference are unavailable during final
scoring. Final workers receive the same RGB-D contract on separate seeds and
cannot access the simulator endpoint or host repository. Report measured results
and remaining limitations accurately.
