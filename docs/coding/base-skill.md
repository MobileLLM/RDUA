---
name: deploy-base
description: Design and test shared robot hardware with a base-only controller SDK.
---

# Base-controller design assignment

Read `/work/AGENTS.md` for the selected suite, layout/style, hardware policy,
required tool and budgets. Submit shared hardware and mount YAML plus one
standalone `/work/design/controllers/<task_id>.py` for every task.

{{HARDWARE_RULES}}

## Controller contract

The SDK exports only `BaseController` from `byorobotsim.controller`. Each task
file must define exactly one concrete class directly inheriting BaseController,
set `TASK_ID`, leave `planning_backend = None`, and implement `control(obs)`.
Call `super().__init__(context)` to retain a copy of episode metadata.
Keep all helpers in that task file. Implement task sequencing, kinematics,
collision avoidance, trajectory generation, interpolation, feedback, and gripper
timing yourself. You may use installed numerical libraries and raw MuJoCo
primitives to implement your own algorithms. No benchmark motion controller,
planner, command classes or ready-made manipulation APIs are supplied.

Context provides `task_id`, `control_timestep`, `joint_ids`, `joint_action_space`,
per-robot `actions`, `episode_seed`, `cameras` and `main_camera`.
Each action specification contains `ids`, `low`, `high`, `dtype`, and physical
`joint_target_ranges`. Implement one action per observation at 0.02-second
intervals; Python code runs locally rather than calling an LLM every tick.
Return a mapping containing every robot ID with one bounded finite vector in
the declared action-ID order. Account for scoped IDs with multiple instances.

`self.joint_targets_to_action(targets, grippers=closures)` only encodes physical
joint targets (radians/metres) into normalized absolute-joint actions and clips
physical targets to the declared limits. It supplies no trajectory or feedback
logic. Logical gripper action IDs are absent from `joint_target_ranges` and
use closure fractions from 0 (open) to 1 (closed). Provide all physical targets
and all gripper closures when using this conversion.

With `input_type=ground_truth`, the selected task/workspace DSL, scene assets,
privileged observations and portable `context['planning']` geometry remain
available. The geometry is data for your own algorithms; no planner is supplied.
Changing state must come from observations, never live environment handles.
With `input_type=rgbd`, read `inputs/manifest.json` and its calibrated captures.
There is no planning context or scene DSL; observations contain only joint
position/velocity/effort and `rgbd[camera_id]` frames with RGB, metric axial depth,
valid-depth mask, intrinsics and optical-to-world calibration. Set
`requires_privileged_obs = False`. Estimate scene geometry yourself and use your
own hardware assets for local kinematics. Seed randomness from the episode seed.

## Trials and final submission

Use `from simulator import Simulator`. `obs = sim.reset(task_id)` submits shared
hardware and mounts, then supplies `sim.context`. Construct your controller from
that context. Until `sim.done`, call `reply = sim.step(controller.control(obs))`
and update `obs = reply['observation']`. Check `sim.done` immediately after reset.
`sim.render(camera_id)` returns authored-camera RGB without advancing physics.
RGB-D mode additionally supports `observe()` and `render_rgbd(camera_id)`.
`sim.close()` finalizes an unfinished episode or returns its cached result.
Inspect measured reward, success/failure and stop reason; detailed evaluator
metrics are available only with ground-truth inputs. Every accepted reset,
including invalid candidates, consumes the shared trial budget.

Improve the feasible or uncertain tasks within the reset and wall budgets.
Recheck tasks after changing shared hardware. One failed IK or planning attempt
does not establish infeasibility. If all tasks have well-supported hard blockers,
leave complete valid hardware/mounts and a valid stationary controller for every
task, perform a quick reset check when feasible, and report the evidence.

The host freezes only hardware/mount YAML and each task's Python file, then runs
fresh offline workers on separate scoring seeds. Embed required constants and
algorithms in each task file; scratch dependencies and external inference are
unavailable during final scoring. Report measured results and limitations.
