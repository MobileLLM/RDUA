---
name: deploy-franka
description: Deploy Franka Panda instances, tools, mounts, and task controllers through the coding sandbox simulator.
---

# Franka deployment in the coding sandbox

## Inputs and deliverables

Read `/work/AGENTS.md` for the suite, tasks, layout/style, required `eef_tool`,
and budgets. Inspect these inputs under `/opt/codesign/`:

- `inputs/`: all selected task and workspace YAML.
- `tool_profiles/`: the required tool profile.
- `sdk/byorobotsim/schemas/`: robot and mount schemas.
- `embodiments/arms/franka-panda/`: installed reference assets.

Under `/work/design/`, deliver shared `robot.yaml` and `mount.yaml`, plus one
`controllers/<task_id>.py` per task. Share the same 1–8 Franka instances, tool,
mounts, and reset poses across tasks.

## Feasibility and early exit

Before detailed controller work, assess the required contacts, tool orientations,
clearances, and motion paths against all legal mounts. Include base yaw, joint
limits, and the required tool. Use geometry bounds first; reserve targeted
IK/clearance checks for uncertain cases.

Assess each task separately, including whether up to eight instances and valid
handoffs could solve it. Extra arms cannot reach a target outside every mount's
workspace or bridge a transfer without a reachable handoff.

Keep developing and validating the solvable subset while any task is feasible
or still uncertain, within the trial/time budget. Infeasibility of some tasks,
or failure to find one configuration solving the entire suite, is insufficient
reason to exit early.

Exit early only when every selected task has a hard blocker or strong evidence
of infeasibility across allowed configurations, including multiple arms. Record
evidence for each task. One failed IK/planning attempt is inconclusive;
distinguish demonstrated impossibility from likely infeasibility. Once all tasks
meet this condition, stop without exhaustive sweeps or equivalent trials.

On early exit:

- Leave complete, schema-valid `robot.yaml`, `mount.yaml`, and every task
  controller. Choose the best available placement and use valid hold controllers
  for blocked tasks.
- Validate YAML and, if a runnable placement exists, perform one quick reset
  check. Skip long rollouts and further optimization; report unverified behavior.
- Close any active trial and finish normally. Report the blocker, affected tasks,
  evidence, and submitted best attempt. The host still freezes and scores it.

## Hardware

Use schema 7.0 and the installed `franka-panda` source. Preserve arm links,
joints, geometry, inertias, gains, and limits; arbitrary URDFs are rejected.
The `franka` policy rejects `base_structure` whenever present. Rigid support
extensions require the separate `adaptive-franka` policy and deployment skill.
Replace only `panda_hand_joint` with one tool using the required `eef_tool`:

```yaml
schema_version: '7.0'
id: franka_candidate
source: {embodiment: franka-panda}
end_effectors:
  - id: end_effector
    profile: parallel_gripper  # Use the suite's required eef_tool.
    replace_joint: panda_hand_joint
    mount_pose:
      position_m: [0.0, 0.0, 0.0]
      quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
frame_aliases: {tool: end_effector/tool0}
```

`mount_pose` is relative to the retained flange, `panda_link8`; the removed
joint's transform is not inherited. Use metres and a unit WXYZ quaternion.
Preserve tool geometry and physics; do not add fictitious reach extensions.

## Mounts and reset poses

Use mount schema 1.0 with 1–8 entries under `robots`:

- Each instance has a distinct ID and `robot: robot`, reusing `robot.yaml`.
- Exactly one primary mount with `robot_frame: base`, selecting a named workspace
  mount. Its frame supplies the base pose, including wall/ceiling orientation.
- Optional `mount_yaw`: radians about the mount's outward normal, default zero;
  unavailable to modular robots.
- Optional `initial_pose_rad`: an instance-specific reset pose shared by all tasks.

Validate with `byorobotsim.sim.core.document_validation.load_validated_document`
using `robot.embodiment.schema.yaml` or `robot.mount.schema.yaml`. Omit
host-relative `$schema` fields.

## Task controllers

Each task file contains one concrete `MotionController` subclass:

- Set `TASK_ID`, `planning_backend = "mujoco"`, and call
  `super().__init__(context, MujocoPlanner(context))`.
- Implement lazy `program()` with inherited motion commands; inherit `control(obs)`.
  Keep helpers in that file and do not import other task controllers.
- Call `planner.configure(arm_joint_ids, tool_body_id)` before control. Read IDs
  from context; select the tool body from `context['planning']['zero_link_positions']`.
  A typical compiled ID is `end_effector__tool0`, distinct from YAML alias
  `end_effector/tool0`. The planner adds `robot/` internally.
- Read changing scene state from observations; bind moving scene joints as needed.
  Seed explicit random generators with the episode seed.

Actions must include every instance ID and only surviving arm/tool controls.
Tools can add controls beyond the seven arm joints; additional instances use
scoped joint/body IDs. Read both from context.

`MujocoPlanner` uses portable host geometry. Task implementations, evaluators,
and live environments remain on the host.

## Simulation trials

1. Import `Simulator` from `simulator`. Call `obs = sim.reset(task_id)` and
   construct the controller from `sim.context`. Reset sends hardware/mount YAML;
   controller Python stays in the sandbox.
2. Until `sim.done`, call `reply = sim.step(controller.control(obs))` and set
   `obs = reply['observation']`. Each step advances 0.02 simulated seconds.
   Check `sim.done` immediately after reset too.
3. Inspect `sim.last_result` for cumulative reward, success/failure, evaluator
   metrics, and stop reason. `sim.render()` returns authored-camera RGB;
   `sim.close()` returns the cached terminal result or partial results on early close.

Accepted resets consume trials, including invalid candidates. Seeds cycle across
tasks and connections. Respect trial/time budgets.

## Final submission

Check reachability, collisions, joint/effort limits, and contacts for feasible
or uncertain tasks. Follow the early-exit procedure only if all tasks meet its
infeasibility condition.
Keep scratch files under `/work/` and the best candidate in `/work/design/`.
Controllers must run from context and observations without scratch dependencies.

The host handles final freezing, scoring, videos, and results. Distinguish trial
results from final evaluation. Omit module cost and report missing results;
never invent measurements, success, or videos.
