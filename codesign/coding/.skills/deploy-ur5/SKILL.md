---
name: deploy-ur5
description: Deploy the installed UR5 with WSG gripper instances, mounts, and task controllers through the coding sandbox simulator.
---

# UR5 deployment in the coding sandbox

## Inputs and deliverables

Read `/work/AGENTS.md` for the suite, selected tasks, layout/style, required
`eef_tool`, and budgets. Inspect the selected task and workspace YAML under
`/opt/codesign/inputs/`, the required profile under
`/opt/codesign/tool_profiles/`, and the robot/mount schemas under
`/opt/codesign/sdk/byorobotsim/schemas/`. The installed reference files are
under `/opt/codesign/embodiments/arms/ur5-wsg/`.

Deliver `/work/design/robot.yaml`, `/work/design/mount.yaml`, and one standalone
`controllers/<task_id>.py` per task. All tasks share one to eight identical UR5
instances, one tool profile, mounts, and reset poses.

## Hardware

Use imported robot schema 7.0 with exactly `source: {embodiment: ur5-wsg}`.
Preserve the UR5 links, six revolute joints, geometry, inertias, gains, and
limits. Replace only the fixed `ee_fixed_joint` and its WSG subtree with one
tool using the suite's required `eef_tool`. Do not alter `urdf_path`, add a
custom URDF, change arm hardware, or retain the source WSG gripper alongside
the replacement tool.

```yaml
schema_version: '7.0'
id: ur5_candidate
source: {embodiment: ur5-wsg}
end_effectors:
  - id: end_effector
    profile: parallel_gripper  # Use the suite's required eef_tool.
    replace_joint: ee_fixed_joint
    mount_pose:
      position_m: [0.0, 0.0823, 0.0]
      quaternion_wxyz: [0.70710678, -0.70710678, 0.0, 0.0]
frame_aliases: {tool: end_effector/tool0}
```

`mount_pose` is relative to the retained UR5 flange, `wrist_3_link`; the removed
fixed joint transform is not inherited. The example restores the installed
model's nominal wrist offset and aligns the replacement tool frame. Use metres
and a unit WXYZ quaternion. Preserve the tool profile's geometry and physics.
Do not invent reach extensions or edit the installed model. The UR5 arm has six joints:
`shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_joint`, `wrist_1_joint`,
`wrist_2_joint`, and `wrist_3_joint`. Read compiled context for exact scoped IDs
and controls rather than assuming names for tool joints.

## Mounts and reset poses

Use mount schema 1.0 with one to eight entries under `robots`. Every instance
uses hardware key `robot`, has a distinct instance ID, and exactly one primary
mount with `robot_frame: base` selecting a workspace mount. Set optional
`mount_yaw` in radians about the mount's outward normal. An instance-specific
`initial_pose_rad` is shared across tasks and must use valid UR5 joint names and
positions within limits.

```yaml
schema_version: '1.0'
robots:
  ur5:
    robot: robot
    mounts:
      primary:
        role: primary
        robot_frame: base
        mount: m1  # Select a mount present in the workspace.
        mount_yaw: 0.0
```

The workspace mount supplies the base pose, including wall or ceiling
orientation. Validate the hardware and mount documents with
`byorobotsim.sim.core.document_validation.load_validated_document` using
`robot.embodiment.schema.yaml` and `robot.mount.schema.yaml`; omit host-relative
`$schema` fields. A simulator reset also checks physical assembly loading.

## Task controllers and trials

Each task file defines one concrete `MotionController` subclass. Set `TASK_ID`,
`planning_backend = "mujoco"`, and call
`super().__init__(context, MujocoPlanner(context))`. Implement lazy `program()`
with inherited motion commands and inherit `control(obs)`. Keep helpers in the
task file, read changing scene state from observations, and seed explicit random
generators with the episode seed.

Before control, call `planner.configure(arm_joint_ids, tool_body_id)`. Read joint
and body IDs from context; select the tool body from
`context['planning']['zero_link_positions']`. The planner adds `robot/`
internally. Use only the six surviving UR5 arm joints plus controls present in
context. Actions must include every mounted instance. Account for multiple
instances' scoped IDs, joint limits, effort limits, collisions, and the tool's
actual geometry.

Use `from simulator import Simulator`. Call `obs = sim.reset(task_id)` and
construct the controller from `sim.context`. Until `sim.done`, call
`reply = sim.step(controller.control(obs))` and set `obs = reply['observation']`.
Each step advances 0.02 simulated seconds. Check `sim.done` immediately after
reset too. `sim.render()` returns authored-camera RGB and `sim.close()` returns
the cached terminal result or partial results on early close. Inspect
`sim.last_result` for cumulative reward, success/failure, evaluator metrics,
and stop reason. Accepted resets consume trials, including invalid candidates;
seeds cycle across tasks. Respect trial and time budgets.

## Feasibility and final submission

Assess each task's reachable contacts, required tool orientations, mount
clearances, motion paths, collision risk, and valid UR5 configurations. Multiple
arms may help with reachable handoffs, but cannot reach targets outside all
allowed mount workspaces. Keep developing the feasible or uncertain subset.
Exit early only when every task has a hard blocker or strong evidence of
infeasibility across allowed mounts and up to eight instances; one failed IK or
planning attempt is inconclusive.

On early exit, leave schema-valid `robot.yaml`, `mount.yaml`, and a controller
for every task. Use valid hold controllers for blocked tasks, perform one quick
reset check if a runnable placement exists, and report the evidence and
unverified behavior. The host freezes the files and performs final scoring,
videos, and reporting. Distinguish trial results from final evaluation, report
missing results, and do not report module cost. Keep scratch files under
`/work/`; final controllers must run from context and observations without
scratch dependencies.
