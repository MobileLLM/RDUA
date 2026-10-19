# Embodiment and gripper integration

The controller uses joint/action metadata, physical link poses, and gripper
open/closed targets. Robot and gripper names are not eligibility lists. The
BYORobotSim adapter accepts imported embodiments as well as modular robots;
other simulators can supply `RobotDescription` or `MujocoRobot` to `prepare_robot`.

## Joint control and feedback

The adapter identifies logical gripper actions from `gripper_controls`, even
when a logical action ID equals a physical finger joint name. Arm action ranges
exclude these IDs. Every controlled finger is excluded from arm planning and
locked at its authored initial position in the exported planning model.

Observations include `manipulation_obs.gripper_state` with per-joint positions,
velocities, limits, joint types, and open/closed targets, plus `world_tool_poses`
keyed by gripper control ID. A single gripper also supplies `world_tool_pose`.
Tool links resolve from module tool/world links, semantic tool frames, or the
deepest common ancestor of controlled joint parents. Tool feedback refers to
the physical link origin; semantic frame offsets are not silently applied.

## Imported robot configuration

An imported embodiment YAML may add a `manipulation` mapping. For example:

```yaml
urdf_path: assets/my_arm.urdf
arm_joints_name:
    - [shoulder, elbow, wrist]
homestate:
    - [0, 0, 0]
move_group: [palm]
gripper_name:
    - base: finger_left
      mimic: [[finger_right, 1.0, 0.0]]
manipulation:
    gripper_id: my_custom_hand
    tool_link: palm
    tool_from_grasp:
        position: [0, 0, 0]
        quaternion_wxyz: [1, 0, 0, 0]
```

The transform above is illustrative: supply the actual calibrated transform
from the learned gripper's canonical grasp frame to the registered tool link.
Positions are metres and quaternions use WXYZ. Matching names do not establish
frame or geometry equivalence. The Piper example includes its own frame mapping.

Supported metadata fields are `gripper` (logical control ID), `gripper_id`
(learned asset name), `tool_link`, `tool_from_grasp`, `grasp_contact_center`,
`grasp_max_width`, and `grasp_collision_boxes`. The last three describe calibrated
contact/clearance geometry in the canonical grasp frame. Supply `grasp_max_width`
only for a parallel-jaw hand: it enables opposing-contact, box-grasp and jaw-swap
heuristics. Other hand types retain learned candidates without those heuristics.

For Python callers, pass the same mapping as `prepare_robot(manipulation=...)`
or `prepare_environment_robot(manipulation=...)`. This also supports modular
robots without extending their simulator-owned YAML schema. Portable
`RobotDescription` objects carry registration and controller metadata directly.

If no grasp calibration is supplied for an imported hand, preparation still
exports kinematics, but omits the grasp tool (`grasp_enabled: false`). No identity
grasp calibration or parallel-jaw dimensions are assumed. A robot with no gripper
can use an explicit `tool_link` or an authored `tool` frame for Cartesian motion.
For multiple grippers, select one via `manipulation.gripper` for the current
Cartesian planner; joint commands and per-gripper feedback cover all controls.

## Learned gripper assets and service capabilities

Gripper IDs are nonempty asset names containing letters, digits, `_`, `.`, and
`-`, starting with a letter, digit, or underscore. Paths are not IDs.
The GPU service discovers all installed `gripper_descriptions` entries with a
`config.json`, fingerprints their assets, and exposes them through `/v1/grippers`.
Install custom GraspGenX-compatible URDF/mesh/config assets in that package's
asset directory and restart the service to refresh its catalog. No controller
code or ID enum changes are needed.

Kinematics and trajectories use the registered robot's URDF and work independently
of learned gripper assets. A grasp request for an unavailable hand returns
`unsupported_capability`, rather than using another hand or failing internally.
Existing modular Gloria registration and canonical module configs retain their
calibration adapters.

This removes name restrictions, not physical/backend constraints. The current
automatic environment setup handles one mounted robot and one selected Cartesian
tool. The simulator still needs valid joint limits, geometry, and actuation;
the MuJoCo exporter requires a fixed base and supported joints. Arbitrary suction
or independently actuated dexterous-hand behaviors require the simulator adapter
to expose those controls; a URDF alone cannot define their actuation semantics.

## Validation

The integration checks exercise native Piper grip commands (both fingers move),
tool/finger feedback, arbitrary gripper IDs, and a real Robotiq three-finger
module. ARX-X5 and UR5-WSG also prepare through the same imported-embodiment path.
The installed learned-gripper catalog contains 27 entries.

On 2026-10-13, Piper registration and direct GPU IK succeeded with approximately
0.24 mm position error. The bottle-to-trash evaluation completed setup and
perception, then ended on HTTP 520 from the configured model endpoint; it did
not complete the task. This is separate from the deterministic control and
kinematics checks.
