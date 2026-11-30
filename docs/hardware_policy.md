# Hardware policy

[`--robot-kind`](codesign.md#complete-command-line-reference) selects the robot family and the hardware changes the agent may make. It does not select the scene inputs or controller API; those are separate [input](input_type.md) and [controller](controller_type.md) settings. The same [`HardwarePolicy`](../codesign/services/hardware.py) validates design trials and the final submission.

## Robot kinds at a glance

| `--robot-kind` | What the agent designs | Hardware files | Main requirements |
| --- | --- | --- | --- |
| `modular` (default) | Robot topology assembled from rigid arm blocks, powered joints, and tools. | `robot_1.yaml` through `robot_n.yaml`; 1–8 contiguous files, schema 6.0. | At most 256 modules per file; required tool profile; face-based assembly and mounting. |
| `franka` | Deployment of the installed seven-joint Franka Panda: tool attachment, base mount/yaw, reset pose, and number of instances. | One `robot.yaml`, schema 7.0, `source: {embodiment: franka-panda}`. | Preserve the arm; replace `panda_hand_joint` with the required tool. `base_structure` is rejected. |
| `adaptive-franka` | Franka deployment plus an optional rigid support that repositions its base. | One `robot.yaml`, schema 7.0, using `franka-panda`; optional `base_structure`. | Same Franka/tool requirements; support uses rigid `arm` modules only. |
| `ur5` | Deployment of the installed six-joint UR5: tool attachment, base mount/yaw, reset pose, and number of instances. | One `robot.yaml`, schema 7.0, `source: {embodiment: ur5-wsg}`. | Preserve the arm; replace `ee_fixed_joint` and its WSG subtree with the required tool. Requires installed UR5 assets. |

Every kind also submits `mount.yaml` with schema 1.0 and one standalone `controllers/<task_id>.py` for each task. Hardware, mounts, tool choice, and reset poses are shared across the entire suite. All policies allow 1–8 mounted instances; instance count is distinct from hardware-file count.

## Shared requirements

The suite's `suite.json` fixes `eef_tool`. Every submitted tool must use that profile, including tools on additional robots. The agent cannot select a different profile through a CLI option. Preserve the installed tool geometry and physics.

Mounts select named attachment points from the chosen workspace. The workspace mount supplies position and orientation, including wall or ceiling mounting. Each mounted instance has a unique ID; actions must address all instance IDs. Read action/joint metadata from controller context rather than assuming a single robot's IDs.

Robot and mount YAML documents are limited to 256,000 bytes each. Validation uses the exported `robot.embodiment.schema.yaml` and `robot.mount.schema.yaml` under `/opt/codesign/sdk/byorobotsim/schemas/`. Schema validity alone does not establish feasible assembly, reach, or clearance: test a candidate with a [simulator reset](simulator.md#run-a-trial).

## Modular robots

The agent chooses the assembly graph and module parameters in schema 6.0. Use `arm` blocks, `joint` modules with installed profiles, and `tool` modules with the suite's required profile. Each document has at most 256 modules; arm `size_units` are positive integers no larger than 100 per axis. Connect opposing signed faces and use the tool's declared mounting face.

Submit contiguous filenames starting at `robot_1.yaml`. With multiple files, mount hardware keys must match all filename stems (`robot_1`, `robot_2`, etc.). With one file, either `robot_1` or the shorthand `robot` is accepted. Several instances can reference the same hardware definition.

Modular mount bindings use `robot_face`, such as `base:-z`, to connect a module face to a workspace mount. `mount_yaw` is rejected for modular mounts; the assembly follows the selected mount's orientation.

Start with the [modular robot](examples/robot_1.yaml) and [mount](examples/mount.yaml) examples. See the [modular deployment instructions](../codesign/.skills/deploy-modular/SKILL.md) for assembly and trial guidance.

## Fixed Franka and UR5

These policies import an installed arm rather than authoring a new articulated robot. Submit exactly one hardware file named `robot.yaml`. Preserve arm links, joints, meshes, inertias, gains, and limits; custom URDF sources are not accepted. Install assets under the embodiment root described in the [setup guide](../README.md#setup):

| Kind | Asset directory | Required reference files | Tool replacement joint |
| --- | --- | --- | --- |
| Franka (including adaptive) | `arms/franka-panda/` | `config.yml`, `panda.urdf`, `panda.srdf` | `panda_hand_joint` |
| UR5 | `arms/ur5-wsg/` | `config.yml`, `ur5_wsg_gripper.urdf`, `ur5.srdf` | `ee_fixed_joint` |

Declare exactly one replacement in `end_effectors`. Its `mount_pose` uses metres and a unit `quaternion_wxyz`, relative to the retained flange; it does not inherit the removed joint's transform. Use the installed tool and the deployment instructions to choose the attachment transform.

Each instance uses `robot: robot` and exactly one primary mount binding through `robot_frame: base`. Optional `mount_yaw` rotates the base about the workspace mount's outward normal in radians. Optional `initial_pose_rad` sets an instance-specific reset pose shared across tasks. Different instances can reuse the hardware file while choosing different mounts, yaws, and poses.

See the [Franka robot](examples/franka_robot.yaml), [direct mount](examples/franka_mount.yaml), and [two-instance mount](examples/two_frankas_mount.yaml) examples. The [Franka](../codesign/.skills/deploy-franka/SKILL.md) and [UR5](../codesign/.skills/deploy-ur5/SKILL.md) deployment instructions include tool transforms and controller setup.

## Adaptive Franka supports

`adaptive-franka` permits the same direct mount as `franka`, or a `base_structure` made of rigid arm blocks. It changes base placement while preserving Franka's articulated hardware. The support adds collision geometry and mass, but no controlled joints.

A support contains at most 256 uniquely named `arm` modules connected in a single tree. Attach Franka's `base` to an unused support face through `robot_attachment`. Mount the assembly to the workspace through an unused root face named `base_structure/<root_module>:<face>` instead of `base`. The attachment can rotate Franka relative to the support, while the workspace binding's `mount_yaw` rotates the whole assembly.

Use the [supported robot](examples/adaptive_franka_robot.yaml) and [support mount](examples/adaptive_franka_mount.yaml) examples, and read [adaptive base placement](adaptive_franka.md) for face occupancy, dimensions, attachment fields, and compiled collision geometry.

## Hardware cost and final submission

Modular scoring reports module cost. Adaptive Franka counts support modules across mounted instances and reports zero for a direct mount. Fixed Franka and UR5 omit module cost. These are host measurements, not agent-authored scores.

Before the session ends, leave the best complete candidate in `/work/design/`. Final freezing rejects missing or incorrectly named files, symlinks, and special files. The host applies the hardware policy again, then resolves the assembly and workspace mounts in fresh scoring environments. See [final scoring](final-scoring.md) for file limits and failure reporting.
