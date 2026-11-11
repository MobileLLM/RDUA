# Adaptive Franka base placement

[中文说明](adaptive_franka-zh.md)

Select `--robot-kind adaptive-franka` to deploy the installed Franka Panda directly
or let the design agent build a freeform rigid support from existing arm blocks
when moving the base improves reachability or clearance. The support is optional
and changes Franka's base placement during design. It has no controlled joints;
the standard Franka and the required replacement tool perform the task.

```bash
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL_ID --robot-kind adaptive-franka
```

The launcher exports and invokes
[`deploy-adaptive-franka`](../../codesign/coding/.skills/deploy-adaptive-franka/SKILL.md).
All tasks share `robot.yaml`, `mount.yaml`, and one to eight identical mounted
assemblies. Each task has its own `controllers/<task_id>.py`.

## Embodiment and mounts

Imported schema 7.0 accepts an optional `base_structure` section. See the complete
[robot example](examples/adaptive_franka_robot.yaml) and
[mount example](examples/adaptive_franka_mount.yaml). The examples check loading
and control integration; they are not task-solving designs.

For direct placement, omit `base_structure` entirely and use `robot_frame: base`
in the primary mount, as in the existing [Franka robot](examples/franka_robot.yaml)
and [direct mount](examples/franka_mount.yaml) examples. No placeholder support
is needed. Choose support shape and dimensions freely within the following
module and topology constraints when a different base placement is useful.

| Field | Contract |
| --- | --- |
| `grid_unit` | Fixed `0.01` metre grid unit, matching modular schema 6.0 |
| `root_module` | Declared module anchoring the combined assembly |
| `modules` | Existing `arm` modules with positive integer `size_units` |
| `connections` | Existing `{a, b}` face connections forming a single tree |
| `robot_attachment.structure_face` | Unoccupied structure face receiving the imported arm |
| `robot_attachment.robot_frame` | Imported root mounting frame; the coding policy requires `base` |
| `robot_attachment.mount_yaw` | Optional radians about the structure face's outward normal |

Connections use opposing signed faces. IDs must be unique, all blocks must be
connected, and each face may be used once. The attachment seats contact origins
together with opposing normals; it offers no translation override. Blocks use
the existing ArmBot visual meshes, collision envelopes, mass, and physical pitch
(currently 84 mm per nominal 10 cm topology cube). Multi-cube face ports retain
their existing first-cube tangential anchors. Plan with actual compiled geometry.

When a support is present, the combined root is its root block. Unoccupied faces on that block
become mount frames named `base_structure/<root_module>:<face>`. Use one of
these with `robot_frame` in mount schema 1.0. Connected faces and the face holding
Franka are unavailable for workspace mounting. The imported `base` frame remains
on Franka's original root link and cannot anchor the combined assembly.

Workspace-mount `mount_yaw` rotates the entire assembly about the authored
surface normal, including wall and ceiling supports. Attachment `mount_yaw`
rotates Franka relative to its support. Instance `initial_pose_rad` continues to
set reset positions. Fixed support bodies are named `base_structure__<module>`;
surviving Franka/tool joint IDs and controller behavior stay the same. Portable
planning geometry includes the support and its collisions.

## Host restrictions and evaluation

The run configuration selects a policy before candidate submission. YAML and
skill instructions cannot switch it. The same `HardwarePolicy.write_candidate`
validates simulator trials and final submission freezing.

| Policy | Support rules |
| --- | --- |
| `modular` | Schema 6.0 with the existing modular robot rules |
| `franka` | Schema 7.0; rejects `base_structure` whenever present |
| `adaptive-franka` | Schema 7.0; allows direct mounting or a valid arm-only `base_structure` |

Both Franka policies require exactly `source: {embodiment: franka-panda}`, one
replacement of `panda_hand_joint` using the suite's required tool, one
`robot.yaml`, and one to eight instances sharing hardware key `robot`. Every
instance requires exactly one primary workspace mount: through `base` without
a support, or through an unused root-block face with a support. A support is
limited to 256 modules and 100 size units per
axis, matching modular experiment limits. Null or empty structures are invalid.

Support links are fixed together with their physical inertias. The simulator
validates references, topology, and mount frames when loading. Check task
reachability, collisions, tool orientations, clearances, and actual rollouts;
schema validity alone does not establish a feasible design or structural strength.

Mobile-Franka `module_cost` prices only support modules, following the existing
per-module convention. It excludes Franka and the imported replacement tool.
Costs sum across mounted instances and are zero when no support is used.
Fixed-Franka results continue to omit module
cost. Controller execution, trial budgets, final seeds, and videos follow the
existing [simulator](simulator.md) and [evaluation](README.md) workflows.
