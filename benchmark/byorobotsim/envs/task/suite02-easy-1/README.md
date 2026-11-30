# Assembly-line box transfers

Five robot-independent tasks use the existing `02_assembly_line` workspace
(`workspace_type: assembly_line`). Each task has a Python implementation and a
matching YAML manifest. All tasks share the portable asset in `assets/001/`.

| Task ID | Start surface | Destination surface |
| --- | --- | --- |
| `move_box_left_to_machine` | Left conveyor | Machine platform |
| `move_box_right_to_machine` | Right conveyor | Machine platform |
| `move_box_machine_to_right` | Machine platform | Right conveyor |
| `move_box_machine_to_left` | Machine platform | Left conveyor |
| `move_box_left_to_right` | Left conveyor | Right conveyor |

## Workpiece and exact reset poses

The workpiece is a solid 0.06 × 0.06 × 0.06 m satin aluminum cube with 0.002 m
rounded edges and corners. Its mass is approximately 0.58153 kg, computed from
the rounded mesh volume and aluminum density of 2700 kg/m³. The asset root is
at the bottom face center; its center of mass is 0.03 m above that root. Separate
convex collision meshes approximate the rounded visual mesh. Both engine models
describe the same free rigid `base` link, mass, inertia, and dimensions. MuJoCo
uses a metallic material on the OBJ visual; SAPIEN uses the equivalent embedded
glTF metallic material, with metallic factor 1 and roughness 0.28.

Reset uses identity orientation, `quaternion_wxyz: [1, 0, 0, 0]`, with the cube's
faces parallel to the workspace axes. Positions and orientations are fixed;
there is no spawn randomization. Standard scenario seating starts the cube
0.001 m above its support, after which physics settles it onto the surface.

| Source | Root position at reset, world metres | Cube center at reset, world metres |
| --- | --- | --- |
| Left conveyor | `[-0.75, -0.70, 0.851]` | `[-0.75, -0.70, 0.881]` |
| Right conveyor | `[0.75, -0.70, 0.851]` | `[0.75, -0.70, 0.881]` |
| Machine platform | `[0.00, 0.75, 0.851]` | `[0.00, 0.75, 0.881]` |

Conveyor resets are centered across the belt. The belt's machine-side end is
world Y = −0.57 m; the nearest cube face is Y = −0.67 m, exactly 0.10 m inward.
This distance is measured from the belt end, as selected, rather than the longer
end guards. The machine reset is at the center of the existing 1.12 × 0.48 m
platform. The existing spindle and workspace geometry retain their authored
poses; the platform center is forward of the spindle axis.

## Success evaluation

The evaluator transforms the complete rounded visual mesh into the live target
surface frame. Success requires the entire XY footprint to fit within the
declared target region and the lowest vertex to be within 0.005 m of its support
plane. A 0.000001 m numerical allowance handles footprint boundaries consistently
across engines. This rejects overhangs, a cube hovering above the destination,
and a cube below the surface.

The destination is `machine_platform`, `left_conveyor_work`, or
`right_conveyor_work`, selected by the YAML `region_bindings`. There is no final
orientation, speed, dwell, gripper-release, or trajectory requirement. A valid
final placement awards one sparse reward of 1 and terminates the episode. Reset
restores the exact authored pose and clears the reward. Non-finite poses fail.
Optional privileged observations expose `box_frame` and `target_surface_frame`,
each a `(7,)` float32 world pose in `[x, y, z, qw, qx, qy, qz]` order;
info includes footprint margin and support-height error.

## Usage and previews

Use the unnumbered import name. The matching class names follow the example
below, such as `MoveBoxMachineToRightTask`.

```python
from byorobotsim.envs.task.assembly_line import MoveBoxLeftToMachineTask

env = MoveBoxLeftToMachineTask(
    robot_path="byorobotsim/envs/robot/door_robot.yaml",
    mount_path="examples/task/assembly_line.mount.yaml",
    engine="mujoco",  # Or "sapien".
)
observation, info = env.reset(seed=0)
env.close()
```

The existing arm above illustrates environment construction. Supply your robot
and matching mount document for manipulation; no transfer controller is included.
The example mount binds `base_yaw_joint:-z` to workspace mount `m1`.

Run from the repository root:

```bash
uv run python examples/task/build_02_assembly_line.py
uv run python examples/task/render_02_assembly_line.py
uv run python examples/viewer/view_scene.py --suite suite02-easy-1 --task move_box_left_to_machine
```

The renderer validates and composes all five manifests, saving an overview and
a cube close-up for each task, a contact sheet, and exact scene poses under
`runs/render/tasks/02_assembly_line/`. Green overlays mark destination surfaces;
RGB arrows mark robot mount frames. `--task` selects one task and `--output`
changes the output directory. These overlays are preview annotations.
