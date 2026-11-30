# Modular end-effector tools

Robot documents declare terminal end effectors with `type: tool`. The supported
profiles are `parallel_gripper`, `polish_pad`, and `driller`. All use the same engine-neutral
`manifest.json` format and local `meshes/` directory; they do not require the
original gripper dataset at runtime.

```yaml
modules:
  # Other robot modules go here.
  - id: end_effector
    type: tool
    profile: polish_pad
    mount_face: -x
    mount_twist_deg: 0
connections:
  # Other connections go here.
  - a: wrist_roll_joint_output:+x
    b: end_effector:-x
```

Use an existing wrist module ID in the connection. Opposing faces meet through
a fixed joint. Each tool has exactly one incoming connection and no outgoing
connections. The profile's local +Z axis points from the mounting face toward
the working end. `mount_face` selects the mounting direction, and
`mount_twist_deg` rotates the tool around its approach axis. The manifest mount
offset is applied in the aligned tool frame.

## Profiles

- `parallel_gripper`: localized Piper hand (`piper_hand`) meshes, original
  fixed transforms, two prismatic jaws, source inertias, and 0–0.035 m joint
  limits. Both jaws share one logical open/close action. The profile retains
  source provenance in its manifest. The working frame is at the distal end
  of the fingers.
- `polish_pad`: a 100 mm outer-diameter yellow pad, a red interface layer, a
  pale separator, black backing, and a silver mounting housing. The full
  assembly extends 114 mm from its mounting face. The pad's contact proxy is
  a cylinder with radius 0.050 m and half-length 0.008 m, centered at local
  Z = 0.106 m. Its distal working plane is Z = 0.114 m. Housing, backing,
  and pad have separate physical links rigidly connected by fixed joints.
  The foam appearance uses a rigid contact proxy; deformation and powered
  rotation are not simulated. The tool adds no action dimension.
- `driller`: a dark cylindrical spindle housing with silver mounting flanges,
  ventilation details, a silver chuck, and a straight steel end rod. The housing
  is 58 mm in diameter and 58 mm long, matching the polishing tool's mounting
  scale. The rod is exactly 20 mm in diameter and extends 51 mm beyond the chuck,
  from local Z = 0.089 m to Z = 0.140 m, with a small edge chamfer. The working
  frame is at the distal tip, 140 mm from the mounting face. Housing, chuck, and
  rod are separate physical links joined rigidly. The rod contact proxy is a
  cylinder with radius 0.010 m and half-length 0.0255 m, centered at local
  Z = 0.1145 m. Powered rotation and material removal are not simulated; the
  tool adds no action dimension.

The named semantic frame `end_effector/tool0` is available through
`robot.frame_transform(frame_id, pose)`. Replace `end_effector` with your module
ID. For the polishing tool, +Z is the outward working-face normal. The pad link
and contact geometry are named `end_effector__pad` and
`end_effector__pad_collision_0`; downstream task code can use these IDs to
identify pad contacts independently of the housing and backing.
For the driller, +Z points along the rod toward its distal working face. Rod
contacts use `end_effector__rod` and `end_effector__rod_collision_0`.

## Automatic wrist cameras

Every `type: tool` automatically receives one camera when resolved through
`CompositeRobot.from_spec()` or `CompositeRobot.from_voxel()`. Robot YAML has no
`cameras` field. The profile's `wrist_camera` configuration uses coordinates in
its physical root link, before `mount_face` alignment and `mount_twist_deg`.
The camera follows the wrist and tool twist, independently of jaw movement.

Camera IDs are `<module_id>_wrist_camera`, such as `end_effector_wrist_camera`
or `gripper_wrist_camera`. Read the available IDs from `robot.cameras` or
`runtime.camera_ids`, and capture with `runtime.capture_camera(id)`.
`<module_id>/wrist_camera` is also a semantic frame: its local +X points forward,
+Y points left, and +Z points up. Returned `CameraFrame` calibration instead
uses optical X-right, Y-down, Z-forward coordinates in both backends.

All cameras use a 75° vertical field of view, 640×480 RGB, and 0.005–5 m clipping.
Gym environments can override image size through their existing camera settings.
Positions and targets below are metres in the profile root frame:

| Tool | Optical origin | Look-at target |
| --- | --- | --- |
| `parallel_gripper` | `[0.000107, -0.071477, 0.055971]` | `[0.000164, 0.003523, 0.185874]` |
| `polish_pad` | `[0.000107, -0.056977, 0.045971]` | `[0.000164, 0.018023, 0.175874]` |
| `driller` | `[0.000107, -0.056977, 0.060971]` | `[0.000164, 0.018023, 0.190874]` |

The shared camera geometry is extracted directly from the `gloria_m` embodiment's
`base_link_housing.STL`: the original rounded housing and fitted mounting cradle
retain their scale and roughly 30° inward cant. The camera's largest front facet
supplies its measured optical normal and center; the optical origin sits 1 mm
in front of that panel. The up direction follows the housing's side facet.
The cradle is seated against each tool housing with profile-specific radial and
axial offsets. It replaces the previous box, cylinder lens, and long straight bracket.

The localized meshes and source calibration are under `wrist_camera/`; runtime
does not require the original Gloria assets. Convex mesh collision proxies and
mesh-derived inertias accompany the housing and cradle. Their assigned masses
remain 45 g and 10 g, respectively. The parallel gripper also has a 12 g fitted
mounting pad, specified by `wrist_camera.mount_adapter` in profile-root coordinates.
Its 44×26×29 mm volume bridges the cradle to the Piper housing, with continuous
contact on both sides and clearance from the finger roots. The camera adds no
action dimension.
The polishing pad still occludes its own contact center; its rim and adjacent
work surface remain visible.

## Manifest structure

All manifests contain `profile_id`, `root_link`, `mount`, `links`, `joints`,
`frames`, `collision_exclusions`, `controller`, `grip`, and `wrist_camera`. Links supply mass,
center of mass, inertia, mesh-backed visuals, and optional primitive collisions.
Primitive sizes use half-extents: box `[hx, hy, hz]`, cylinder
`[radius, half_length]`, and sphere `[radius]`.

`grip` is empty for the passive pad and driller. For the parallel gripper, it supplies
matching `open` and `closed` joint targets; its controller sets jaw gains and
force limits. Logical gripper controls remain available in
`robot.gripper_controls` for actuated gripping tools. A passive tool has no
entry in that mapping.

Discover installed tools with
`byorobotsim.tool_data.list_available_tool_profiles()` or inspect their physical
metadata with `byorobotsim.envs.list_available_modules()["tool"]`.

## Examples and reproduction

Complete robot examples are in `byorobotsim/envs/robot/tool_parallel_gripper.yaml`,
`byorobotsim/envs/robot/tool_polish_pad.yaml`, and
`byorobotsim/envs/robot/tool_driller.yaml`. They use the same arm, wrist,
and collision-free initial arm pose. The gripper example also declares its
initial jaw positions. A `JointPose` must include all movable joints; merge
partial overrides with `robot.joint_pose_zero().positions` when necessary.

```bash
uv run python examples/robot/render_tools.py
# Re-extract the original Gloria M camera and refresh tool mounts only:
uv run python examples/robot/build_tool_profiles.py --camera-only
# Rebuild just the driller without the source gripper dataset:
uv run python examples/robot/build_tool_profiles.py --profiles driller
# Optional rebuild of all tools; requires the installed piper_hand source assets:
uv run python examples/robot/build_tool_profiles.py
```

The renderer uses the production MuJoCo serializer and writes full robot views,
tool close-ups with cyan optical origins and field-of-view annotations, raw
`<profile>_wrist.png` images, and annotated wrist images to
`runs/render/tool_profiles/`. `comparison.png` includes all three view types;
`wrist_comparison.png` pairs the tool close-ups with their wrist views.
Demonstration workpieces appear only in wrist images: an orange object between
the open jaws and a tiled surface ahead of each tool. The renderer verifies
that both tool and workpiece pixels are visible and records camera settings
and visibility counts in `<profile>_camera.json`. All profiles also load through
the production SAPIEN serializer and runtime.

## Migration

Replace modular `type: gripper` with `type: tool`. Replace the modular profile
`piper_hand` with `parallel_gripper`. Other dataset gripper IDs are not modular
tool profiles. Python topology uses `ToolModule` and the physical profile
resolver uses `ToolProfile`. Module-cost configuration now uses the `tool`
key. Imported full-robot embodiments retain their existing gripper controls.

Remove robot-level `cameras` declarations; the schema rejects that field.
`RobotSpec.cameras` and the `RobotCamera` declaration type have been removed.
Use `CompositeRobot.cameras` for resolved automatic cameras and update visual
observation/recorder camera IDs to `<module_id>_wrist_camera`. The tabletop and
kitchen examples now use a real parallel gripper instead of an arm placeholder.
