# Workspace: door

Three layouts and one style implementing the supplied wall/door/robot-desk sketch,
a pair of outward-push doors, and a table-free horizontal-pull variation.
The reference images describe geometry only; their annotation colors are not
scene materials. Dimensions below are implementation choices in metres.

All explicit YAML pose orientations use inline `quaternion_wxyz: [w, x, y, z]`.
The walls use `[0.7071067811865476, 0.7071067811865475, 0, 0]`, a 90-degree
rotation around X. Omitted pose orientation means identity `[1, 0, 0, 0]`.

## General description

An 8.40 m wide, 2.60 m high, 0.18 m thick freestanding wall has a centered
doorway. A blue-gray door has a simple silver rectangular pull, matching the
handle reference. Two small, floor-supported desks stand in front of the wall,
one on each side of the opening, for mounting robots in layouts 01–02.
Layout03 has no desks and provides only two wall mounts. No robot is included.

The door is an appearance-critical articulated mesh asset: a beveled leaf,
inset face, three hinge knuckles, a three-sided rectangular pull on both faces,
mounting pads and screws, and a three-sided frame. The pull has actual finger
clearance. It is a fixed pull, without a latch or separate handle joint.
Each desk is a rounded warm-white cabinet pedestal with a plain flat front,
a satin stone-gray worktop, and a recessed graphite plinth. The pedestal has
no front panel, handle, or storage joint.

## Layouts

### layout01

- Floor: 8.40 × 6.80 m, doubling the previous width and depth, with the slab
  top at Z=0 and center at `(0, −0.55, −0.05)`; wall centered at Y=0.
- Tiles: 0.50 × 0.50 m squares alternate between light gray and slightly darker
  gray in both directions, with no grout lines. The floor is one box with a
  checkerboard PNG, with no per-tile geometry or `floor_sections` entries.
  Each texture period contains two tiles per axis; `repeat: [8.4, 6.8]` covers
  the 8.40 × 6.80 m floor with 0.50 m squares and trimmed boundary tiles.
  Repeats count across the box's local +Z face consistently in MuJoCo, SAPIEN,
  and the editor. For another floor size, use `[width / (2 * tile_size),
  depth / (2 * tile_size)]` to preserve the desired square size.
- Wall opening: 1.04 m wide, 2.18 m high; wall segments do not fill the opening.
- Door leaf: 0.90 × 0.045 × 2.10 m; bottom clearance 0.012 m.
- Hinge: on the left when viewed from Y<0; vertical axis `(0, 0, -1)`.
  `door_hinge` ranges from 0 to π/2 radians, opening toward the viewer/negative Y
  as indicated by the orange arrow. The default pose is fully closed.
- Pull: right side of the closed leaf, center Z=1.05 m; 0.28 m high,
  0.020 m square grip with 0.055 m clear space behind it.
- Desks: centers `(−0.80, −0.45, 0)` and `(0.80, −0.45, 0)`, moved 0.14 m
  inward and 0.10 m toward the wall. Each cabinet has a 0.52 × 0.56 × 0.75 m
  envelope: width and depth are reduced by 20%, while the top remains at Z=0.75 m.
  A 35 mm worktop overhangs the 0.48 × 0.52 m rounded cabinet body, supported
  by a recessed 65 mm plinth. The inner tabletop edges are 0.02 m outside the
  doorway sides, and both pedestals remain outside the door sweep.
- Mounts: `m1` and `m2` are atomic base contact
  frames at world positions `(−0.64, −0.45, 0.75)` and `(0.64, −0.45, 0.75)`.
  On desk link `base`, the left mount uses local `position_m: [0.16, 0, 0.75]`
  and the right uses `position_m: [-0.16, 0, 0.75]`, placing each 0.10 m from
  its door-facing tabletop edge. Both use `quaternion_wxyz: [1, 0, 0, 0]`.
  Local +Z points upward; X/Y align with
  world X/Y. A mount has no area, footprint constraint, or placement offset.
- Wall mounts: `m3` is at world `(−1.00, −0.09, 1.05)`,
  level with the handle center; `m4` is at
  `(−0.70, −0.09, 1.25)`, 0.20 m higher and 0.30 m closer to the doorway.
  Both are attached directly to `wall_left` on its front surface. Their wall-local
  positions are `[1.36, -0.25, 0.09]` and `[1.66, -0.05, 0.09]`, respectively,
  with local `quaternion_wxyz: [1, 0, 0, 0]`. They inherit the wall rotation:
  mount +Z points outward along world −Y, +Y points upward, and +X points right.
- Viewer: mount frames use red X, green Y, and blue Z arrows, labeled by ID.
- Camera: `main` frames the door and both desks closely, with the wall and floor
  filling the view. The renderer also saves an open-door preview.

### layout02

- Two leaves match layout01's 0.90 × 0.045 × 2.10 m door, including the blue-gray
  inset panels, vertical silver pulls, 16 kg mass per leaf, and 0.012 m floor clearance.
  They meet at a 0.012 m center seam with no fixed center mullion, matching
  `references/double_door.png`. Pulls are near the center seam on both faces.
- Outer hinges are at `(−0.906, 0.03, 0)` and `(0.906, 0.03, 0)`.
  The left `door_hinge` axis is `(0, 0, 1)`; the right `door_hinge_right` axis
  is `(0, 0, -1)`. Each independently ranges from 0 to π/2 radians.
  From inside, on the robot side at Y<0, both leaves push away toward positive Y.
  Both are closed by default. The hinge placement clears the outer jambs throughout travel.
- Shared frame/opening: 1.952 m wide and 2.18 m high, retaining layout01's jamb
  thickness and leaf clearances. The total wall width remains 8.40 m; side segments
  are 3.224 m wide, centered at X=±2.588 m. The header spans the opening.
- Desks: centers `(−1.256, −0.45, 0)` and `(1.256, −0.45, 0)`, retaining their
  size and 0.02 m clearance from the opening. Mounts `m1`/`m2` move with them
  to world `(−1.096, −0.45, 0.75)` and `(1.096, −0.45, 0.75)`.
- Wall mounts: `m3`/`m4` move with the opening edge, to world
  `(−1.456, −0.09, 1.05)` and `(−1.156, −0.09, 1.25)`. Their heights and
  orientations match layout01. All four mounts remain available.
- Camera: `main` is at `(1.8, −4.4, 1.9)` looking at `(0, −0.12, 0.82)`
  to contain both leaves and desks. The renderer's open view opens both leaves.

### layout03

- Matches layout01's door dimensions, frame, wall, floor, hinge, and cameras.
- Removes both desks (`desk_left`/`desk_right`). Four wall mounts remain:
  `m3` and `m4` keep layout01's left-side poses, while `m1` and `m2` mirror
  them across the door centerline on `wall_right`. Their world positions are
  `(1.00, -0.09, 1.05)` and `(0.70, -0.09, 1.25)`, respectively, with the
  same inherited outward-facing wall frame.
- Both silver pulls run horizontally across the leaf at Z=1.05 m. Each grip is
  0.74 m wide with its original 0.020 m square section and 0.055 m finger clearance.
  Mounting-post centers are 0.72 m apart and 0.09 m from each leaf edge.
  Pads and screws follow the new orientation. The pull remains fixed.
- `references/horizontal_handle.png` supplies handle orientation and proportions
  only; the blue-gray leaf, inset, silver finish, and other style01 materials persist.

## Styles

### style01

Warm white plaster wall, polished gray checkerboard floor with subtle contrast, slate-blue door with a lighter
inset, silver frame and pulls, and rounded warm-white robot cabinets with
plain flat fronts and stone-gray worktops. Moderate neutral ambient light
(`0.25` per channel) and two soft point lights provide gentle surface shading
while preserving wall and floor detail, without cast shadows or jagged shadow edges.
Semantic keys: `floor`, `wall`, `door`, `door_double`, `door_horizontal`, `desk`.
The door keys select geometry variants with the same materials; all three layouts
are compatible with style01.

The floor keeps its 0.50 m checker texture and uses `material` settings
`reflectance: 0.3`, `roughness: 0.18`, and `specular: 0.5` for a polished finish.
MuJoCo renders planar reflections and maps roughness to `shininess = 1 - roughness`.
SAPIEN applies roughness and specular settings; object reflections depend on its renderer.

## Assets and references

- `assets/001`: newly authored door and frame, paired mesh-backed MJCF/URDF;
  source `examples/workspace/build_01_door.py`.
- `assets/002`: rounded robot cabinet pedestal reused twice, paired MJCF/URDF;
  source `examples/workspace/build_01_door.py`.
- `assets/003`: two original-size mirrored push-door leaves in a shared frame,
  derived from `assets/001` and used by layout02.
- `assets/004`: original-size door with horizontal pulls, derived from `assets/001`
  and used by layout03. Both variants include paired MJCF/URDF, visual meshes,
  matching collision geometry, and metadata; source `examples/workspace/build_01_door.py`.
- `textures/texture.png`: seamless 256 × 256 RGB checkerboard in light and
  slightly darker gray, regenerated by `examples/workspace/build_01_door.py`.
- `references/handle.png`: supplied handle shape reference.
- `references/layout.png`: supplied arrangement and hinge-direction sketch for layout01.
- `references/double_door.png`: supplied two-leaf arrangement reference for layout02.
- `references/horizontal_handle.png`: supplied horizontal-handle reference for layout03.

Assets and all their dependencies are local to this package. Collision boxes
preserve the pull opening; visual geometry uses beveled and swept meshes.
There is no lock, latch, door closer, or controller.

## Reproduce and preview

```bash
uv run python examples/workspace/build_01_door.py
uv run python examples/workspace/build_01_door.py --variations-only
uv run python examples/workspace/render_01_door.py
uv run python examples/workspace/render_01_door.py --validate
uv run python -m tools.catalogue.render_previews --workspace 01_door --force
```

The renderer discovers all compositions and uses the production workspace
loader and MuJoCo scene writers. Output defaults to `runs/render/01_door/`,
including every authored camera, an open-door view, and a labeled contact
sheet. `--output PATH` changes the output directory; `--limit N` limits previews.
`--validate` additionally checks schemas, local asset dependencies, matching
joint semantics, native MuJoCo/SAPIEN loading with graphics, and the complete
door sweep without adding a robot. Failures produce a nonzero exit status.
`--variations-only` regenerates assets 003/004, layouts 02–03, their compositions,
and style01's variant entries while preserving layout01 and the original assets.
It also removes retired layout04 documents and catalogue previews.
The catalogue command refreshes all three workspace previews and both door tasks
across all compatible layouts, including their authored initial hinge states.

## Mounting a robot

`examples/workspace/door.mount.yaml` binds the existing
`byorobotsim/envs/robot/door_robot.yaml` root face to the left desk mount `m1`.
Robot bindings select `mount`, replacing the old `region` and optional
`position_uv_m`. The selected face center meets the mount origin, and its outward
normal opposes mount +Z. Edit the workspace frame to change the baseline placement.
The binding selects the authored workspace mount frame directly:

```yaml
mount: m1
```

For layout03, select any of the four wall mounts; `m1`/`m2` are on the right
and `m3`/`m4` are on the left.
Saved robot designs that use removed desk mounts need remounting before reuse.

The RGB frame defines the complete mounting orientation: red X and green Y
specify heading along the support, and blue Z points outward. Build the robot
relative to its selected mounting face; the binding adds no orientation offset.
Named embodiment `robot_frame` bindings and secondary articulated-link mounts
use the same point frames.

```bash
uv run python examples/viewer/view_scene.py --workspace 01_door --layout layout01 --style style01
```

The `open_door` and `close_door` tasks in `byorobotsim/envs/task/suite01-easy-1/`
use the same `door_hinge` joint and support all three layouts. In layout02,
this selects the left leaf; the independently articulated right leaf retains its
closed default. Task evaluation and reset continue to target the left leaf.
