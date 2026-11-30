# Workspace: laboratory

## General description

One laboratory counter beneath a suspended, illuminated ceiling, following
`references/laboratory.png`. The user's written requirements control the scene:
create the ceiling, counter, incubator, and empty sample rack; omit the storage
box and sample tubes; use a counter approximately 1.50 m wide, a reflective black
worktop, and the tile floor from the other workspaces. Ignore the image's 20 cm
annotation. The ceiling must extend at least 0.50 m beyond the counter front.

Dimensions below resolve unspecified sizes from the reference. Coordinates use
metres, Z up, X along the counter, and −Y toward the front. The floor beneath
the counter is the world origin. Quaternion order is WXYZ. No robot is included.

## Layouts

### layout01

- Counter: 1.50 × 0.70 m, top at Z = 0.90 m. A white cabinet with three fixed
  front panels stands on a recessed 0.07 m plinth. The black top is 0.03 m thick.
  Cabinet storage is not articulated or modeled internally.
- Ceiling: 1.80 × 1.30 × 0.065 m, centered at Y = −0.25 m. Its underside is
  Z = 1.70 m, leaving the reference's 0.80 m clearance above the counter.
  The ceiling front is Y = −0.90 m and counter front is Y = −0.35 m:
  **0.55 m front projection**. Two metal suspension posts attach to an upper
  structural ceiling. A narrow illuminated perimeter surrounds the underside.
- Incubator (appearance critical): approximately 0.52 × 0.532 × 0.55 m, on the
  left at `[-0.40, 0.04, 0.90]`. White bevelled housing, recessed stainless
  chamber, two flat stainless shelves, a framed glass door with an offset black handle,
  right-hand temperature display and controls, ventilation slots, and four feet.
  A left hinge opens outward from 0 to 2.10 rad. The chamber, glass, handle, and
  hinge motion agree between native models. Shelf surfaces and contacts are
  flat plates at local Z = 0.121 and 0.271 m; the third shelf is removed.
  Hinge covers are visual-only. Heating and biological
  processes are not simulated.
- Empty six-position sample rack (appearance critical): 0.28 × 0.085 × 0.075 m
  at `[0.46, -0.19, 0.90]`, with six real 0.030 m circular holes, an open space
  beneath its upper plate, two end supports, and a lower resting tray. Triangle
  meshes model the apertures; convex collision wedges preserve each opening.
  The rack is a fixed workspace fixture; no tubes or storage box are present.
- Metal tray: 0.15 m wide along X, 0.5315 m long along Y (matching the
  incubator depth), and 0.032 m high. It sits just right of the incubator and
  left of `m4`, with its bottom center at `[-0.04, -0.00075, 0.90]`.
  The stainless basin has rounded corners, tapered walls, a rolled rim, and an
  open interior. Separate convex wall contacts preserve the hollow basin;
  its 4 mm floor supports objects. It is a fixed fixture with an estimated
  mass of 0.55 kg. The sample rack moves 0.29 m toward the front, and all six
  slot regions move with it.
- Floor: 4.80 × 4.00 m, reusing the existing 0.50 m gray checker tiles. Neutral
  rear wall and base trim provide a laboratory backdrop.
- `m2`: directly on the existing ceiling underside at world
  `[-0.02, -0.60, 1.70]`, quaternion `[0, 1, 0, 0]`, pointing downward. A clear
  0.35 × 0.35 m mounting footprint lies in front of the instruments. Robot load
  capacity and reach require a specific robot and are not certified here.
- Additional mounts follow the annotated reference: `m1` and
  `m3` at world `[-0.35, -0.60, 1.70]` and `[0.32, -0.60, 1.70]`,
  both pointing downward; `m4` at `[0.12, -0.10, 0.90]`, pointing upward.
- `counter_work`: general front-right worktop patch, 0.72 × 0.24 m, centered at
  `[0.33, -0.19, 0.90]`. Two incubator shelf surfaces, six rack-hole support surfaces, and one tray
  interior surface allow both `object_spawn` and `object_goal`. Rack regions
  `rack_slot_01`–`rack_slot_06` count left to right in increasing X and follow
  the rack base link; their local height is 0.008 m, on the lower support tray.
  `tray_interior` follows the metal tray base at local Z = 0.004 m, with a
  0.118 × 0.495 m safe footprint. The workspace itself spawns no labware.
- Main camera: `instruments`, a centered front instrument view, at
  `[0.00, -2.10, 1.55]`, looking at `[0.00, 0.00, 1.22]`, with a 0.64 rad
  vertical field of view and 1600 × 1000 resolution. It is the main camera;
  workspace previews keep the door closed. Transfer tasks start it at 90 degrees.
- `sample_rack_side`: an oblique view from the sample-rack side at
  `[1.40, -1.15, 1.50]`, looking at `[0.00, -0.02, 1.15]`, with a 0.64 rad
  vertical field of view and 1600 × 1000 resolution. It shows the rack holes,
  tray interior, and incubator door together, including the open task states.
  All three layouts provide this camera; layout02 moves it back to `[1.75, -1.45, 1.60]` for the longer counter, and
  layout03 moves it to the left sample-rack side at `[-1.40, -1.15, 1.50]`.

### layout02

Derived independently from `layout01`. The counter grows from 1.50 to
**1.96 m** along X. The incubator moves to `[-0.63, 0.04, 0.90]` and the rack
to `[0.69, -0.19, 0.90]`, doubling their edge-to-edge gap from **0.46 to
0.92 m**. The incubator retains its 0.09 m clearance from the left table edge;
the rack retains its 0.15 m clearance from the right edge. Cabinet, plinth,
front panels, suspended ceiling, and perimeter lights extend with the counter;
the tray and robot mounts retain their central positions. The camera moves
back to frame the longer table.

### layout03

Derived independently from `layout01`. Fixture and mount X positions reflect
across X = 0: incubator at `[0.40, 0.04, 0.90]`, rack at
`[-0.46, -0.19, 0.90]`, and tray at `[0.04, -0.00075, 0.90]`. Equipment
meshes retain their handedness. The rack additionally rotates +90° about Z,
with WXYZ quaternion `[0.7071067811865476, 0, 0, 0.7071067811865476]`, so
slots 01–06 run **front to back** in increasing world Y. Entity-relative
regions follow the moved equipment and rotated rack. Its 0.28 m length fits
within the table depth with 0.02 m front clearance.

## Styles

### style01

White cabinet and incubator, stainless chamber and suspension hardware, dark
glass door, blue temperature display, ivory rack, pale gray ceiling and walls.
The black worktop uses planar reflectance 0.32, roughness 0.06, and specular 0.85.
MuJoCo supports planar reflections; SAPIEN reflection appearance depends on its
renderer. The checker floor matches `03_counter_wiping`: reflectance 0.30,
roughness 0.18, and specular 0.50. MuJoCo selects one planar reflection surface;
enabling floor reflections gives the floor priority over the countertop.
Neutral ambient illumination at 0.52, four weak shadow-casting light directions,
and two shadow-free fill lights reduce the sharp, high-contrast wall shadows.
Warm white ceiling perimeter illumination completes the scene.
Semantic keys: `floor`, `wall`, `trim`, `cabinet`,
`plinth`, `countertop`, `ceiling`, `metal`, `light`, `incubator`, `sample_rack`, `metal_tray`.
All layout/style combinations are compatible.

## Assets and reproduction

- `assets/001`: reference-based incubator, authored by
  `examples/workspace/build_07_laboratory.py` using bevelled and swept triangle
  meshes. Equivalent MJCF and URDF include the `door_hinge` joint.
- `assets/002`: reference-based empty six-hole rack, authored by the same script
  with perforated mesh geometry and convex contact segments.
- `assets/003`: stainless tray based on the user-provided tray photograph,
  generated by `build_tray()` in the same script. Paired MJCF/URDF share the
  rounded shell mesh and separate floor/wall contacts.
- `textures/floor_tiles.png`: copied from `03_counter_wiping`.

The normalized asset library contains no suitable existing models. Following the
environment editing scope, new portable assets are authored directly inside this
package. Each includes source identity, dimensions, identifying features,
approximations, and complete mesh provenance in `asset.json`. Runtime resources
remain local to the package.

```bash
uv run python examples/workspace/build_07_laboratory.py
uv run python examples/workspace/build_07_laboratory_layouts.py
uv run python examples/workspace/render_07_laboratory.py --validate
uv run python -m tools.catalogue.render_previews --workspace 07_laboratory
uv run python examples/viewer/view_scene.py --workspace 07_laboratory --layout layout01 --style style01
```

The renderer discovers compositions, renders their cameras, and writes a labeled
contact sheet under `runs/render/07_laboratory/`. `--output` overrides this path;
`--limit` limits the composition count. `--validate` checks document schemas,
composition coverage, localized resources, native MuJoCo and SAPIEN graphics
loading, joint parity and door motion, rack apertures, support contacts, and the
specified dimensions, clearance, and ceiling projection. Results are written to
`validation.json`; unavailable backends fail validation. No test modules are
added, following the repository's explicit instruction.

`build_07_laboratory_layouts.py` regenerates layouts 02–03 and their style01
compositions from the current `layouts/layout01.yaml`, without rebuilding
assets or changing the baseline. The catalogue preview command refreshes all
three layouts and all eight tasks, including their authored reset objects and
incubator door states.

## Reference

![Laboratory reference](references/laboratory.png)

The image supplies visual proportions and equipment details. Its labels are
reference content, not additional instructions; the written request supersedes
the pictured countertop finish, size, tubes, box, and 20 cm annotation.

## Laboratory tasks

Twelve tasks are organized into `suite07-easy-1` (2 door tasks),
`suite07-medium-2` (5 transfers), and `suite07-hard-3` (5 sequences).
Two shared labware assets remain in `../../task/suite07-easy-1/assets/`.
See the [task suite guide](../../task/README.md).
The sample tube has a flat weighted foot (24 mm body, 28 mm cap), matching the
30 mm rack holes. The beaker has a 72 mm rim and an 80 mm height.
