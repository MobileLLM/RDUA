# Workspace: wall_drilling

## General description

`04_wall_drilling` contains three fixed drilling layouts and one shared satin-metal
style. All layouts have nine permanently numbered 22 mm bores, 50 mm deep rear
guide sleeves and backing surfaces, and a fully enclosed rounded platform
measuring 1.300 × 0.500 × 0.500 m. Hole numbers run left to right, top to bottom
on the unfolded panel. Region rows count from bottom to top.

The regular horizontal and vertical hole spacing is 0.300 m, matching the
original reference. The 20 mm bundled driller has 1 mm radial clearance and
51 mm exposed rod length, leaving its chuck outside at full insertion. All
fixtures are fixed. Dimensions are metres and quaternions use WXYZ order.

## Layouts

### layout01

- The regular panel measures 1.140 × 0.018 × 1.020 m. Its root is
  `[0.0, 0.050, 0.820]`; the front face is at Y = 0.041 m.
- Hole columns are X = −0.300, 0.000, +0.300 m. Row heights are
  Z = 1.000, 1.300, 1.600 m. The panel bottom is Z = 0.820 m.
- The platform root is `[0.0, -0.225, 0.0]`. Mounts `m1`, `m2`, `m3`
  are at local X = −0.450, 0.000, +0.450 m, Y = −0.055 m, Z = 0.500 m.
  They point upward, are attached to the platform, and use no added plates.
- The centered main camera frames the full panel closely above the platform top,
  with the lower cabinet cropped as in the close reference view.

### layout02

- A perpendicular left wall joins the rear wall. Two adjoining 18 mm panel
  plates form an L around the inside corner. Their fronts meet at
  X = −0.150 m, Y = 0.041 m; both are 1.020 m high with bottom Z = 0.820 m.
- Holes 1, 4, 7 are on `drilling_panel_left`, with mouths at X = −0.150 m,
  Y = −0.109 m and drilling axes along −X. Holes 2, 3, 5, 6, 8, 9 stay on
  `drilling_panel`, at X = 0.000 or 0.300 m, Y = 0.041 m, drilling along +Y.
- The fold lies midway between the first and second columns. The horizontal
  center spacing along the unfolded L is 0.300 m, as is the vertical spacing.
  The rear plate is 0.738 m wide, including its 18 mm corner thickness;
  the left plate is 0.420 m wide. Their edges meet without overlapping holes.
- The platform root is `[0.650, -0.475, 0.0]`, providing clearance from both
  panels. Mounts and the work region retain their platform-local coordinates.
- Both faces have guide sleeves, wall-contacting standoffs, and their own
  backing surfaces, `drill_backstop` and `drill_backstop_left`. The oblique
  main camera shows both faces and the platform.

- This is the former layout04, now named layout02. Its panel geometry,
  platform, mounts, and cameras retain their original values.

### layout03

- The former irregular layout02 becomes layout03. Its 1.140 × 0.018 × 1.020 m
  panel, platform, and mounts retain layout01's placement.
- Each hole receives independent X/Z noise uniformly drawn within ±0.050 m
  of the original 0.300 m grid. Seed 702 makes the authored positions repeatable;
  resets do not resample them. Apertures, sleeves, labels, backing contacts, and
  goal regions share these noisy centers. Numbering and task IDs remain stable.
- A vertical service pipe has a 0.100 m outer diameter and a 0.086 m inner
  diameter. Its center is X = −0.160 m, Y = −0.055 m, between the left and
  middle columns, and it extends from Z = 0.860 to 1.800 m. Two collars and
  mounting pads attach it to the panel.
- A 1.060 × 0.200 × 0.024 m metal shelf lies between the bottom and middle
  rows, centered at Z = 1.180 m. It spans X = −0.530 to +0.530 m and projects
  from the panel front at Y = 0.041 m to Y = −0.159 m. Two brackets support it.
- A circular 0.116 m opening in the shelf aligns with the pipe, leaving
  0.008 m radial clearance. Both visual and collision geometry preserve this
  opening. The pipe's inaccessible interior is solid in collision.
- The fixed `wall_services` asset is parented to `drilling_panel/base`. The pipe,
  shelf, collars, and brackets have physical contacts. All nine bore mouths
  remain exposed; this layout constrains the arm's approach around the fixtures.
- The former lowered-bottom layout03 and the layout04 documents are removed.

All layouts provide `main` and `panel_side` cameras at 1400 × 1600 resolution.
The main view uses a 0.78 rad vertical field of view. Layout01 retains its
centered view at `[0.0, -2.20, 1.70]`, looking at `[0.0, -0.02, 1.05]`.
Layout02 retains the corner's oblique views. Layout03 uses a main view at
`[0.55, -2.20, 1.70]`, looking at `[0.0, -0.02, 1.05]`, and a side view at
`[1.05, -1.75, 1.65]`, looking at `[0.0, -0.02, 1.33]`. These views show the
pipe, shelf opening, panel edges, and all nine numbered holes.

## Style, assets, and provenance

`style01` supplies warm-gray walls, graphite skirting, satin aluminum panels,
a silver rounded cabinet with a recessed plinth, and reflective checker tiles.
Neutral ambient light and six weak front lights soften the shadows; their
positions remain inside the corner room. All three layout/style pairs are valid.

| Asset | Geometry |
| --- | --- |
| `001` | Original-width low cabinet, derived from workspace 03's rounded counter |
| `002` | Regular 1.140 × 1.020 m nine-hole panel |
| `003` | Same-size nine-hole panel with fixed irregular hole positions |
| `004` | 100 mm service pipe, perforated shelf, collars, and brackets |
| `005` | Six-hole rear panel for the L corner |
| `006` | Three-hole left panel for the L corner |

Each asset includes local OBJ/MTL resources, `asset.json`, MuJoCo MJCF, and URDF.
The original `references/wall_drilling.png` supplies the 300 mm grid and 500 mm
platform depth. Building reuses the rounded mesh helper from workspace 03;
loading the finished assets does not depend on that workspace. Collision bores
use circumscribed 32-sided sectors, preserving 22 mm clear diameter, while
visual apertures use 64 sides. Envelope inertias approximate fixed architecture.

## Reproduction and validation

```bash
uv run python examples/workspace/build_04_wall_drilling.py
uv run python examples/workspace/render_04_wall_drilling.py --validate --show-mounts
uv run python -m tools.catalogue.render_previews --workspace 04_wall_drilling --force
uv run python examples/viewer/view_scene.py --workspace 04_wall_drilling --layout layout03 --style style01
```

The renderer discovers all compositions and authored cameras and writes a labeled
contact sheet and optional `validation.json` under `runs/render/04_wall_drilling/`.
Validation checks schemas, local paired resources, native MuJoCo and SAPIEN
loads with graphics, region alignment and normals, platform support, bore
traversal, solid-panel blocking, and the pipe/shelf collision opening. The task
validator additionally checks mounted-arm insertion reachability for each layout.
Catalogue rendering refreshes all three workspace scenes and all 15 task scenes,
with two camera images per scene. Task evaluation resolves the panel and backing from the selected hole,
so the perpendicular left-wall tasks use the correct physical direction.
