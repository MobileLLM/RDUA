# Workspace: bar_counter

`05_bar_counter` is a bare white counter based on the supplied photograph,
with three layouts and one shared style (`style01`). The image is a visual
reference for the counter construction and palette; the dimensions below
follow the written request. No robot, chairs, people, tabletop objects,
decorations, or image annotations are included.

## General description and design assumptions

The main counter is **1.00 m deep** and **3.00 m wide** except for the
**2.40 m wide** main run in `layout02`. The **0.80 m clear opening** runs
from the floor to the bottom of the mounting band. The front band is
**0.15 m tall**, from Z = 0.80 to 0.95 m, and 0.06 m thick. A 0.04 m thick
countertop sits above it, with its top at Z = **0.99 m**. Width, panel
thicknesses are implementation assumptions;
the 0.80 m clearance, 0.15 m band height, and approximately 1 m depth come
from the request.

Two 0.08 m thick end panels support the main worktop and band. The main chair
bay is **2.84 m wide × 1.00 m deep × 0.80 m high** in the full-width layouts,
and 2.24 m wide in `layout02`. It contains no
middle leg, low crossbar, plinth, shelf, or loose objects. The band is an ordinary
load-bearing apron connecting the end panels; no separate robot plate or
pedestal is added. All furniture parts are fixed and have no articulation.

This counter consists only of architectural rectangular slabs, so exact native
box visuals and collisions are appropriate in both engines. It needs no
normalized object assets or substituted furniture meshes. `assets/provenance.json`
records this choice. The wood floor texture is original procedural material,
not a reference photograph or an external asset.

## Layouts

### layout01

All three layouts retain the origin on the floor at the centre of the
original straight counter footprint. X runs
along its width, +Y points toward the rear, and +Z is up. Positions and full
dimensions are in metres; quaternions use WXYZ order.

| Fixture | Centre `[x, y, z]` | Full size `[x, y, z]` |
| --- | --- | --- |
| `countertop` | `[0, 0, 0.97]` | `[3.00, 1.00, 0.04]` |
| `left_end_panel` | `[-1.46, 0, 0.475]` | `[0.08, 1.00, 0.95]` |
| `right_end_panel` | `[1.46, 0, 0.475]` | `[0.08, 1.00, 0.95]` |
| `mounting_band` | `[0, -0.47, 0.875]` | `[2.84, 0.06, 0.15]` |

The 6.00 × 3.37 m floor has its top at Z = 0. Three 3.00 m high, 0.12 m thick
walls enclose the left, right, and rear sides; the front and ceiling remain
open. The side walls' inner faces are at X = ±2.88 m, leaving 1.38 m beside
each counter end. The rear wall's inner face is at Y = 0.50 m, flush with
the worktop's rear edge and closing the rear of the chair bay.
The `under_counter_floor` region marks the shared bay. Three named floor
regions, `black_chair_goal`, `navy_chair_goal`, and `maroon_chair_goal`, center
the task circles at X = −0.86, 0, and 0.86 m, respectively, at Y = −0.10 m.
`front_chair_start` marks a 2.00 × 0.46 m sampling area centered at
`[0, -0.95, 0]`. Three additional `<color>_chair_start` regions mark the
matching task's start lanes. The workspace itself spawns no objects.

In all three layouts, three atomic mounts attach to the worktop underside at
Z = 0.95 m. In the alcove (`layout01`) they lie 0.25 m in from the rear edge,
on the side away from the chairs. Their world positions are:

| Mount | Position `[x, y, z]` |
| --- | --- |
| `m1` | `[-0.15, 0.25, 0.95]` |
| `m2` | `[0, 0.25, 0.95]` |
| `m3` | `[0.15, 0.25, 0.95]` |

`m2` is centered across the counter width; adjacent mounts are 0.15 m apart.
All three reference `countertop` with local Z = -0.02 m and WXYZ orientation
`[0, 1, 0, 0]`. Local +Z points downward, local +X points toward world +X, and
local +Y points toward the front. These frames define robot attachment directly,
without separate mounting-surface regions. The front band's lower edge still
borders the 0.80 m open bay. The countertop is assumed to support underside
fasteners; final robot designs, bolt patterns, loads, and reach remain unspecified.

The sole authored camera, `main`, is at `[-0.55, -3.65, 1.28]`, looking
toward `[0, -0.15, 0.50]`, with a 0.65 rad vertical field of view and
1600 × 1000 output. It shows the entire counter, mounting band, and clear bay.
Mount/region overlays are excluded from normal camera images.

The wall alcove brings the rear wall's inner face to Y = 0.50 m, flush with
the back of the straight counter. The floor and side walls stop at Y = 0.62 m,
leaving the front edge at Y = −2.75 m and the 6.00 × 3.37 m room open at the front.
The wall closes the rear of the chair bay, 0.25 m behind the mount centers.
The worktop, apron, end panels, and chair regions keep their baseline geometry.
The slightly raised front camera shows the wall behind the opening.

### layout02

The L-shaped peninsula shortens the main run to **2.40 m** (X = −1.50 to
0.90 m) and carries the black and navy goals there. The **0.74 × 1.15 m** right
return spans X = 0.16–0.90 m and Y = −1.65 to −0.50 m. The maroon goal moves
under the return to `[0.49, -1.10, 0]`, with access from the inside of the L.
The right end panel supports the return along its outer edge. Aprons along
the inside edge and tip retain the 0.80 m clearance below them.

Mounts `m1`, `m2`, and `m3` run from rear to front at X = 0.52 m and
Y = −0.10, −0.30, and −0.55 m, respectively. The first two attach to the main
worktop at the elbow; the third attaches just across the seam on the return.
The front-left camera shows both chair bays.

### layout03

The T-shaped bar extends a **0.86 m wide** center stem **1.00 m** forward to
Y = −1.50 m. The 0.04 m slab is flush with the main worktop, and the 0.15 m high
apron follows the stem's edges without adding a support at floor level. The
navy goal moves forward to `[0, -1.10, 0]`; the black and maroon goals stay
on the crossbar.

Mounts `m1`, `m2`, and `m3` run from rear to front along the crossbar
centerline at X = 0 and Y = 0.27, −0.06, and −0.39 m, respectively. The frontmost
mount sits just before the stem. The front camera shows the T and all
three chair goals in the task views.

## Styles

### style01

The `countertop` key uses warm white satin material; `counter_structure` uses
slightly darker white lacquer for the end panels and integral apron. `floor`
uses a locally generated warm brown wood-plank texture with subdued grain
and staggered seams. `wall` uses matte warm ivory plaster. Brighter neutral
ambient fill, six widely distributed weak key lights, and a shadow-free fill
reduce shadow contrast and soften the transitions in every camera and viewer.
Style changes no dimensions.
All three layouts use this style.

## Reference and reproduction

`references/bar_counter.png` preserves the user-supplied visual reference.
Only the bare counter and floor treatment inform this scene; image labels
are not workspace instructions.

```bash
uv run python examples/workspace/build_05_bar_counter.py
uv run python examples/workspace/render_05_bar_counter.py --validate
uv run python -m tools.catalogue.render_previews --workspace 05_bar_counter --force
uv run python examples/viewer/view_scene.py --workspace 05_bar_counter --layout layout01 --style style01
```

The renderer discovers all compositions and cameras and writes their images,
a labelled contact sheet, and an optional `validation.json` report under
`runs/render/05_bar_counter/`. It accepts `--output` and `--limit`.
Validation checks document schemas, composition coverage, stated dimensions,
clearance, mount position/normal, native MuJoCo compilation, and a native SAPIEN
scene with graphics, all without a robot. Catalogue images are retained at
`preview/L<layout_number>_S01_<camera_id>.png`.
