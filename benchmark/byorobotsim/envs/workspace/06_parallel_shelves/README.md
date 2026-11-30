# Workspace: parallel_shelves

Three layouts and one style reinterpret the supplied counter and parallel shelves
with warm oak, handleless oak cabinetry, and an ivory composite worktop. The package name is `06_parallel_shelves` and the stable workspace
type is `parallel_shelves`. All dimensions below
are in metres, Z is up, X is left/right, and positive Y points toward the rear
wall. The origin is the floor beneath the counter center; the front is −Y.

## Baseline geometry and shared construction

The dimensions in this section describe `layout01`. Layouts 02–03 each change
one dimension independently, as specified below; construction and materials are shared.

- The countertop is exactly **1.60 × 1.60 m**, with its upper surface at
  Z = 0.90 m. Its 35 mm ivory composite top sits on a fixed oak-veneered cabinet with three
  handleless door fronts with vertical grain, fine seams, and a recessed dark plinth.
- Two shelving runs occupy the left and right edges of the counter. Each run
  is **0.40 m deep × 1.60 m long**, with three 20 mm thick oak-veneered plywood decks and
  four 28 mm square charcoal powder-coated steel uprights. Their inner edges leave **0.80 m** of clear
  counter width. Shelf depth runs along X; their parallel lengths run along Y.
- Every opening has **0.30 m clear height**, measured from the supporting
  surface to the underside of the next deck. Deck upper surfaces are at
  Z = **1.22, 1.54, and 1.86 m**; surface-to-surface pitch is 0.32 m. The
  counter serves as the bottom support surface. Task numbering is **level 1 =
  counter at 0.90 m, level 2 = first board at 1.22 m, level 3 = second board
  at 1.54 m**. The 1.86 m deck is an overhead cap outside the task regions.
- The rear wall has matte sage-gray backsplash panels and a charcoal linear task-light
  housing with a warm-neutral recessed diffuser. The fixture's downward light
  is declared separately in the style. No loose props or robot are included.
- The 8.00 × 4.80 m floor uses the original reflective gray 0.50 m checker-tile texture from
  `03_counter_wiping`. The texture is copied locally, with reflectance
  0.30, roughness 0.18, and specular 0.50 for a polished finish.

Dimensions requested in text take precedence over the reference photograph's
perspective. Counter height, deck thickness, three elevated levels, cabinet
door count, and the room envelope are implementation choices inferred from
the reference and neighboring workspaces. Cabinet fronts are fixed; internal
storage and articulated doors are not modeled. Small bevels are visual details
and collision geometry uses equivalent boxes. Approximate mass and envelope
inertia are recorded in each asset's metadata.

## Layouts

### layout01

The counter is centered at `[0, 0, 0]`. The shelf roots are `[-0.60, 0, 0.90]`
and `[0.60, 0, 0.90]`, directly supported by the counter. The rear wall's front
face is Y = 0.83 m, behind the countertop's rear edge at Y = 0.80 m.
Matching side walls at X = ±3.94 m are 0.12 m thick, span Y = −3.20 to
1.60 m, and rise from the floor to Z = 3.60 m. They enclose both side cameras
and fill their backgrounds with the existing wall finish.

The three robot mounts `m1`, `m2`, and `m3` contact the countertop at
`[0, -0.48, 0.90]`, `[0, 0, 0.90]`, and `[0, 0.48, 0.90]`, respectively.
They follow the front-to-back centerline with uniform 0.48 m spacing; `m2` is
at the table center. All target `counter`, link `base`, with quaternion WXYZ
`[1, 0, 0, 0]` and +Z pointing upward. A 0.32 × 0.32 m footprint at each
mount clears the shelves. The central counter remains free of object regions.

Exactly six spawn/goal surfaces define the shelf task destinations:

| Regions | Support entity/link | World center Z (m) | Size (m) |
| --- | --- | --- | --- |
| `left_shelf_level01`, `right_shelf_level01` | `counter/base` | 0.90 | `[0.32, 1.48]` |
| `left_shelf_level02`, `right_shelf_level02` | Corresponding shelf `/base` | 1.22 | `[0.32, 1.48]` |
| `left_shelf_level03`, `right_shelf_level03` | Corresponding shelf `/base` | 1.54 | `[0.32, 1.48]` |

Their world centers have X = −0.60 m (left) or +0.60 m (right), Y = 0.
Level-1 frames attach to the counter so physical support checks use the actual
support entity. Regions are semantic surfaces and add no geometry. Seventeen tasks
use these regions in three suites: `suite06-medium-1` has five tasks confined to
left shelves; `suite06-medium-2` has five tasks confined to level 2; and
`suite06-hard-3` has seven tasks spanning the shelf regions. Shared can assets
remain in `../../task/suite06-medium-1/assets/`. Task-specific marks and physical
slot guides are absent from workspace-only scenes.

The centered front view is named `main`, positioned at `[0, -2.85, 1.80]`
and aimed at `[0, 0, 1.32]`, with a 0.61 rad vertical field of view and
1600 × 1200 output. Its close framing shows all shelf levels and the worktop
while cropping the lower cabinet. The `right` camera at `[2.60, 0, 1.38]`
looks straight along −X toward the right rack center at `[0.60, 0, 1.38]`.
The matching `left` camera at `[-2.60, 0, 1.38]` looks along +X toward
`[-0.60, 0, 1.38]`. Both side views are centered along the rack at Y = 0,
level at the midpoint of its height, and closely frame all three shelf levels.
They share a 0.58 rad vertical field of view and 1600 × 1000 output.
All three cameras are declared in the layout and rendered by the preview
entrypoint.

### layout02

Each shelf's left/right width is reduced by 40%, from 0.40 to **0.24 m**.
The counter loses the same 0.16 m twice, giving **1.28 × 1.60 m** overall.
Shelf centers move to X = ±0.52 m, retaining the **0.80 m central aisle**.
All six regions measure **0.16 × 1.48 m**, preserving the original edge margins.
The backsplash fits the narrower counter, and side cameras follow the shelf centers.
Front/back dimensions, level clearances, and robot mount positions match layout01.

### layout03

Clear height is **0.24 m per level**, a 20% reduction from 0.30 m.
The generator uses `max(0.30 × 0.80, tallest_task_can_height + 0.05)`;
the existing 0.122 m cans require only 0.172 m, so 0.24 m satisfies both limits.
The 20 mm boards retain their thickness. Their top surfaces are at world
Z = **1.16, 1.42, and 1.68 m**; task levels remain the counter, first board,
and second board. Footprints and robot mounts match layout01. Camera heights
follow the lower shelves.

For every layout, task previews and runtime resets retain each saved can's
corner, jitter, and distance from the region edges. The fixed layout01 offsets
are adjusted to the smaller layout02 regions; YAML manifests remain canonical.

## Styles

### style01

Ivory matte composite worktop, handleless oak-veneered cabinetry with vertical grain,
longitudinal oak veneer grain on the shelf decks, and charcoal powder-coated
steel uprights. Warm greige wall panels, a matte sage-gray backsplash, a charcoal
strip-light housing with warm-neutral diffuser, and reflective gray checker tiles
complete the palette. The oak texture is generated deterministically and bundled
inside both the shelf and counter assets, with matching OBJ UVs, MTL texture, and MJCF texture. Semantic keys are `floor`, `wall`,
`wall_joint`, `backsplash`, `counter`, `shelf`, and `task_light`, plus
`narrow_counter`, `narrow_shelf`, `short_counter`, `short_shelf`, and `low_shelf`.

Ambient fill and two balanced side lights keep the shelf interiors visible.
Four widely spaced ceiling lights cast very low-contrast shadows, and the task
light is subdued. Lower direct-light intensity and explicitly matte walls
(roughness 0.90, specular 0.03) prevent washed-out highlights in all three views.
The dedicated workspace renderer uses 8× edge sampling, a 4096-pixel shadow map,
and 64 deterministic area-light samples by default, integrating light positions
without blurring the image. The catalogue and interactive viewers use the
authored light positions and the same subdued lighting balance.
MuJoCo supplies planar floor reflections; SAPIEN reflection appearance depends
on its renderer. MJCF gives the diffuser a small emission term; URDF retains
its pale material while the declared style light provides illumination.

All three layouts support style01, with one composition per layout named
`workspaces/layoutNN__style01.yaml`.

## Assets and provenance

| Semantic key | Local asset | Source and defining geometry |
| --- | --- | --- |
| `counter` | `assets/001` | Original bevelled 1.60 m square worktop, paneled cabinet, recessed plinth |
| `shelf` | `assets/002` | Original 0.40 × 1.60 m three-level shelf; reused twice |
| `task_light` | `assets/003` | Original charcoal linear housing, mounting flange, recessed diffuser |
| `narrow_counter` | `assets/004` | 1.28 × 1.60 m counter; original height and panel thicknesses |
| `narrow_shelf` | `assets/005` | 0.24 × 1.60 m shelves; 0.30 m clear openings |
| `short_counter` | `assets/006` | 1.60 × 1.12 m counter; original height and panel thicknesses |
| `short_shelf` | `assets/007` | 0.40 × 1.12 m shelves; 0.30 m clear openings |
| `low_shelf` | `assets/008` | 0.40 × 1.60 m shelves; 0.24 m clear openings |

Each asset contains matching `model.xml` and `model.urdf`, local OBJ/MTL visual
resources, simple collision geometry, and dimensions/materials/provenance in
`asset.json`. Geometry is authored by
`examples/workspace/build_06_parallel_shelves.py`, using the existing bevelled
panel helper in `build_07_laboratory.py`. Runtime assets are self-contained;
rebuilding also requires the existing source tile texture. The supplied image
is preserved at `references/parallel_shelves.png` as the original geometry reference; the current material palette is a redesign.

## Reproduction and validation

```bash
uv run python examples/workspace/build_06_parallel_shelves.py
uv run python examples/workspace/build_06_parallel_shelves_layouts.py
uv run python examples/workspace/render_06_parallel_shelves.py --validate
uv run python -m tools.catalogue.render_previews --workspace 06_parallel_shelves --force
uv run python examples/viewer/view_scene.py --workspace 06_parallel_shelves --layout layout01 --style style01
```

The renderer discovers compositions and writes every declared camera plus
`contact_sheet.png` to `runs/render/06_parallel_shelves/`. `--output` changes the
destination, `--limit` limits compositions, and `--shadow-samples 1` provides
a fast preview with the fixed keys.
Each view includes the labeled robot mount frame: red X, green Y, and blue Z.

`--validate` checks source schemas, contiguous IDs, full composition coverage,
localized visual resources, native MJCF/URDF loading with SAPIEN graphics,
matching mass/inertia, exact dimensions, shelf placement/clearance, the counter
mount, reflective tile material, and dropped-box support on the counter and all
six task surfaces in both engines. It writes `validation.json` and fails on errors or
missing backends. The shared fixed-asset validator comes from the existing
counter renderer. No robot or new test module is constructed.
The variant builder reuses the original asset writer to regenerate assets004, 005, and 008,
layouts02–03, their compositions, and the additional style01 semantic keys.
Run it after rebuilding layout01. Catalogue refreshes render all three authored
cameras for each of the three workspaces and all six tasks (63 images).

![Supplied appearance reference](references/parallel_shelves.png)
