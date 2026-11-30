# Workspace: machine_tending

`08_machine_tending` has three layouts in one style, each with an empty counter,
a four-level metal rack, and five independently sliding drawer trays. The
reference robot is omitted. Dimensions are inferred from the supplied images
for a usable manipulation scene; small bolts and mechanical internals are
simplified. Units are metres, Z is up, and the drawers open along +X.

## Shared geometry

The graphite worktop is 0.90 m high. The satin silver sheet-metal shell has a
recessed charcoal plinth and five shallow trays on its right end. Each tray has
a 0.76 × 0.72 m floor,
50 mm side/back lips, a taller front fascia, and a separate prismatic joint
with 0–0.92 m travel. Drawer numbers run from bottom to top. The lowest drawer
starts fully open; the other four start closed. At full travel the complete
tray floor clears the worktop's edge and the closed handles above it, permitting
an unobstructed overhead view of the usable interior.
Long inner slide rails retain 340 mm overlap with their fixed tracks at full
extension, visibly supporting the pans across the clearance gap.

Every pull is a rounded 20 mm diameter metal U-handle with **75 mm clear space
between the fascia and the inner surface of its straight grip**. Its straight
grip spans 290 mm between the bends. Separate handle collisions preserve this
opening, allowing gripper fingers to approach from above or below. The contact
model preserves the hollow tray interiors and the cabinet opening.

Each drawer carries a graphite fixture insert with a **2 × 2 grid of
80 mm diameter blind circular pockets**. The pockets are 20 mm deep over a
5 mm backing plate, with 280 mm centre spacing and **200 mm clear space between
adjacent pocket edges**. The insert measures 0.70 × 0.66 m and stays below the
tray lips. Each well has an actual open cavity, a solid floor, and matching
convex collision sectors in both engines. Its 32-sided circular approximation
maintains at least 80 mm clear diameter. These wells locate upright cylinders
while allowing vertical insertion/removal; they do not clamp or weld objects.
The cylinders will be supplied by future tasks. Validation uses 78 mm diameter,
100 mm tall cylinders to check seating and resistance to small lateral motion.

The counter rack is 0.58 × 0.70 × 0.85 m, with four shallow folded-edge decks,
square uprights, and rear diagonal braces. It sits directly on the cabinet worktop
in layouts 01–02 and on a separate framed bench in layouts 03–04.
The cabinet and rack use original triangle meshes, paired MJCF/URDF models,
and separate simple contacts. Masses and envelope
inertias are approximate. The rack is fixed; the drawers are passive sliders.

The rear wall's inner face is at Y = 1.52 m in layouts 01–02; layouts 03–04 extend
the room to accommodate their separate benches. Two extended side walls, dark skirting,
and an 8 m wide floor enclose the room. The reflective gray checker-tile texture
is the same as workspace 03. The open front accommodates the cameras. No
robot or loose task objects are included.

## Layouts

### layout01

The 1.60 × 1.00 m cabinet has a 1.66 × 1.04 m worktop with 1.00 m of clearance
to the rear wall. The cabinet root is `[0, 0, 0]`; the rack root is `[-0.46, 0.04, 0.90]`.
Drawer floor heights are 0.185, 0.325, 0.465, 0.605, and 0.745 m.
`m1` is a robot base contact frame on the existing worktop at
`[0.37, 0, 0.90]`, with WXYZ orientation `[1, 0, 0, 0]`. No robot-only
support or mounting plate is added.
In layout01, `m2` sits immediately to the +X side of `m3` on the cabinet worktop,
at local position `[0.25, 0, 0.90]`. In layout02, `m2` remains beside the rack
on the cabinet worktop. In layout03, it sits on the machine counter beside `m4`,
at `[0.55, -0.35, 0.90]`, leaving about 0.17 m to the front and right edges.
`m3` and `m4` are on the cabinet worktop at local X = 0.12 and 0.62 m.

Task surfaces comprise `counter_work`, four `rack_levelNN` regions, and five
`drawerNN_interior` regions above the inserts. In addition, all 20 pockets
have individual `drawerNN_slot_rNN_cNN` spawn/goal regions centred on their
physical well bottoms, at local Z = 0.005 m. Drawer and slot regions attach
to their respective moving links. The slot region's 0.08 × 0.08 m box records
the circular opening's bounding square; the asset metadata and physical contacts
define its circular fit. These are empty surfaces, not task implementations.

Three cameras cover the scene: `main` moves closer to `[2.85, -2.90, 2.39]`
and looks toward `[0.38, 0, 0.87]`, with a 0.63 rad vertical field of view and
1600 × 1400 output, following the supplied tighter framing reference.
`rack` frames all four rack levels from `[0.05, -1.95, 1.96]`, looking toward
`[-0.46, 0.04, 1.325]`, with a 0.56 rad vertical field of view and 1600 × 1200
output. This close view makes shelf batteries and the pushing target readable.
`overhead` looks straight into the fully extended tray. The latter
also covers the complete interior when any of the higher drawers is fully
extended. Closed drawers remain occluded by their physical enclosure.

### layout02

The main cabinet is shortened by 0.23 m at the end opposite the drawers,
leaving a 1.43 × 1.04 m main worktop. A floor-supported 0.80 × 0.86 m return
joins it at the +Y side, forming an L and keeping the rack clear of the
drawer path. The rack sits at `[0.43, 0.95, 0.90]` with its open face toward
the main worktop. The cabinet root, all drawer poses and travel, `m1`, `m3`,
`m4`, and `counter_work` match `layout01`. `m2` sits beside the rack on the
side return. Shelf regions follow the rack.
The main and rack cameras frame the new arrangement; the drawer overhead
camera keeps its original position.

### layout03

The rack sits on a **0.55 m high**, 0.72 × 0.82 m stand centered at
`[1.25, 1.13, 0.55]` near the drawer end. The rack and stand turn **−45° about Z**
to face the work area, with WXYZ quaternion `[0.9238795325, 0, 0, -0.3826834324]`.
The four shelf surfaces are at Z = 0.605, 0.850, 1.095, and 1.340 m. The stand's
nearest edge stays above Y = 0.585 m, outside the drawer and handle envelope.
It has the same framed construction as the taller bench. The original cabinet,
all drawers and pockets, `m1`, `m3`, `m4`, and `counter_work` stay fixed. `m2`
is on the machine counter beside `m4`, near the front-right edge with about
0.17 m margins to both edges.

The rear wall's inner face moves to Y = 1.90 m, with matching floor and side-wall
extensions. The main camera at `[3.25, -3.10, 2.70]` shows both heights and the
angled rack; its close camera looks toward the open shelves. `overhead` stays fixed.

## Styles

### style01

Satin silver cabinet, rack and pans, graphite pocket inserts with darker well
bottoms, slightly brighter smooth tubular pulls,
a graphite worktop and plinth, matte warm-gray walls, dark skirting, and gray
checker tiles match the neighboring industrial workspaces. Semantic style
keys are `floor`, `wall`, `skirting`, `machine`, `machine_side_return`, `rack`,
`bench_worktop`, and `bench_structure`. The separate benches use matching graphite
tops and satin silver frames.

Neutral ambient fill, broad ceiling illumination, and additional light above
the open-drawer area keep the pan bottoms readable without harsh highlights.
All cameras share the authored lighting. The dedicated renderer integrates
deterministic light samples for softer shadows. All three layouts use this style.

## Assets and reference

| Key | Local asset | Provenance |
| --- | --- | --- |
| `machine` | `assets/001` | Original articulated cabinet, five hollow pans, 20 locating pockets, curved clearance handles, and slide rails |
| `rack` | `assets/002` | Original four-level counter rack with folded lips and diagonal braces |
| `machine_side_return` | `assets/003` | Shortened cabinet and side return from the sketch, with the same drawer assembly as `assets/001` |
| `floor` | `textures/floor_tiles.png` | Local copy of workspace 03's checker tiles |

Layouts 03–04 reuse `assets/001` and `assets/002` without modifying their meshes,
joints, or metadata. Their plain rectangular bench tops, legs, and aprons are
native architectural boxes authored in the layout documents.

`references/machine_tending.png` preserves the supplied image for shape and
proportion reference; its robot is excluded. `references/closer_camera.png`
preserves the second supplied image as the tighter camera reference.
`references/side_return_sketch.png` records the rack and counter arrangement for `layout02`.
Geometry and material provenance,
contact primitives, and joint units are recorded in each `asset.json`.
Assets are authored directly inside the package to follow the environment
editing scope in `docs/robot_task_environments.md`.

## Reproduction and verification

```bash
uv run python examples/workspace/build_08_machine_tending.py
uv run python examples/workspace/render_08_machine_tending.py --validate
uv run python -m tools.catalogue.render_previews --workspace 08_machine_tending --force
uv run python examples/viewer/view_scene.py --workspace 08_machine_tending --layout layout02 --style style01
```

The renderer discovers every composition and camera and saves images plus a
labeled contact sheet to `runs/render/08_machine_tending/`. It accepts
`--output`, `--limit`, and `--shadow-samples`. `--validate` checks schemas,
composition coverage, resource locality, matching native meshes/joints,
MuJoCo and SAPIEN graphics loading, drawer travel, interior support, handle
clearance, and camera visibility of every pocket opening and overhead well bottom.
It also drops 78 mm cylinders into all four wells of an open drawer in both engines,
checks lateral retention after a small velocity pulse, and verifies that the
solid insert surface blocks insertion at the height of the pocket openings.
It writes `validation.json`; no robot or
new unit-test module is constructed. Tracked catalogue images live in
`preview/L<layout_number>_S01_<camera_id>.png`.
