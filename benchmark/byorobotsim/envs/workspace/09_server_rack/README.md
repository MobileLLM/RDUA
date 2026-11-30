# Workspace: server_rack

The original layout has two fully populated 1.80 m server racks with inward-facing handles, a framed
satin-metal service panel between them, and an independent floor-standing
pedestal desk in front of the panel. The pedestal adapts the plinth, cabinet,
shadow reveal, and worktop construction from `01_door` to the narrower gap and
charcoal server-room palette. Each cabinet contains two colored push buttons and a red
I/O rocker **inside the rack, behind its glass door**. The floor reuses the
checker tile texture from the other workspaces with a matte finish. The written request governs
the implementation; image labels and watermarks are reference content only.
Layouts 02–03 add bottom controls without a desk and shorter cabinets, respectively. All three layouts use `style01`.

Units are metres, kilograms, and radians. Z points up, X runs across the racks,
and −Y faces the operator. Quaternions use WXYZ order. No robot or task is added.

## Layouts

### layout01

- Two cabinets, each 0.65 × 0.80 × 1.80 m, stand directly on the floor at
  `[-0.54, 0, 0]` and `[0.54, 0, 0]`. The central gap is approximately 0.43 m.
  Both have leveling feet, recessed side panels, rails, fasteners, and fifteen
  fixed 19-inch 2U server modules at 0.0889 m pitch. Each module has eight
  ventilated drive sleds, pull tabs, mounting ears, labels, and two status LEDs.
  Server geometry fills Z = 0.1372–1.4663 m in both cabinets; standard server
  dimensions are preserved rather than scaling the original taller cabinet.
- The left rack uses `assets/001`: hinge on its left edge, handle on its right.
  The right rack uses `assets/002`: hinge on its right edge, handle on its left.
  Only the second door is mirrored; controls retain the same left-to-right
  arrangement. Door handles therefore face the center panel. Both
  `door_hinge` joints open outward from 0 to 1.92 rad about opposite vertical
  axes and start closed. Each offset silver handle has finger clearance.
- Full-height rounded door frames are 0.588 × 1.620 m, centered at local
  Z = 0.93 m. The smoked glass pane is 0.504 × 1.512 m and 0.005 m thick,
  extending from Z = 0.174 to 1.686 m. It covers both the servers and the
  upper internal control panel. Open the door before operating the controls.
- Each internal control panel is recessed to Y ≈ −0.286 m; glass is at
  Y ≈ −0.432 m. Control centers are at Z = 1.615 m. Green and amber circular
  0.033 m buttons sit at local X = −0.14 and 0 m. Their independent
  `green_button_press` and `amber_button_press` joints move into the cabinet
  along +Y over 0–0.006 m. The red 0.040 × 0.066 m curved I/O rocker is at
  local X = 0.14 m. Its horizontal `power_switch` hinge ranges from −0.28 to
  +0.28 rad, starting at −0.28 rad. The entire pressable contact envelope
  stays behind the glazing throughout its range.
- Center panel: `assets/003`, with a 0.408 × 0.052 × 1.70 m rounded frame,
  root at `[0, -0.365, 0.08]`, and top at Z = 1.78 m. A recessed satin-metal
  face, five horizontal ventilation slots, and eight cross-head fasteners are
  part of the mesh asset. Screw heads add 0.00185 m to the front envelope.
  The layout contains one panel fixture, with no separate fastener fixtures.
- Floor-standing desk: `assets/004`, rooted at `[0, -0.655, 0]`. Its recessed
  plinth bears on the floor; the charcoal cabinet has an inset fixed service
  front with a smooth, handle-free surface. A 0.36 × 0.46 m satin worktop, 0.035 m thick,
  ends at Z = 0.75 m. The worktop back has approximately 0.032 m clearance
  from the panel, with no shelf brackets. Overall depth is
  0.46 m. `desk_work` is a clear 0.30 × 0.40 m region on the asset's `base`
  link at local Z = 0.75 m.
- Floor: 4.80 × 4.00 m, with the existing gray checker tile texture and a pale
  gray rear wall. The 1.70 × 0.65 m
  `front_service_area` stays clear in front of the door sweeps and desk.
  Each rack has its own internal control goal region. A specific robot is
  needed to assess reach to the high controls.
- Mount `m1` sits at the tabletop center, world `[0, -0.655, 0.75]`, with +Z upward.
  Mounts `m2`, `m3`, and `m4` ascend the central panel at world X = 0,
  Y = −0.383 m and Z = 0.99, 1.29, and 1.59 m. Their +Z points forward
  (world −Y), with quaternion `[0.7071067811865476, 0.7071067811865476, 0, 0]`.
- The only camera is `main`, centered at X = 0, looking from
  `[0, -3.25, 1.36]` toward `[0, -0.25, 1.16]`, with a 0.51 rad vertical
  field of view and 1600 × 1200 resolution. This close view crops the rack bottoms
  and shows all four labeled mount frames in the renderer.

### layout02

- Retain the tall cabinets and center panel; remove the entire pedestal desk
  and its work region. Move both complete control groups to Z = 0.285 m,
  behind the glass and above the bottom sill. Twelve standard 2U servers per
  cabinet occupy the upper bays. Use `assets/007` and `assets/008`.
- Replace tabletop mount `m1` with a forward-facing mount on the existing
  center service wall/panel at world `[0, -0.383, 0.69]`, 0.30 m below `m2`.
  All four mounts attach directly to the panel's `base` link, with +Z toward
  world −Y. Keep `m2`, `m3`, and `m4` at Z = 0.99, 1.29, and 1.59 m.
  No additional support plate or table is introduced.
- The complete-height camera is at `[0, -4.2, 1.30]`, aimed at
  `[0, -0.10, 0.90]`, with a 0.56 rad vertical field of view. Control regions follow
  the new button positions; door and switch reset states match layout01.

### layout03

- Use 0.65 × 0.80 × 1.2666 m cabinets, approximately the purple height mark
  in `references/short_rack_height.png`. Remove six standard 0.0889 m bays
  from the original design, retaining nine full-size 19-inch 2U servers per
  cabinet. Cabinet width/depth and server/button dimensions remain original.
  Use `assets/009` and `assets/010`; these are remodeled cabinets, with no
  whole-asset scaling. Controls remain at the top, centered at Z = 1.0816 m.
- Shorten the door frame and glass by 0.5334 m while keeping the lower sill
  at its original height. The hinge center is Z = 0.6633 m. Shorten each
  offset handle from 0.286 to 0.190 m while preserving finger clearance.
  Both doors retain their original hinge axes and 0–1.92 rad travel.
- Shorten the center panel to 1.1666 m, top Z = 1.2466 m (`assets/011`).
  Preserve its grille and eight embedded fasteners. Lower the floor-supported
  desk top to Z = 0.60 m (`assets/012`), retaining its 0.36 × 0.46 m footprint,
  worktop thickness, plinth, and clearance from the panel.
- Mount `m1` and `desk_work` follow the 0.60 m desktop. Panel mounts `m2`,
  `m3`, and `m4` move to world Z = 0.75, 0.91, and 1.07 m, retaining their
  original X/Y coordinates and forward orientation. Control regions follow
  Z = 1.0816 m. All articulation reset states match layout01.
- The centered `main` camera looks from `[0, -3.4, 1.08]` toward
  `[0, -0.10, 0.63]`, with 0.56 rad vertical field of view and 1600 × 1200
  resolution, showing the shorter cabinets and pedestal in full.

## Styles

### style01

Charcoal powder-coated cabinets, metallic server faces, dark drive sleds,
silver handles and bezels, smoked blue-gray glass, green and amber push caps,
and red I/O rockers. Status LEDs are green and blue. The satin center panel and
worktop contrast with the dark panel frame, charcoal pedestal, and gray wall
trim. Neutral ambient light, a centered shadow-casting key, a centered frontal
fill, and two matching point fills at X = ±1.25 m illuminate both racks evenly.

`textures/floor_tiles.png` is copied from `07_laboratory`; the same texture is
used in `03_counter_wiping`. The floor uses reflectance 0.0, roughness
0.85, and specular 0.10 to remove mirrored rack images and reduce glare, with texture repeat
`[4.8, 4.0]` over the floor. Glass retains alpha 0.23, specular 1.0, shininess
0.97, and MuJoCo planar reflectance 0.36. Glass retains its transparent,
polished material. Reflection appearance depends on the renderer and scene.

Semantic keys: `floor`, `wall`, `panel`, `desk`, `trim`,
`left_rack`, and `right_rack`, plus the geometry selectors
`left_rack_mid_controls`, `right_rack_mid_controls`, `left_rack_low_controls`,
`right_rack_low_controls`, `left_rack_short`, `right_rack_short`, `panel_short`,
and `desk_short`. All four layout/style pairs are compatible; geometry is
selected by the layout's fixture keys while materials and lighting are shared.

## Assets and physics

- `assets/001`: original procedural full server rack with right-side handle,
  used on the left.
- `assets/002`: the same cabinet with a mirrored door and opposite hinge axis,
  used on the right. Each cabinet has its own four physical joints.
- `assets/003`: original framed service panel, including its ventilation grille
  and all eight fasteners in local OBJ/MTL meshes.
- `assets/004`: floor-standing pedestal adapted from the `01_door` desk design,
  narrowed and restyled for this workspace. Its front remains fixed.
- `assets/005`–`assets/006`: the original rack design with middle controls and
  twelve servers, respectively right/left handles.
- `assets/007`–`assets/008`: bottom controls and twelve servers, respectively
  right/left handles.
- `assets/009`–`assets/010`: nine-server 1.2666 m cabinets, respectively
  right/left 0.190 m handles.
- `assets/011`: shortened center panel; `assets/012`: 0.60 m pedestal desk.
- Room surfaces and wall trim use native boxes.

All twelve asset directories include equivalent MJCF/URDF link trees, local
OBJ/MTL meshes, inertials, simple collision shapes, joint units, full visual
bounds, dimensions, features, and approximations in `asset.json`. The original
reference-based assets are generated by
`examples/workspace/build_09_server_rack.py`, using the bevelled and perforated
mesh utilities from `build_07_laboratory.py`. Resources remain local to this
workspace. No simulation-core or schema changes are needed.
`examples/workspace/build_09_server_rack_layouts.py` reproduces layouts 02–03
and assets 007–012 using those same mesh utilities and the parameterized builder.

Each glass pane uses an equivalent thin box visual in MuJoCo for native planar
reflection, and a matching triangle mesh in URDF with a local MTL containing
transparency, specular, and gloss. Both definitions have the same pane contact.
Buttons have 1200 N/m return springs and 3 N·s/m damping in MuJoCo. Standard
URDF cannot express passive springs: SAPIEN consumers must configure button
joint drives from the `stiffness` and `damping` records in `asset.json` for
spring return. Validation explicitly configures and checks these drives;
generic URDF loading provides pressable sliders. Rocker friction holds its
angle without electrical state or snap action. Servers are fixed and do not
simulate computation or heat. Small grille and fastening details use simplified
contacts.

## Reproduce and inspect

```bash
uv run python examples/workspace/build_09_server_rack.py
uv run python examples/workspace/build_09_server_rack_layouts.py
uv run python examples/workspace/render_09_server_rack.py --validate
uv run python -m tools.catalogue.render_previews --workspace 09_server_rack --force
uv run python examples/viewer/view_scene.py --workspace 09_server_rack --layout layout01 --style style01
```

The renderer discovers all compositions and uses the production workspace
loader and MuJoCo scene writers. Default output is
`runs/render/09_server_rack/`: one main-camera image per composition and a
labeled contact sheet. `--output` selects
another directory; `--limit` restricts composition count. No flags renders all
compositions.

`--validate` checks YAML schemas, composition coverage, local mesh/material
resources, triangle topology, native MuJoCo compilation and stepping, native
SAPIEN loading with graphics, glass material import, joint and inertia parity,
all-link kinematics throughout every joint range, button release with the
documented spring drives, two rack positions and inward handle arrangement,
controls entirely behind glass, matte floor material and texture, each layout's rack
height and server count, standard 2U pitch, the shorter handle length,
floor-supported 0.75/0.60 m pedestal tops or complete desk removal, panel/desk clearance, embedded
panel hardware, centered cameras, the relocated worktop region,
individual and simultaneous door clearance, floor mount position, and one-second
scene stability. It writes `validation.json` and fails if either backend is
unavailable. No new test modules are added, following the repository instruction.

## References

![Two-rack layout reference](references/server_rack.png)
![Red I/O rocker reference](references/rocker_switch.png)
![Layout03 approximate height mark](references/short_rack_height.png)
