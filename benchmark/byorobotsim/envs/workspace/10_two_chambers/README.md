# Workspace: two_chambers

`10_two_chambers` contains a fully enclosed, fixed two-chamber box with
three wall-routed cables, three colored buttons, three compact pipe elbows, and
a two-slot sample rack with sliding windows. It has three layouts (`layout01`–`layout03`) and
one style (`style01`). Layouts `layout02`–`layout03` vary the opening height or
the control and sample-rack placement while preserving the shell and task interface.
The supplied photograph is a visual reference for the
enclosure, metal frame, glass front, and camera.
The written request controls dimensions and the straight divider. The robot,
loose samples, mats, and other equipment in the photograph are excluded from
the base workspace. The three suites provide 3 button tasks, 5 button-and-door tasks, and 5
combined cassette workflows. The [hard suite](../../task/suite10-hard-3/README.md)
spawns the air sampling cassettes when needed; shared assets remain in the easy suite.

## General description

Each chamber has a **1.00 × 1.00 × 1.00 m interior shell envelope**. Wall
services project into that envelope as described below. The chambers sit
side by side along X. A straight, vertical, 0.02 m thick divider lies in the
YZ plane at X = 0, perpendicular to the front. Its main opening is a
**0.25 × 0.25 m square**, centered in depth. Its center height is 0.50 m in
`layout01` and `layout03`, and 0.175 m in `layout02`.
The square shape is an implementation assumption for the requested 25 cm opening.
The opening has no door, glass, collision sheet, or other obstruction.

The exterior is closed by a floor, roof, back, left and right walls, and a
continuous **12 mm transparent glass front**. Glass has real box collision
geometry; visual transparency does not make the enclosure physically open.
Opaque panels and the divider are 20 mm thick. An aluminum perimeter frame
and front center mullion sit outside the clear interiors. The shell and fixture roots
are fixed; the three caps and two sliding windows move.

Architectural rectangular panels and straight structural rails use exact native
box visuals and collisions. Cables, grommets, button assemblies, the rack, and hollow elbow
pipes use original procedural triangle meshes, with paired portable MuJoCo and
URDF definitions in `assets/001` through `assets/008`. All mesh and material
dependencies are local. `assets/provenance.json` and each asset's `asset.json`
record dimensions, source, contact proxies, and approximations. Cables are fixed
rigid routes. Each cap has 6 mm of travel and returns under gravity on a
slightly inclined slide.

## Layouts

### layout01

The origin is at the center of the divider footprint on the interior floor.
+X is right, +Y is rearward, and +Z is upward. Positions and full dimensions
are in metres; quaternions use WXYZ order.

| Interior or opening | X range | Y range | Z range |
| --- | --- | --- | --- |
| Left chamber | -1.01 to -0.01 | -0.50 to 0.50 | 0.00 to 1.00 |
| Right chamber | 0.01 to 1.01 | -0.50 to 0.50 | 0.00 to 1.00 |
| Divider aperture | -0.01 to 0.01 | -0.125 to 0.125 | 0.375 to 0.625 |

Solid rectangular panels surround the main aperture, so its visual and
collision openings agree. The upper rear partition is subdivided around three
small cable feedthroughs. The shell spans X = ±1.03 m, Y = -0.512 to
0.52 m, and Z = -0.02 to 1.02 m. The exterior frame's overall envelope is
2.10 × 1.081 × 1.08 m. The frame sits outside the interior shell envelope.

The only object regions, `left_floor` and `right_floor`, support object spawning
and goal placement.
The left floor region is narrowed to X = -0.81 to -0.01 m to exclude the pipe
feet. Mount `m1` sits on the left wall's inner face at `[-1.01, 0, 0.60]`, with
local +Z pointing into the chamber along +X. Mount `m2` sits on the back wall's
inner face in the left chamber, below the cables at `[-0.70, 0.50, 0.55]`, with
local +Z pointing into the chamber along −Y. Both mounts use the existing panels.
Mount `m3` is centered on the empty inner face of the right chamber's right wall
at local `[-0.01, 0, 0.50]`, facing inward along −X. Mount `m4` is on the right
chamber floor at `[0.51, 0, 0]`, facing upward. Both frames are shared by all layouts.

The main camera is centered at X = 0, in front of the glass, slightly above
the enclosure center, looking toward `[0, 0, 0.50]`. This preserves the
symmetric front view of the reference. A straight divider is edge-on from
this camera. The additional `aperture` camera looks obliquely through the
front glass to make the square passage visible. Both cameras retain the
complete enclosure. The `sample_rack` close-up shows the slots, handles, buttons,
and cable ends. Normal renders exclude region and mount overlays.

### layout02

Only the 0.25 × 0.25 m divider aperture moves down. Its center is
`[0, 0, 0.175]`, giving Y bounds `[-0.125, 0.125]` and Z bounds `[0.05, 0.30]`.
A 50 mm solid sill remains above the floor. The divider panels are repartitioned
around this real visual and collision opening and the existing cable feedthroughs.
The shell, frame, pipes, cable harness, buttons at Z = 0.54 m, rack shelf at
Z = 0.325 m, floor regions, mounts `m1` and `m2`, initial joint states, and all
three cameras retain their `layout01` placements.

### layout03

The buttons and rack move to the back wall of the right chamber, facing forward
toward the front glass. All remaining geometry, including the centered aperture,
left-wall pipes, floor regions, and mounts, follows `layout01`.
The rack support origin is `[0.51, 0.50, 0.325]`, rotated 90° about world +Z
with WXYZ quaternion `[0.7071067812, 0, 0, 0.7071067812]`. Its shelf remains
horizontal; the red left slot is now toward −X and the blue right slot toward +X.
Both windows retain their full 0.19 m outward travel within the rack's existing
0.88 m span, leaving 0.06 m at either end of the 1 m back-wall section.

Black, red, and blue button support centers are respectively
`[0.25, 0.50, 0.54]`, `[0.51, 0.50, 0.54]`, and `[0.77, 0.50, 0.54]`.
Their WXYZ quaternion `[0.5, 0.5, -0.5, 0.5]` keeps local +X upright for passive
cap return and the faces pointing into the chamber. `assets/008` routes each
cable directly down the back wall to its corresponding gland, preserving the
red-to-black, blue-to-red, and black-to-blue color mapping and the divider bores.
The two right-chamber cable clamps move along the back wall to X = 0.08 and
0.16 m to support the shortened common cable run; the left clamps stay fixed.

All buttons start released and both windows closed. The `main` and `aperture`
cameras retain their original poses. The `sample_rack` camera moves to
`[0.51, -1.60, 0.68]`, looking at `[0.51, 0.40, 0.47]`, to show the full rear rack
and controls through the front glass.

All three layouts share the original two structural wall mounts and empty floor
regions. Robot reach and collision-free task completion depend on the selected
robot and are not certified by the workspace geometry checks.

### Sample rack and service details in layout01

The rack mounts on the right wall below the buttons. Its two slots face the
divider. Viewed from inside the chamber looking toward the rack, the left slot
is red (+Y) and the right slot is blue (−Y). Each clear window slides 190 mm
outward into its own parking pocket. Both doors are closed in the base layout;
tasks author their own starting states.

Each slot has a 194 × 176 × 135 mm usable interior and a shelf at Z = 0.325 m.
The 64 mm diameter, 66 mm tall cassette has 56 mm of clearance on each side
when centered and 69 mm above it. The shelf and doors have collision geometry.
The slot seating bounds are part of the rack asset metadata.

### Cable routing, buttons, and pipes

Three **12 mm diameter** cables run near the back wall at Y = 0.465 m, held
by four bolted metal clamps. Their heights at the divider are 0.80 m (black),
0.76 m (blue), and 0.72 m (red). Subtle curves keep the routes from looking
perfectly taut. Each cable passes through its own **24 × 24 mm punched opening**
above and behind the large passage. Round rubber grommets cover the punched
edges on both sides, with a **20 mm clear bore** around the 12 mm cable.
The openings are real gaps in the divider's visual and collision panels.

The cables turn smoothly onto the right end wall and enter top glands on three
raised button housings. Each has a domed colored cap, a silver bezel, a rubber
seal, and four bezel screws. Button support centers are at X = 1.01 m,
Z = 0.54 m, with Y = 0.26, 0.00, and -0.26 m: **26 cm equal center spacing**.
Every cable connects to a different cap color:

| Cable | Button cap | Button Y position |
| --- | --- | --- |
| Red | Black | 0.26 m |
| Blue | Red | 0.00 m |
| Black | Blue | -0.26 m |

Three compact steel elbows mount to the lower left wall and turn down to
the floor, at Y = -0.30, 0.00, and 0.30 m. Each pipe has a **50 mm outside
diameter**, a 36 mm visual bore, a smooth 90° bend, two **86 mm bolted flanges**,
and six hex bolts on each flange. Each projects at most 0.158 m from the wall
and reaches 0.273 m above the floor. Pipe bodies have exterior cylinder contact
proxies; their interior bores are visual details in sealed fixed plumbing.
The central 25 cm passage, glass front, centered camera, and wall mount remain
available.

| Local asset | Contents |
| --- | --- |
| `001` | Three colored cables, source glands, divider grommets, wall clamps |
| `002` | Black button with moving cap |
| `003` | Red button with moving cap |
| `004` | Blue button with moving cap |
| `005` | Reusable compact flanged elbow, instantiated three times |
| `006` | Two-slot sample rack with red and blue sliding windows |
| `008` | Cable harness with back-wall button terminals for `layout03` |

## Styles

### style01

`floor` uses satin light gray metal; `panel` uses matte neutral gray for
the sides, back, and roof. `divider` is slightly darker gray. `frame` uses
bright satin aluminum; `frame_channel` uses narrow dark channel strips along
the front rails. `glass` uses a faint blue tint and low opacity, with low
roughness and visible specular highlights. Transparency approximates clear
glass without optical refraction. Neutral ambient fill, two internal point
lights, and soft exterior fill keep both closed chambers readable. There
are no modeled light fittings. All three layouts are compatible with `style01`.
The `cable_harness`, `button_black`, `button_red`, `button_blue`, `elbow_pipe`, and `sample_rack`
keys select the local normalized assets. Their mesh materials provide the cable
and cap colors, dark rubber, metal bezels, steel tubes, and hex fasteners.
`cable_harness_back_54` selects the additional localized harness variant without changing the task-facing `cable_harness` ID.

## Reference and reproduction

`references/two_chambers.png` preserves the user-supplied reference image.
`references/cable_reference.png` shows clamped cable routing;
`references/cable_routing.png` provides the requested path and color changes;
`references/pipe_reference.png` shows the bolted 90° elbow construction.
`references/slot_rack_reference.png` shows the requested rack position. The
images are visual references.

```bash
uv run python examples/workspace/build_10_two_chambers.py
uv run python examples/workspace/build_10_two_chambers.py --variants-only
uv run python examples/workspace/render_10_two_chambers.py --validate
uv run python -m tools.catalogue.render_previews --workspace 10_two_chambers --force
uv run python examples/viewer/view_scene.py --workspace 10_two_chambers --layout layout01 --style style01
```

The renderer discovers all compositions and cameras and saves full-size
images, a labeled contact sheet, and an optional `validation.json` report
under `runs/render/10_two_chambers/`. It supports `--output` and `--limit`.
Validation checks schemas, local mesh and material dependencies, the enclosure and
cable feedthroughs, matching native models, door travel and slot clearance, and
button return. It also steps a native SAPIEN scene and checks cassette settling.
Use `--variants-only` to recreate layouts 02–03 from the existing layout01
without regenerating its assets or the task cassettes. Catalogue previews are
saved in `preview/L<layout_number>_S01_<camera_id>.png`, with two-digit layout
numbers 01–03; all eight tasks receive matching previews for every layout.
