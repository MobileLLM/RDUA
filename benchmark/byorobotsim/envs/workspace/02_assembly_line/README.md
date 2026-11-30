# Workspace: assembly_line

## General description

A compact industrial transfer cell based on `references/assembly_line.png`.
Two instances of one conveyor asset face a machining enclosure with an open,
recessed work platform. The image supplies appearance and arrangement; the
baseline dimensions below provide a 0.80 m conveyor gap and 1.00 m spacing
to the machine. Two additional layouts bring raised conveyors alongside the
pedestal or align conveyor ends with the machine center beside a pedestal at its opening.
A matching 0.70 m solid robot pedestal occupies the center of this
space. The robot and loose workpieces in the reference are not workspace assets.

All dimensions are metres and Z is up. Positive Y points toward the machine in
layouts01–02; in layout03 the equipment row runs along positive X.
The finite factory floor is 5.4 × 6.0 m, with its upper face at Z = 0 and the same
0.50 m checker tiles as `01_door`. Three 3.10 m high, 0.12 m thick walls enclose
the left, right, and rear edges; the front and top remain open. Gray panels,
narrow dark vertical seams, and 0.075 m skirting reuse the wall style from
`03_counter_wiping`. The robot mounts on the solid industrial pedestal.

## Object geometry and behavior

- `conveyor` (appearance critical): one reusable 0.70 × 2.20 m asset with a belt
  surface at 0.85 m. Required features are a continuous belt wrapped around end
  rollers, profiled aluminum rails, blue side inserts, roller bearing blocks,
  adjustable feet, braced legs, a finned gear motor, and yellow end guards.
  The width includes all guards and motor components. The longitudinal axis is
  local Y. The belt is plain dark rubber without direction arrows. The belt and
  rollers are fixed geometry; powered transport is outside this workspace's behavior.
- `machine` (appearance critical): a 3.40 × 0.95 m enclosure, 1.95 m high before
  its stack light. Required features are paneled side cabinets, dark inspection
  windows, a roof canopy, an open central chamber, yellow safety jambs, a striped
  header, a recessed grooved metal platform at 0.85 m, a rear tool-head silhouette,
  ventilation grilles, an emergency stop, and leveling feet. The upper cabinet
  panel is plain, without the screen or its three small buttons. Its front faces local −Y.
  The usable central platform is 1.12 × 0.48 m; its front is flush with the
  enclosure front. The chamber remains physically open above the platform.
  Cabinet doors, tooling, and safety hardware are visual details without joints.
- `robot_desk`: a 0.70 × 0.70 m solid block pedestal with its support surface at
  0.70 m, 0.15 m below the baseline conveyor belts. Its plain rounded gray body, recessed
  graphite plinth, and aluminum cap follow the closed platform construction in
  `01_door`. A 0.62 m square yellow-and-black diagonal hazard border surrounds the
  mount, with 0.035 m wide tape. The tape is part of the visual asset in both
  engines and the viewer, with up to 0.0012 m visual relief above the support plane.
- All three assets use authored triangle meshes for visuals and matching, separate
  primitive collision proxies in MJCF and URDF. All roots are fixed fixtures.
  Contact surfaces are continuous even where visual grooves are present.

## Layouts

### layout01

- Left and right conveyor origins: `[-0.75, -1.60, 0]` and `[0.75, -1.60, 0]`.
  Their inner sides are X = −0.40 and +0.40: **0.80 m clear gap**.
  Both extend from Y = −2.70 to −0.50.
- Machine origin: `[0, 0.975, 0]`; its front is Y = +0.50, leaving a
  **1.00 m separation** from the conveyors' machine-facing ends at Y = −0.50.
- Pedestal origin: `[0, 0, 0]`. Its edges at Y = ±0.35 leave 0.15 m clearance
  to both the conveyor ends and machine front.
- `m1`: world `[0, 0, 0.70]`, centered on the pedestal and
  facing positive Y. The YAML mount targets `robot_desk`, link `base`.
  Its quaternion is WXYZ, `[0.7071067811865476, 0, 0, 0.7071067811865475]`.
- `m2`–`m5`: four additional mounts near the pedestal corners at local
  X/Y = ±0.25 m and Z = 0.70 m. They share `m1`'s orientation in layouts
  01–02; layout03's frames point +X toward the machine.
- Task surfaces: `left_conveyor_work`, `right_conveyor_work`, and
  `machine_platform`, all at Z = 0.85, permitting object spawning and goals.
  Each conveyor region is 0.44 × 0.40 m, centered at local `[0, 0.80, 0.85]`
  near its machine-facing end. The machine region is 0.40 × 0.32 m, centered
  at local `[0, -0.29, 0.85]` on the front center of the platform.
- Walls: side centers at X = ±2.64 and rear center at Y = 2.39, leaving clear
  access around all equipment. The panel seams are spaced 0.80 m apart.
- Main camera: centered between the conveyors at `[0, -2.2, 2.5]`, looking down
  toward `[0, 0, 0.5]` with a 1.05 rad vertical field of view. The machine fills
  the top edge while the belts and robot pedestal remain visible.
- `machine` looks outward from inside the machine opening, across its platform
  and the robot pedestal toward both conveyor work areas.

### layout02

- Conveyor origins: `[-0.75, -0.75, 0]` and `[0.75, -0.75, 0]`.
  Their **0.80 m inner gap** accommodates the 0.70 m pedestal with 0.05 m
  clearance on each side. The conveyors run parallel alongside the pedestal.
- The belt surface is **1.275 m**, 50% higher than the baseline 0.85 m.
  Longer legs preserve the conveyor footprint, belt thickness, and floor contact.
- Both conveyors extend from Y = −1.85 to +0.35, leaving **0.15 m clearance**
  to the machine front at Y = +0.50. The pedestal and machine retain their layout01 poses.
- Conveyor work-region centers are local `[0, 0.80, 1.275]`, world
  `[±0.75, 0.05, 1.275]`, alongside the robot platform.
- The machine camera aims at `[0, -0.10, 0.90]` with a 1.10 rad vertical field
  of view to include the raised belts and their workpieces.

### layout03

- The pedestal sits **directly in front of the machine opening**, between the
  conveyors and the machine. Along X, the order is C1 / C2 / pedestal / machine.
- Origins: C1 `[-1.40, -1.10, 0]`, C2 `[-0.55, -1.10, 0]`,
  pedestal `[0.30, 0, 0]`, and machine `[1.275, 0, 0]`.
  Each neighboring pair has **0.15 m clearance along X**.
- The conveyors extend from Y = −2.20 to Y = 0. Their **+Y end edges** align
  with the machine center and pedestal center at **Y = 0**. Conveyor centers
  are at Y = −1.10.
- Both conveyor long axes run along world Y. The machine turns −90° around Z,
  so its 3.40 m width also runs along Y and its opening faces the pedestal along −X.
  Its WXYZ quaternion is `[0.7071067811865476, 0, 0, -0.7071067811865475]`.
- Belt height remains 0.85 m. Conveyor regions are local `[0, 0.80, 0.85]`,
  near the aligned ends, with centers at world Y = −0.30.
- `m1` is centered on the relocated pedestal at world `[0.30, 0, 0.70]`,
  with identity orientation pointing +X toward the machine opening. `m2`–`m5`
  occupy its four corners with the same orientation.
- The main camera at `[-1.8, -2.2, 2.5]` looks toward `[0.15, -0.15, 0.65]`
  from above the left conveyor's outer end. Its 1.05 rad vertical field of view
  frames both belts, the pedestal, and the machine opening at the same close
  viewing height as layouts 01 and 02. The machine camera at `[1.55, 0, 1.50]`
  looks outward toward `[-0.80, 0, 0.65]` through the rotated opening.

All three layouts share the machine, its 0.85 m work platform, the 0.70 m robot
pedestal and mount IDs `m1`–`m5`, room, work-region footprints, and the `main` and
`machine` camera IDs.
The five assembly-line transfer tasks use these regions and are compatible with
every layout; conveyor spawn positions follow the selected layout's belt height
and fixture placement.

## Styles

### style01

Satin gray checker-tile factory floor, satin aluminum conveyor frames and pedestal cap, blue rail inserts,
dark rubber belts, off-white machine panels, dark windows, yellow safety details,
gray block pedestal with yellow-and-black hazard tape, and a red/amber/green tower light. Geometry provides the object features;
materials provide color and metal/rubber contrast. Gray walls and darker panel
seams match `03_counter_wiping`, with their colors stored locally.
Four balanced overhead fill lights and one weak shadow-casting light keep the
belt surfaces and open machine chamber visible without strong shadow edges.

The floor keeps its 0.50 m checker texture and uses `material` settings
`reflectance: 0.015`, `roughness: 0.55`, and `specular: 0.18` for a satin finish
with restrained reflections and highlights.
MuJoCo renders planar reflections and maps roughness to `shininess = 1 - roughness`.
SAPIEN applies roughness and specular settings; object reflections depend on its renderer.

Semantic keys: `floor`, `room_structure`, `conveyor`,
`conveyor_high`, `machine`, and `robot_desk`. All three layouts are compatible
with style01 and have matching composed workspace documents.
Asset `assets/001` is the baseline conveyor, instantiated twice in layout01 and layout03;
`assets/002` is the machine; `assets/003` is the solid robot pedestal.
`assets/004` contains all three walls, panel joints, and skirting in one fixed asset,
with material-grouped visual meshes and individual box contacts that preserve the open room.
Each layout references it once as `room_structure`.
`assets/006` is the tall conveyor for layout02. Each conveyor variant
includes matching visual meshes, collisions, support height, bounds, and inertia
in its normalized metadata and paired MJCF/URDF models. All five active assets are
generated locally by `examples/workspace/build_02_assembly_line.py` from the
reference and requested dimensions. The builder copies the floor texture from
`01_door` into this package's `textures/floor_tiles.png`; the completed workspace
has no runtime dependencies on the door package.

## Reproduction and validation

```bash
uv run python examples/workspace/build_02_assembly_line.py
uv run python examples/workspace/build_02_assembly_line.py --variations-only
uv run python examples/workspace/render_02_assembly_line.py --validate
uv run python -m tools.catalogue.render_previews --workspace 02_assembly_line
uv run python examples/viewer/view_scene.py --workspace 02_assembly_line --layout layout01 --style style01
```

Use `--variations-only` to regenerate layouts02–03 and the tall conveyor asset from
the current layout01 without rebuilding the baseline assets. Select
`--layout layout02` or `--layout layout03` in the viewer. Catalogue
refresh renders every authored camera for every layout and all five tasks into
the workspace and task `preview/` directories.

The yellow-and-black hazard border is authored into the pedestal visual meshes;
the renderer adds RGB mount axes and a label. It discovers all
composed documents and saves their main views and a
labeled contact sheet to `runs/render/02_assembly_line/`.
`--output` changes the output directory; `--limit` restricts
the number of compositions rendered. `--validate` validates source schemas,
resource locality, both native asset definitions with SAPIEN graphics, measured
clearances, and object support on the belts, machine platform, and robot tabletop.
It writes `validation.json`
and fails if either native backend is unavailable. No robot is loaded.
