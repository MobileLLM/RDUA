# Workspace: counter_wiping

## General description

Three layouts and one style combine the overhead ceiling in
`references/counter_wiping.png` with the smooth metal counter in
`references/rounded_counter.png`. The workspace provides a counter for wiping, polishing, or manipulation, a
slanted or vertical platform on its right side, and four robot mounting frames. No robot or loose task objects are included.
The blue outline in the reference describes a work region, not a physical mat.

Dimensions are assumptions inferred from the reference: a 1.80 × 0.90 m counter
with its top at 0.90 m, a 2.10 × 1.20 m ceiling soffit with its underside at
1.90 m, and a 4.80 × 4.00 m tiled floor. Coordinates are metres, Z is up, X runs
along the counter, and positive Y points toward the rear wall. The world origin
is the floor beneath the counter center. Quaternions use WXYZ order.

## Object geometry and behavior

- `counter` (appearance critical): a continuous satin stainless worktop with
  0.085 m plan corner radii, softly rolled edges, and a small overhang. A seamless
  1.77 × 0.87 m metal cabinet has 0.075 m corner radii, smooth sides, and a thin
  shadow seam below the top. A 1.72 × 0.82 × 0.05 m recessed graphite plinth
  supports it directly on the floor. The top is 0.035 m thick and its upper face
  remains at Z = 0.90 m. The fixed cabinet has no exposed framing, fasteners,
  legs, handles, drawers, or articulated doors. Authored triangle meshes model
  the curved corners and rolled edges; overlapping box/cylinder collision
  proxies follow the rounded footprint and provide a continuous wiping surface.
  Small edge fillets are visual-only, and internal storage is not modeled.
- `ceiling`: a structural 0.08 m lower soffit, connected through a solid backing
  to the room ceiling and rear wall. It is an architectural ceiling surface,
  rather than a separate robot mounting plate. The underside remains clear.
  Perimeter fixings are visual details outside the reserved mounting patch.
- `rear_wall`: neutral gray vertical panels with narrow darker joints and a
  recessed base trim, following the reference's restrained industrial palette.
- `floor`: the same 0.50 m gray checker tiles used in `01_door` and
  `02_assembly_line`, copied into this package.

## Layouts

### layout01

- Counter asset origin: `[0, 0, 0]`, top at Z = 0.90 m, front toward −Y.
  The counter occupies X = ±0.90 m and Y = ±0.45 m.
- Ceiling underside: Z = 1.90 m, centered over the counter. A backing fills
  the space from the lower soffit to the structural room ceiling at Z = 2.14 m.
  The rear wall at Y = 1.00 m supports the room ceiling. Clear space between
  the worktop and soffit is **1.00 m**.
- `m1` and `m2`: downward ceiling mounts at world positions `[-0.30, 0, 1.90]`
  and `[0.05, 0, 1.90]`, quaternion `[0, 1, 0, 0]`. `m1` replaces the old
  `primary_robot_mount` ID; update robot bindings accordingly.
- `m3` and `m4`: upward counter mounts at `[-0.30, 0, 0.90]` and
  `[-0.51, -0.01, 0.90]`, quaternion `[1, 0, 0, 0]`. These are alternative
  mounting locations; simultaneous robot clearance has not been certified.
- `slanted_surface`: fixed 0.62 × 0.78 × 0.025 m plate centered at X = 0.53 m.
  It rises 25° from left to right toward +X, with its left lower edge on the 0.90 m worktop and
  its right upper edge at approximately 1.185 m. Two graphite right-hand uprights and
  two inclined rails support the satin silver plate. All five box fixtures are
  rigidly parented to `counter`, with collisions in both engines and no joints.
  The `slanted_metal` and `slope_support` style keys match the existing palette.
- `counter_work`: 0.95 × 0.76 m centered at `[-0.325, 0, 0.90]`.
  `polishing_target`: 0.42 × 0.70 m centered at `[-0.57, 0, 0.90]`.
  Both regions allow spawning and goals on the exposed flat worktop.
- `main` is a close front-left view facing the upper face of the slanted
  surface. Its framing keeps the room boundary outside the image.
- `upper` sits below the ceiling and looks down onto the complete slanted
  surface and adjacent worktop. In layouts01–02, this second camera's image
  is rolled 90° counterclockwise from its original view to show the surface upright.

### layout02

- Halve the vertical clearance from the ceiling underside to the slanted plate's
  highest upper edge (Z ≈ 1.185 m), from approximately 0.715 m to **0.358 m**.
  The soffit underside and downward mounts `m1`/`m2` move from Z = 1.90 m to
  **1.542 m**, leaving approximately 0.642 m above the flat counter.
  The 0.90 m counter and its `m3`/`m4` mounts retain their original positions.
- Local structural asset `assets/003` lowers the soffit and its fixings, extending
  the backing to the unchanged room ceiling. The rear wall and skirting stay
  seated on the floor. `low_room_structure` selects this geometry in `style01`.
- Keep the original 25° plate and its supports. Both cameras move below the
  lowered soffit so that the plate and reduced clearance remain visible.

### layout03

- Stand the plate fully vertical at **90°**, retaining its
  0.62 × 0.78 × 0.025 m dimensions. Its center is `[0.60, 0, 1.21]`,
  about **0.20 m farther toward +X** than the previous 60° plate center,
  increasing its distance from the robot mounts on the left.
- The lower edge rests on the 0.90 m worktop and the upper edge reaches
  Z = 1.52 m. The wiping face points toward −X; local +X points vertically up.
- Two rear uprights rest on short horizontal feet behind the plate. All supports
  remain on the counter and leave the wiping face clear. Counter, ceiling, and
  all four mounting frames retain their layout01 positions.
- `upper` faces the complete vertical wiping surface from the front-left, with world
  +Z upright in the image. Task targets follow the vertical plate pose.

## Styles

### style01

Satin silver worktop and smooth metal cabinet, a thin dark worktop seam,
recessed graphite plinth, pale-gray ceiling, and gray
paneled walls. Neutral lighting uses reduced ambient intensity `[0.36, 0.36, 0.36]`
and six weak key lights spread over a broad area to approximate diffuse shadows.
A shadow-free fill light keeps the cabinet and supports readable. This reduces
washed-out highlights and harsh wall shadows across all three layouts while
preserving the metal materials. The standalone renderer uses the catalogue's
headlight diffuse intensity for consistent previews.
The physical layout is independent of these material choices.

The floor keeps its 0.50 m checker texture and uses `material` settings
`reflectance: 0.3`, `roughness: 0.18`, and `specular: 0.5` for a polished finish.
MuJoCo renders planar reflections and maps roughness to `shininess = 1 - roughness`.
SAPIEN applies roughness and specular settings; object reflections depend on its renderer.

Architectural semantic keys: `floor`, `counter`, and `room_structure`. Asset `assets/001` is the reference-based metal
counter, generated by `examples/workspace/build_03_counter_wiping.py`.
`assets/002` combines the rear wall, joints, skirting, ceiling slabs, backing, and
fixings into one fixed asset with material-grouped meshes and separate primitive contacts.
The layout references it as `ceiling` at the original ceiling origin, preserving all
ceiling-relative robot mounting frames. The ground remains a textured native box. The floor texture
is copied from `02_assembly_line/textures/floor_tiles.png`; all runtime resources
are local to this package. All three layouts are compatible with `style01`.

## Reproduction and validation

```bash
uv run python examples/workspace/build_03_counter_wiping.py
uv run python examples/workspace/build_03_counter_wiping_layouts.py
uv run python examples/workspace/render_03_counter_wiping.py --validate
uv run python -m tools.catalogue.render_previews --workspace 03_counter_wiping --force
uv run python examples/viewer/view_scene.py --workspace 03_counter_wiping --layout layout01 --style style01
```

The renderer discovers every composition and writes its declared cameras and a
labeled contact sheet to `runs/render/03_counter_wiping/`. `--output`
changes the destination and `--limit` restricts the composition count.
`--validate` checks schemas, composition coverage, localized meshes, matching
MJCF/URDF geometry and inertia, native MuJoCo and SAPIEN graphics loading,
the downward ceiling mount, and support of dropped probes on the exposed flat counter
in both engines. It writes `validation.json` and fails on validation errors or
an unavailable backend. No robot is constructed. Repository instructions
exclude adding test modules unless explicitly requested, so these checks are
part of the example entrypoint.

## Reference image

![Overhead mounting and workspace arrangement reference](references/counter_wiping.png)

![Updated smooth metal counter reference](references/rounded_counter.png)

The original image controls the overhead arrangement; the updated image controls
the counter's smooth cabinet, rounded corners, and recessed plinth. The explicit
dimensions above control the implementation. The package reuses the existing checker-tile
floor as requested, rather than the reference's uniform gray tile finish.

Robot mounts explicitly reference each normalized asset’s `base` root link.
