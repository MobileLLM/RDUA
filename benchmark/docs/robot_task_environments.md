# Robot task environments

This document defines the repository convention for creating workspace packages, task suites, and demo ground-truth descriptions. All of these artifacts belong under `byorobotsim/envs/`.

## Editing scope

When authoring or editing a task or workspace environment, make environment
changes only inside `byorobotsim/envs/` and add an entrypoint under `examples/`.
Editing `byorobotsim/sim/` or `byorobotsim/schemas/` is strictly prohibited
without prior explicit permission from the user. If either directory needs a
change, prompt the user for permission before editing it.

## Workspace packages

Each workspace package lives at `byorobotsim/envs/workspace/NN_workspace_name/`, where
`NN` is a two-digit numeric workspace ID and `workspace_name` uses snake case.
For example, use `01_room_with_door` instead of `01-room_with_door`.

Every workspace package groups its contents into these directories:

- `assets/` for normalized workspace assets.
- `layouts/` for reusable spatial layouts.
- `styles/` for reusable visual and fixture styles.
- `workspaces/` for composed layout-style documents.
- `textures/` for package-local textures when the workspace uses them.

Name layouts `layoutNN.yaml` and styles `styleNN.yaml`, using two-digit numeric
suffixes such as `layout01.yaml` and `style01.yaml`. A composed workspace is
named `layoutNN__styleNN.yaml` and references exactly one layout and one style.

## Using coding agents to generate workspaces

The repository provides two complementary skills under `.agents/skills/`:

- `$generate-workspace-sim` generates a complete numbered workspace library
  from a design brief, including layouts, styles, every compatible composed
  workspace, localized normalized-asset snapshots, and a rendering program.
- `$generate-normalized-3d-object` generates a portable normalized object when
  the existing asset library has no suitable object. It produces paired MuJoCo
  and SAPIEN `model.xml` and `model.urdf` files; the workspace skill then
  localizes the result into the workspace package's `assets/` directory.

Supply one Markdown design brief before invoking `$generate-workspace-sim`.
The agent creates a new `byorobotsim/envs/workspace/<NN>-<workspace-id>/` package from the
brief, choosing the next available numeric prefix. Do not preemptively reuse an
existing prefix or logical workspace ID.

> The repository convention above uses underscore package names, for example
> `01_room_with_door`, while the current `$generate-workspace-sim` instructions
> use hyphens: `<NN>-<workspace-id>`. Until these conventions are unified,
> state the intended directory naming in the request and confirm that the
> generated path remains consistent with the workspace loader and existing
> packages.

### 1. Markdown workspace design brief

The design brief is required input. It may include additional context, but it
must explicitly provide:

- **Workspace ID:** a stable `snake_case` logical ID. It becomes the
  `workspace_type` used by all layouts and styles.
- **General description:** purpose, required objects, important object
  behavior, approximate room or work-surface dimensions, intended robot work
  area, and shared constraints.
- **Layouts:** one detailed section per layout with a unique numbered ID,
  physical arrangement, dimensions, placements or attachment relationships,
  required regions, robot mount frame, articulation state, and camera intent.
- **Styles:** one detailed section per style with a unique numbered ID, palette
  and material intent, semantic-key-to-asset choices, texture treatment, and
  lighting intent.
- **Compatibility exceptions:** layout/style pairs that must not be generated.
  Omit this section when all combinations are valid.

Use metres for dimensions and positions, radians for joint angles, and
`quaternion_wxyz: [w, x, y, z]` for every explicit YAML pose orientation. Keep
numeric arrays on one line. Fixture and region poses require position and orientation. For
other pose declarations, omitted orientation defaults to the identity
quaternion `[1, 0, 0, 0]`. Euler angles, axis-angle objects, and the old
`quaternion` field are rejected by the workspace schemas and loader.
Describe observable geometry and interaction behavior. Subjective
phrases such as “modern” or “realistic” need concrete materials, proportions,
and required details to be actionable.

```markdown
# Workspace: workstation_desk

## General description

- Purpose: A desk workspace for tabletop manipulation.
- Required objects: desk, three-level shelf, monitor, keyboard, drawer unit.
- Shared dimensions: The desktop is 0.78 m high and at least 0.80 m deep.
- Interaction: Drawers open toward the robot; the floor in front stays clear.
- Robot interface: Mount directly on the desktop, with a reachable work region nearby.

## Layouts

### 01_left_library

- Description: Shelf on the left and monitor on the right.
- Envelope: 2.30 m wide by 0.90 m deep.
- Objects and placement:
  - `desk`: centered on the floor; desktop at 0.78 m.
  - `shelf`: attached above the left side; shelf surfaces at 1.08, 1.40, and 1.72 m.
  - `drawer_unit`: under the left side; three independent drawers.
- Mount: `primary_robot_mount` at one exact desktop base contact center.
- Regions: `desk_reachable`, and one region per shelf and drawer.
- Camera: Front three-quarter view containing the full workspace with visible clearance.

## Styles

### 01_nordic_oak

- Description: Pale oak work surfaces, warm white wall, and dark metal structure.
- Semantic assets: `desk`, `shelf`, `drawer`, `monitor`, and `keyboard`.
- Textures/materials: Identify desired existing textures or describe new materials.
- Lighting: Soft neutral ambient light plus one shadow-casting key light.

## Compatibility exceptions

- `02_right_library` is incompatible with `03_wall_mounted_style` because that style lacks the required shelf asset.
```

The generated workspace preserves this brief as its `README.md`, augmented with
the implemented result and its preview command. It also includes a renderer
that renders every compatible composition and a contact sheet under
`runs/render/<NN>-<workspace-id>/` by default.

### 2. Reference images

Reference images are useful supporting material, but they are neither required
nor standardized input to `$generate-workspace-sim`, and they cannot replace
the Markdown design brief. Use them to convey appearance, proportional
relationships, camera framing, furniture construction, materials, and textures
that are difficult to describe in prose. Explicit Markdown requirements remain
authoritative for dimensions, objects, interactions, regions, and compatibility.

Place images at a tracked project path, such as a `references/` directory next
to the design brief. List each image's relative path and purpose in the brief,
identifying the layout, style, or object it affects and whether it is only a
visual reference. For example:

```markdown
## Reference images

- `references/desk_front.png`: reference for the desk, shelf, and camera framing of `01_left_library`; not an exact dimension source.
- `references/oak_material.jpg`: pale-oak texture and warm-white wall reference for `01_nordic_oak`.
- `references/drawer_handle.png`: drawer-handle shape reference; the handle must retain a graspable clearance.
```

Specify every measurable dimension and joint behavior in Markdown. If an image
conflicts with the brief, follow the brief. If an image exposes an unresolved
choice that would change the geometry, required objects, or the boundary between
a layout and a style, update or clarify the brief first. For an object depicted
in an image that does not exist in the asset library and whose interaction shape
matters, use `$generate-normalized-3d-object`, then localize it to the workspace
package's `assets/<NNN>/` directory.

## Task suites and ground truth

Each directory under `byorobotsim/envs/task/` is one task suite, named
`suiteNN-<difficulty>-<number>`, for example `suite06-medium-2`. `NN` is its
workspace number; difficulty is `easy`, `medium`, or `hard`; the final number
identifies a suite within that workspace. A suite uses exactly one workspace,
and a workspace can have several suites.

Each suite declares `id`, `workspace`, `workspace_type`, `difficulty`, `number`,
a human-readable `name`, and the required end-effector profile `eef_tool` in
`suite.json`. The suite schema is `byorobotsim/schemas/task.suite.schema.yaml`.
Use one installed profile string for the whole suite: `polish_pad` for counter
wiping, `driller` for wall drilling, and `parallel_gripper` for the other current
suites. Suite discovery and the catalogue reject missing, unknown, or uninstalled
profiles. Its task YAML documents must all
use that `workspace_type`. Task IDs are globally unique. Every task has a
same-stem snake-case Python module and YAML document, and belongs to that
suite's `TASK_TYPES` registry. Import a suite using underscores, for example
`byorobotsim.envs.task.suite06_medium_2`. Legacy workspace imports such as
`byorobotsim.envs.task.parallel_shelves` aggregate all its suites. Resolve paths
with an explicit suite ID when the workspace has multiple suites.

Shared private helpers and normalized object assets may remain in the first
suite. Other suites import those helpers and reference the asset paths relative
to their own YAML source; assets are not duplicated. Sequence evaluators sample
intermediate operations at every physics tick and clear their history on reset.
Each task has one Python module and one YAML ground-truth document with the
same stem; for example, `open_door.py` and `open_door.yaml`.

The YAML document is the canonical demo ground truth. It identifies the task,
the compatible workspace type, canonical and alternate task language, and the
scene scenario. The Python implementation evaluates that one task's reset,
observations, and success condition. Shared non-task behavior may live in a
private helper module whose filename begins with an underscore.

Declare articulation reset poses in `scenario.initial_states`, keyed by entity
ID. This supports both workspace fixtures and task-spawned articulated objects:

```yaml
scenario:
    objects: []
    initial_states:
        drawer_unit:
            default_joint_position: 0.0
            joint_positions:
                top_slide: upper
```

Joint positions are radians for revolute joints and metres for prismatic joints.
Values may also be `lower`, `upper`, or `farthest` (the limit farthest from zero,
choosing upper on a tie); prismatic limits include the asset scale.
`default_joint_position` sets all movable joints, then `primary_joint_position`
overrides the first joint in the instance's authored initial positions, then
`joint_positions` applies explicit named overrides. The primary selector lets
door styles use different hinge names. Unspecified joints retain their authored
defaults. Unknown entities/joints and out-of-range values fail scene composition.
Resolved poses are used for scene previews, articulated mounting surfaces, and
every engine reset; task `on_reset` hooks need no articulation state writes.
The scene browser can preview the door workspace:

```sh
uv run python examples/viewer/view_scene.py --workspace 01_door --layout layout01 --style style01
```

## Fixture poses and rigid parents

Reusable layouts declare `fixtures` with `type: box`, `type: sphere`, or
`type: mesh`. Every fixture requires `id`, `style_key`, and an explicit `pose`
containing `position_m` in metres and `quaternion_wxyz` in WXYZ order. Boxes
require positive full `size_m: [x, y, z]`; spheres require a positive `radius_m`.
Mesh fixtures select a normalized asset through their style entry's `asset`.
They can contain internal joints, initialized with `initial_joints_rad`, and
accept a positive uniform `scale` (default 1). Style values for `scale` and
`initial_joints_rad` override the corresponding fixture values.

Without `parent`, a fixture's pose is in world coordinates and its root is fixed
to the world. With `parent`, its pose is relative to that entity's root or the
specified link, and its root stays rigidly mounted to that frame throughout
simulation. `parent.entity` is required; `parent.link` is optional. Parent pose
positions are metres and are not multiplied by the parent's asset scale.

```yaml
fixtures:
- id: door
  type: mesh
  style_key: door
  pose:
    position_m: [0.0, 0.0, 0.0]
    quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
- id: door_sign
  type: box
  style_key: sign
  size_m: [0.12, 0.02, 0.08]
  parent:
    entity: door
    link: leaf
  pose:
    position_m: [0.45, -0.04, 1.5]
    quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
```

The parent must name an existing finite body or mesh entity, and a named link
must exist. Parent chains must be acyclic. Rigid mounting transfers forces and
follows moving links; it is not just an initial pose calculation. Internal
hinges and sliders remain defined inside mesh assets.

This format replaces `fixture_slots`, `type: asset`, and fixture-level `mount`,
`mount_kind`, and `interface`. There is no automatic surface alignment or seating;
author the desired pose explicitly. These changes also apply to inline resolved
workspace fixtures (which use `asset`/`appearance` instead of `style_key`).
Top-level `mounts` still declare robot base contact frames, separately from
fixture parenting and object regions.

## Geometric regions

Layouts and styles declare `regions` as named oriented boxes. Every region
requires `id`, `frame`, `position_m`, `quaternion_wxyz`, and `size_m`.
`position_m` is the center in the reference frame, in metres. The unit WXYZ
quaternion orients the region's local axes relative to that frame. `size_m`
contains full dimensions along the region's own XYZ axes, not world axes.
X and Y must be positive; Z must be nonnegative. Zero Z defines a surface,
whose local +Z is the outward normal used for object seating. Positive Z
defines a volume. There is no authored `kind` field.
Write `frame` mappings and `allows` lists on multiple lines; keep numeric arrays
on one line. The scalar `frame: world` stays on one line.

The reference frame is one of:

- `frame: world`: fixed world coordinates.
- `frame: {entity: countertop}`: coordinates relative to an entity's body/root.
- `frame: {entity: cabinet, link: drawer}`: coordinates relative to a named
  link, following that link's motion.

An entity reference must exist, and a named link must belong to that entity.
An entity named `world` is unambiguous: use `frame: {entity: world}`.
Region positions and sizes are in metres and are not multiplied by asset scale.
The reference specifies coordinates; it does not imply physical support or
require that a region fit within the referenced body's geometry.

```yaml
regions:
- id: shelf_work
  frame:
    entity: shelf
    link: base
  position_m: [0.0, 0.0, 0.32]
  quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
  size_m: [0.32, 1.48, 0.0]
  allows:
    - object_spawn
    - object_goal
- id: drawer_interior
  frame:
    entity: cabinet
    link: drawer
  position_m: [0.0, 0.0, 0.06]
  quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
  size_m: [0.40, 0.30, 0.12]
- id: floor_patch
  frame: world
  position_m: [1.0, 0.0, 0.0]
  quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
  size_m: [0.8, 0.6, 0.0]
```

Optional `allows` retains task capability labels (`object_spawn`, `object_goal`);
omitting it gives an empty set. Existing surface-placement tasks still require
zero Z; volume geometry alone does not add volume sampling or goal evaluation.
The runtime's `WorkspaceRegion.kind` is derived from Z, while `size_m` always
has three components. Surface footprint calculations use its first two values.

This replaces region-level `target`, `link_id`, `surface`, `center_m`, and
`position_uv_m`, as well as the old `frame: root` and unsupported `asset_region`
imports. Primitive box regions must explicitly author the face-center height;
it is no longer inferred from the body dimensions. Placement-level offsets
remain relative to the region axes. Robot `mounts` keep their separate format.

## Atomic robot mounts

Layouts and styles declare `mounts` separately from object `regions`. Each mount
is one exact frame at the robot's base contact center. It has no `size_m`,
`allows`, or `position_uv_m`. Positions are in metres in the target body's local
frame, or the named asset `link_id` frame; quaternion order is WXYZ. Local +Z
points outward from the support, while X/Y specify its heading.

```yaml
mounts:
- id: left_robot_mount
  target: desk_left
  link_id: base
  position_m: [0.0, 0.0, 0.75]
  quaternion_wxyz: [1.0, 0.0, 0.0, 0.0]
```

The separate robot mount document selects that frame using `mount`:

```yaml
schema_version: '1.0'
robots:
  door_robot:
    robot: robot
    mounts:
      primary:
        role: primary
        robot_face: base_yaw_joint:-z
        mount: left_robot_mount
```

The workspace mount frame defines the complete contact position and orientation.
Its red X and green Y axes define the heading along the support; its blue Z axis
points outward. Build the robot relative to its selected mounting face or named
frame. Robot bindings use the authored workspace frame directly, including on
walls and tilted supports, and do not provide an additional orientation offset.

The selected robot face center meets the mount origin, with its outward normal
opposing mount +Z. Named embodiment `robot_frame` bindings work the same way.
Primary mounts fix the robot root; secondary mounts may attach a physical robot
link to a moving workspace link. The existing root and assembly constraints still
apply. Change the workspace mount position or quaternion to adjust the baseline
placement. Per-robot region
offsets and footprint-fit checks are removed. Old `region`
bindings and regions allowing `robot_mount` must be migrated to `mounts`.
The scene viewer renders red X, green Y, and blue Z arrows with the mount ID,
following live articulated-link poses. Object spawn regions remain green patches.

## Demo setup and robots

Task robot designs live under
`byorobotsim/envs/task/<suite>/robots/L<layout_number>S<style_number>/<design_id>/`.
Layout and style numbers use at least two digits; design IDs use at least three.
For example, `robots/L01S01/001/` identifies design `001` for `layout01` / `style01`.
Each design contains `mount.yaml`, contiguous `robot_1.yaml` through `robot_n.yaml`,
`controllers/<task_id>.py`, `demo/<task_id>.mp4`, and `results.log`.
Use the exact task ID for controller and video filenames. Logs include the
recorded episode's reward, `effort_efficiency`, and `module_cost`, including
failed attempts. See the [robot design skill](../.agents/skills/robot_design/SKILL.md)
for generation, recording, and reporting requirements.

## Current packages and archive

- Active workspaces: numbered packages from `byorobotsim/envs/workspace/01_door/`
  through `byorobotsim/envs/workspace/10_two_chambers/`.
- Task suites: 20 suites under `byorobotsim/envs/task/`, containing 100 tasks.
  Workspaces 01–04 each have one easy suite; workspace 05 has one medium suite;
  workspaces 06–10 each have three.
  Saved designs remain with their owning suite in `robots/` or `franka/`.
- Previous workspace packages: `_untracked/old_tasks/workspace/`.
- Previous task suites and registry: `_untracked/old_tasks/task/`.

The archive preserves the original files locally and is ignored by Git. Legacy
setup documents and task demo entrypoints refer to the retired task suites;
use `examples/workspace/door.mount.yaml` for the new point-frame mount format.
