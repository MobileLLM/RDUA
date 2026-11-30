# Workspace description contract

The workspace generator requires one Markdown design brief. The document may contain additional context, but it must make the following information explicit.

## Required information

- **Workspace ID:** a stable `snake_case` logical ID. It becomes `workspace_type` and the suffix of the numbered `<NN>_<workspace_id>` folder name.
- **General description:** purpose, required objects, important object behavior, approximate room or work-surface dimensions, intended robot work area, and any shared constraints.
- **Object geometry requirements:** for every recognizable or interactive object, describe its approximate dimensions, silhouette, visible identifying parts, interaction/contact surfaces, articulation when applicable, and which approximations are acceptable. Mark objects whose appearance is critical.
- **Layouts:** one detailed section per layout in order, headed `layout01`, `layout02`, and so on. The generator uses that sequence for the exact layout document IDs and filenames. Include physical arrangement, dimensions, placements or attachment relationships, required regions, robot mount surface, articulation state, and camera intent.
- **Styles:** one detailed section per style in order, headed `style01`, `style02`, and so on. The generator uses that sequence for the exact style document IDs and filenames. Include palette and material intent, semantic-key-to-asset choices, texture treatment, and lighting intent.
- **Compatibility exceptions:** any layout/style pairs that must not be generated. Omit this section when all combinations are valid.

Use metres for dimensions and positions, radians for angles, and WXYZ order for quaternions.

## Suggested template

```markdown
# Workspace: workstation_desk

## General description

- Purpose: A desk workspace for tabletop manipulation.
- Required objects: desk, three-level shelf, monitor, keyboard, drawer unit.
- Object geometry requirements:
  - `monitor` (appearance-critical): 0.62 m wide thin display with a visible bezel, rear housing, neck, and stable foot; primitive-only visuals are unacceptable.
  - `keyboard`: low-profile key deck with a distinct sloped body; individual key relief may be simplified.
  - `drawer_unit` (interactive): cabinet shell, three visible drawer fronts and handles, usable drawer interiors, and separate prismatic drawer links.
- Shared dimensions: The desktop is 0.78 m high and at least 0.80 m deep.
- Interaction: Drawers open toward the robot; the floor in front stays clear.
- Robot interface: Mount directly on the desktop, with a reachable work region nearby.

## Layouts

### layout01

- Description: Shelf on the left and monitor on the right.
- Envelope: 2.30 m wide by 0.90 m deep.
- Objects and placement:
  - `desk`: centered on the floor; desktop at 0.78 m.
  - `shelf`: attached above the left side; shelf surfaces at 1.08, 1.40, and 1.72 m.
  - `drawer_unit`: under the left side; three independent drawers.
- Regions: `primary_robot_mount`, `desk_reachable`, and one region per shelf and drawer.
- Camera: Front three-quarter view containing the full workspace with visible clearance.

### layout02

Describe every physical difference from the shared design with the same level of detail.

## Styles

### style01

- Description: Pale oak work surfaces, warm white wall, and dark metal structure.
- Semantic assets: `desk`, `shelf`, `drawer`, `monitor`, and `keyboard`.
- Textures/materials: Identify desired existing textures or describe new materials.
- Lighting: Soft neutral ambient light plus one shadow-casting key light.

### style02

Describe every asset selection, material, texture, and lighting difference.

## Compatibility exceptions

- `layout02` is incompatible with `style03` because that style lacks the required shelf asset.
```

Descriptions should specify observable geometry and interaction behavior. Avoid subjective phrases such as "modern" or "realistic" unless accompanied by concrete materials, proportions, and required details. The generator must still apply the skill's recognizable-object mesh requirements when a familiar object's conventional identifying features are unambiguous.
