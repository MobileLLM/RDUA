---
name: write-workspace-description
description: Write a detailed SwarmAgent workspace design brief with realistic home layouts, styles, empty robot mounting regions, and generated reference images. Use when a user asks to describe or plan a workspace before simulation generation.
---

# Write Workspace Description

Produce a Markdown design brief and generated image references. This workflow plans the workspace; simulation generation is a separate task.

## Required inputs

Before planning or image generation, require:

- A workspace ID in lowercase snake_case, matching `^[a-z][a-z0-9]*(?:_[a-z0-9]+)*$`.
- An explicit list of required fixtures and objects, preserving supplied quantities, dimensions, and interactions.
- A positive integer number of layouts and a positive integer number of styles. “N layouts and styles” means N of each unless context indicates otherwise.

Ask one concise question collecting all missing or invalid required inputs, then wait. Never invent required inputs. If the ID is invalid, suggest a snake_case version and ask for confirmation or a valid replacement. If layout and style counts differ, ask how to pair the extra variants for reference images; do not silently omit variants or invent additional ones.

A rough layout idea is optional: incorporate it when supplied, otherwise brainstorm suitable arrangements. Choose plausible residential measurements for unspecified dimensions and label them as assumptions.

## Read the contract and choose output paths

Read [the workspace description contract](../generate-workspace-sim/references/workspace-description.md) completely before drafting. It is the maintained source of truth for document structure and required content; do not duplicate its template in this skill.

Use metres for dimensions and positions, radians for angles, and WXYZ for quaternions. Define a shared coordinate frame and origin for placements, regions, and cameras.

Write under the repository root:

```text
assets/workspace_reference/<workspace_id>/
    workspace-description.md
    layout01__style01.png
    layout02__style02.png
    ...
```

Use the image tool's actual file extension if different. Inspect existing contents before writing and preserve unrelated files.

## 1. Brainstorm realistic layouts and styles

Plan exactly the requested counts. Choose arrangements people could actually have in their homes, with ordinary furniture proportions, supported fixtures, circulation, and clearance for doors, drawers, seating, appliances, and maintenance. Include every required fixture and object in every layout unless the user explicitly limits an item to certain variants.

Layouts must differ meaningfully in arrangement, attachment, or access. Styles must be concrete through palettes, materials, textures, lighting, and object designs. Layouts own geometry, placement, regions, cameras, and initial articulation state. Styles own appearance and semantic-key-to-asset selections; these must preserve layout dimensions and interaction and mounting clearances.

Use numbered descriptive document IDs such as `01_left_counter` and `01_warm_oak`, explicitly mapped to image indices `layout01` and `style01`. Describe layouts and styles independently so the downstream generator can compose compatible combinations. Paired preview images do not make other combinations incompatible. Declare compatibility exceptions only for actual physical or asset constraints.

### Empty robot mounting regions

Give every layout at least one empty mounting region, named meaningfully, such as `primary_robot_mount`. It is an unoccupied patch on an existing structural surface where a robot arm can be bolted or securely attached: for example a countertop, structural wall, or table underside. Free air or an empty floor area without a specified mountable surface is insufficient.

Specify for each region:

- Supporting fixture and exact face, material, approximate thickness, and structural support assumptions.
- Position, orientation or outward normal, and usable width and depth in the surface plane.
- Unobstructed volume on the mounting side, fastener/installation access, nearby obstacles, and clearance from door and drawer sweeps.
- Nearby robot work area and interaction targets, identifying assumed reach rather than claiming verified reach without a selected robot.

Keep mounting regions empty in the plan and images: no robot, appliances, loose objects, or decor occupying them. For wall and underside mounting, reserve clearance on the correct side of the surface for the arm and base. Do not add a pedestal, shelf, or mounting plate solely for a robot. Do not assume glass, thin unsupported boards, or decorative panels are suitable structural supports. State unresolved support requirements; structural adequacy remains a design assumption until the robot and attachment are selected.

## 2. Generate reference images

Read and use the available `$imagegen` skill and image generation tool. Produce actual generated images, not prompts alone, stock photos, or programmatically drawn substitutes.

For equal counts N, generate N references, pairing `layout01__style01`, `layout02__style02`, and so on through `layoutNN__styleNN`. For unequal counts, use the pairing agreed with the user, naming each image with its actual indices. Do not generate the full Cartesian product unless requested.

Build each prompt from the planned layout and paired style: proportions, required fixtures and objects, placements, attachment relationships, initial articulation, materials, palette, lighting, and empty mounting patch with clearance. Request a realistic home interior and a view that reveals both the arrangement and mounting surface. For hidden underside mounts, choose a revealing view or add a detail image if necessary.

Save actual image outputs in the workspace reference directory using the pair filenames. Visually inspect every image for missing required objects, implausible support or proportions, blocked access, style inconsistencies, and occupied or hidden mounting regions. Correct material discrepancies through image editing or prompt refinement and inspect again. Do not silently change user requirements to match an incorrect image.

Treat images as concept references; written dimensions and geometry remain authoritative. If generation is unavailable or fails, report the specific blocker and missing images. Still write the useful brief with images clearly marked pending, but do not claim completion or present nonexistent files as completed references.

## 3. Write the detailed Markdown brief

After inspecting the images, finalize `workspace-description.md` using the linked contract's structure. Include:

- Explicit workspace ID, purpose, requested counts, required objects, shared dimensions, coordinate conventions, interaction behavior, and assumptions.
- Geometry requirements for every recognizable or interactive object: approximate dimensions, silhouette, identifying parts, contact surfaces, articulation, acceptable simplifications, and appearance-critical status where applicable.
- A full section per layout: dimensions, object placements or attachments, required regions, empty mounting surface details and clearances, articulation state, and camera intent. Do not leave later layouts described only as “similar to the first.”
- A full section per style: palette, materials, textures, lighting, and a selection or concrete asset design specification for every semantic key. Distinguish verified existing assets from assets requiring creation; do not invent existing asset paths.
- Compatibility exceptions only when needed.
- A reference-image index mapping filenames to descriptive layout/style IDs, with relative Markdown image links to actual generated files. Document important residual visual discrepancies so downstream work follows the explicit plan.

## Verify and deliver

Check every required field in the maintained contract, requested counts, required object coverage, valid snake_case ID, consistent units and IDs, explicit geometry and mounting clearances, and existing images for every agreed pairing. Ensure mounts remain empty across compatible styles.

Return links to the brief and image directory, summarize the numbers of layouts, styles, and images produced, and disclose unfinished image generation or unresolved design assumptions. Do not start simulation generation unless separately requested.
