---
name: generate-workspace-sim
description: Generate a numbered SwarmAgent workspace simulation library from a required Markdown design brief, including reusable layouts, styles, realistic mesh-backed assets, composed workspaces, rendering, and MuJoCo/SAPIEN load tests. Use when adding a new workspace type under byorobotsim/envs/workspace.
---

# Generate Workspace Sim

Build a complete workspace library from one Markdown design brief. Work from the repository root and preserve unrelated worktree changes.

## Require the design brief

Do not start generating a workspace until the user supplies a Markdown file that identifies the workspace and fully describes its shared requirements, every layout, and every style. Read [references/workspace-description.md](references/workspace-description.md) to validate or help prepare that file.

Resolve minor omissions from repository conventions when the intended result is unambiguous. Ask for missing information only when it changes the physical scene, the required objects, or the distinction between layouts and styles.

## Read the local contracts

Before authoring files, inspect:

- `byorobotsim/envs/workspace/README.md`
- `byorobotsim/schemas/workspace.layout.schema.yaml`
- `byorobotsim/schemas/workspace.style.schema.yaml`
- `byorobotsim/schemas/workspace.schema.yaml`
- the closest numbered workspace under `byorobotsim/envs/workspace/`

Treat schemas and current loaders as authoritative if an older example disagrees. Layouts own geometry, placement, regions, cameras, and articulation state. Styles own appearance, lighting, and the normalized asset selected for each semantic `style_key`.

Before creating tests, read [references/workspace-tests.md](references/workspace-tests.md) and follow its production-loader test pattern.

## Create the library

1. Scan directories matching `byorobotsim/envs/workspace/[0-9][0-9]_*`. Select one more than the highest numeric prefix, padded to at least two digits, and create `byorobotsim/envs/workspace/<NN>_<workspace_id>/`. Do not reuse a prefix or logical workspace ID.
2. Create `layouts/`, `styles/`, `workspaces/`, and `assets/`. Preserve the Markdown brief as `README.md`, refining it only to document the implemented result and reproduction or preview commands.
3. Use the brief's workspace ID as the stable `workspace_type` in every layout and style. Enumerate layouts and styles independently in the order they appear in the brief: use `layout01`, `layout02`, ... and `style01`, `style02`, ... as the exact document IDs and filenames (`layouts/layout01.yaml`, `styles/style01.yaml`). Number each series contiguously with at least two digits. Put descriptive names in each document's `description`, not its ID or filename.
4. Inventory all semantic style keys before writing YAML. Every style must provide every key required by each layout it is intended to support.
5. Write schema-version `2.0` layout and style documents. Declare dimensions in metres, finite poses, meaningful cameras, and task-facing regions. Every robot-oriented layout must expose a real workspace surface region that allows `robot_mount`; never add a shelf, support, or mounting plate solely to hold a robot.
6. Write one schema-version `1.0` composed document in `workspaces/` for every compatible layout/style pair. Name it `layoutNN__styleNN.yaml`, for example `layout01__style01.yaml`, and use relative `../layouts/layoutNN.yaml` and `../styles/styleNN.yaml` references.
7. Add `examples/workspace/render_<NN>_<workspace_id>.py` to render the completed library, where `<NN>_<workspace_id>` exactly matches the new workspace directory name.
8. Add `tests/workspace/test_<NN>_<workspace_id>.py`. It must discover and validate the library's source documents, load every composed layout/style pair as a workspace, and load its resolved assets with native MuJoCo and SAPIEN APIs without adding a robot.

Keep generated YAML readable, stably ordered, and indented with four spaces. If a generator script materially improves reproducibility, add it near the relevant workspace examples and give every function and method a concise docstring.

## Require recognizable mesh-backed objects

Classify each semantic `style_key` before choosing assets:

- **Architectural surfaces** such as floors, walls, plain counters, simple shelves, and structural panels may use native boxes, cylinders, or other primitives when that is their real shape.
- **Recognizable objects** such as coffee machines, lamps, chairs, monitors, keyboards, appliances, tools, containers, and decor must use mesh-backed visual geometry with a believable silhouette, proportions, and category-defining features.
- **Interactive objects** must additionally model the visible parts and separate links needed for the declared interaction, with joint axes, limits, handles, openings, and contact surfaces matching the intended behavior.

For every recognizable or interactive object:

- Search the repository's normalized assets first and select by geometry and dimensions, not by name alone. Inspect the source model and a rendered preview before accepting it.
- Require at least one visual triangle mesh referenced by both `model.xml` and `model.urdf`. Primitive-only visual geometry is unacceptable. Exporting an unchanged box/cylinder assembly to an OBJ does not make it acceptable.
- Require the object to be recognizable from an untextured three-quarter silhouette. Include the large-scale features a human uses to identify and operate it. For example, a coffee machine needs an appropriate body profile plus its brew head or outlet, drip tray, controls, and reservoir or hopper when visible; a lamp needs a plausible base or mount, stem or arm, and shade or emitter.
- Use materials and textures for surface realism, labels, screens, or fabric/wood variation after the geometry is adequate. Texture detail cannot substitute for missing shape.
- Keep collision geometry simple when useful for stability and speed, but align it to the visual envelope and interaction surfaces. Collision primitives are allowed and are not evidence that the visual model is adequate.
- Record the source, dimensions, required identifying features, and any accepted approximation in `asset.json` or the workspace provenance record. Do not claim a placeholder or a renamed unrelated mesh as the requested object.

Reuse one suitable physical mesh across styles when styles differ only in materials or textures. Create separate meshes only when the brief calls for a different physical design. If no asset satisfies these requirements, invoke `$generate-normalized-3d-object`; do not fall back to a primitive assembly. Reject the workspace if an appearance-critical object remains a placeholder.

Inspect each required object at a useful scale from at least one three-quarter view before accepting the asset, then inspect it again in every layout where it appears. Check recognizable shape, dimensions, support/contact, orientation, material assignment, and visibility from the workspace camera.

## Localize 3D assets

Every 3D asset used by a style must be represented inside the workspace's `assets/` directory. Assign unique, three-digit IDs in deterministic first-use order: `001`, `002`, and so on. Style asset paths should resolve to those local directories, normally `../assets/001` from a file in `styles/`.

For an existing normalized asset:

- Require `asset.json`, `model.xml`, and `model.urdf` at the source.
- Copy the complete dependency closure, including meshes, materials, and textures, into `assets/<NNN>/`.
- Make all paths in the copied MJCF, URDF, OBJ, and MTL files resolve within that local asset directory. Do not leave absolute paths or dependencies on the original normalized tree.
- Keep the current `asset.json` fields, change `id` to a workspace-local identity, and add `source_asset` with the original normalized asset ID or repository-relative path so provenance is explicit.

When no suitable asset exists, invoke `$generate-normalized-3d-object` to create it under `assets/objects/normalized/codex_gen/`, then localize the result into the next numeric workspace asset directory using the same rules.

## Add the backend tests

The test file under `tests/workspace/` is a required generated artifact. Follow [references/workspace-tests.md](references/workspace-tests.md). The tests must:

- discover layouts, styles, and composed workspace YAML files in sorted order rather than duplicating their names in test code;
- assert that layout files and document IDs are the contiguous `layout01`, `layout02`, ... sequence and style files and document IDs are the contiguous `style01`, `style02`, ... sequence;
- schema-validate every layout, every style, and every composed document;
- prove every layout and every style participates in at least one composed document, while honoring declared compatibility exceptions;
- call `sim.core.workspace_library.load_workspace_file` for every composed document;
- never load a robot document, construct a `RobotSpec` or `CompositeRobot`, call `serialize_robot`, or add robot geometry to the test scene;
- assert that every resolved normalized asset has visual triangle-mesh references in both `model.xml` and `model.urdf`, and that every referenced mesh, material, and texture exists inside its localized asset directory;
- for every composed workspace, compile every resolved normalized `model.xml` with native MuJoCo, allocate data, and advance it by at least one step;
- for every composed workspace, load every resolved normalized `model.urdf` into a native SAPIEN scene with a render system, then advance the scene by at least one step. Use a headless scene with graphics enabled so visual meshes, materials, and textures are exercised without opening a viewer;
- close native resources in `finally` or test cleanup, with each composition and asset reported through `subTest`;
- fail when either backend or SAPIEN graphics support is unavailable. Do not skip or mock a native backend, because the test exists to certify both native asset definitions selected by every layout/style composition.

## Add the renderer

The renderer is a required deliverable, not temporary verification code. It must:

- Discover all composed YAML documents in `byorobotsim/envs/workspace/<NN>_<workspace_id>/workspaces/` in stable sorted order instead of maintaining a duplicate hard-coded layout/style matrix.
- Load each document through `sim.core.workspace_library.load_workspace_file` and render its declared main camera through the production MuJoCo serializer.
- Render every compatible layout/style variation by default and save one clearly named image per composed workspace.
- Write output by default to `runs/render/<NN>_<workspace_id>/`, creating the directory when needed.
- Generate a labeled contact sheet covering all rendered variations so scale, framing, and style differences can be compared quickly.
- Support an optional output override and a small render limit when consistent with nearby workspace examples, while keeping the no-argument behavior as the complete render.
- Use headless rendering when available, return a nonzero exit status on load or render failure, and avoid swallowing validation errors.

Follow the repository's four-space indentation and function-docstring rules. Add the exact invocation to the generated workspace `README.md`, normally:

```bash
uv run python examples/workspace/render_<NN>_<workspace_id>.py
```

## Verify the result

- Validate every layout, style, and composed workspace with `sim.core.document_validation.load_validated_document` and the matching schema.
- Load every composed document with `sim.core.workspace_library.load_workspace_file`; this also checks style-key coverage and local asset pairs.
- Without constructing a robot, compile every localized `model.xml` with MuJoCo and load every `model.urdf` plus all referenced visual and collision resources with headless SAPIEN graphics.
- Run `uv run python -m unittest discover -s tests/workspace -p 'test_<NN>_<workspace_id>.py'` and require both backend cases to pass for every composed workspace.
- Run `examples/workspace/render_<NN>_<workspace_id>.py` without a limit and confirm that it writes every variation and the contact sheet beneath `runs/render/<NN>_<workspace_id>/`. Inspect the images for framing, scale, contacts, floating or interpenetrating geometry, and required-object visibility.
- Inspect the required recognizable objects in the rendered scenes and reject objects whose silhouette, proportions, or defining functional parts do not satisfy the brief.
- Exercise articulated assets through their intended range and reject external collisions or inconsistent MuJoCo/URDF joint semantics.
- Report the generated folder, asset provenance mapping, test path, and validation commands. The generation is incomplete while either backend test is failing or unavailable.

Do not modify tasks or robot documents unless the request also puts them in scope.
