---
name: generate-normalized-3d-object
description: Design or convert a 3D object into SwarmAgent's portable normalized asset format, with paired MuJoCo and URDF models, meshes, textures, metadata, and physics validation. Use for new assets under assets/objects/normalized/codex_gen, including Blender-authored objects.
---

# Generate Normalized 3D Object

Create a simulation-ready asset whose MuJoCo and SAPIEN representations have the same geometry, link tree, joints, scale, and physical intent. Read [references/normalized-object-format.md](references/normalized-object-format.md) before writing output.

## Establish the contract

Confirm or infer the object's stable ID, real-world dimensions, visual requirements, rigid or articulated behavior, intended root mobility, mass, contact surfaces, and any graspable or hollow features. Ask only when an unresolved choice would materially change geometry or physics.

Choose the next unused three-digit variant and write to:

```text
assets/objects/normalized/codex_gen/<object-id>/<NNN>/
```

Use `codex_gen/<object-id>/<NNN>` as the manifest ID. Never overwrite another variant unless the user explicitly asks to replace it.

## Author the geometry

Use Blender MCP when it is available and useful for interactive modeling or inspection. Keep the scene metric and Z-up, apply object transforms before export, place the origin deliberately, generate UVs where textures require them, and inspect normals and topology. The Blender MCP is an authoring option, not part of the output contract.

If Blender MCP is unavailable, use background Blender or a reproducible mesh-generation script. Keep reusable source scripts in a tracked `scripts/` or `examples/` location rather than relying only on an interactive `.blend` file. Do not claim Blender MCP validation when the tool was not available.

Model visual meshes for fidelity and separate collision geometry for stable simulation. Prefer simple convex pieces or primitives for collision, but preserve openings, drawers, handles, and other interaction-critical spaces. Avoid a single enclosing collision hull for hollow or articulated objects.

## Build both engine models

- `model.xml` must be standalone MJCF that compiles in MuJoCo.
- `model.urdf` must describe the same links, joint names, axes, limits, origins, inertials, visual geometry, and collision intent for SAPIEN.
- Use metres, kilograms, radians, and a Z-up asset frame. Keep the support face and origin consistent between engines.
- Give dynamic links positive mass and valid inertial tensors. Mark visual-only geometry non-colliding in MJCF and keep collision geometry distinct in URDF.
- Keep every mesh, material, and texture reference relative and within the asset directory. Do not reference a developer machine path or a sibling asset directory.

For imported raw models, use `assets/objects/normalize_assets.py` when its supported source workflow applies. For newly designed geometry, produce the normalized directory directly through a reproducible authoring script.

## Record metadata

Write `asset.json` in the current normalized manifest shape, including provenance and records for all visual and collision mesh instances. Add `source.json` when there is an imported source or additional provenance worth preserving. Do not omit warnings discovered during conversion.

## Verify the asset

1. Parse both XML files and verify that every referenced mesh, material, and texture exists inside the asset directory.
2. Compile `model.xml` with MuJoCo and smoke-load `model.urdf` with SAPIEN when available.
3. Compare link names, joint semantics, authored dimensions, support height, and initial pose across engines.
4. Render the object from multiple useful angles and inspect material assignment, normals, scale, ground contact, and collision alignment.
5. For a free rigid object, run a short settling check. For an articulated object, sweep every joint through its limits and check for unintended self-collision, interpenetration, and unstable inertia.
6. Report the output path, dimensions, mobility, provenance, validation commands, and any unavailable backend or authoring tool.

Do not add tests unless the user explicitly requests them.
