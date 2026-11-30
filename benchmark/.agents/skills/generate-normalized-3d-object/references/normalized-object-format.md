# Normalized codex_gen object format

Each generated variant is a self-contained directory:

```text
assets/objects/normalized/codex_gen/<object-id>/<NNN>/
|-- asset.json
|-- model.xml
|-- model.urdf
|-- source.json                 optional provenance
|-- meshes/
|   |-- visual/
|   `-- collision/
`-- textures/
```

Only create subdirectories that contain files. OBJ material files may live beside their OBJ meshes; their texture references must resolve within the variant directory.

## Coordinate and physics contract

- Units are metres, kilograms, seconds, and radians.
- The asset is Z-up. Use a right-handed frame and document any non-obvious forward direction.
- For an ordinary support-seated object, center X/Y around the object and put the lowest intended support plane at Z=0.
- MuJoCo and URDF must use equivalent link names, joint names, parent-child structure, origins, axes, ranges, and inertials.
- Visual geometry must not generate contacts. Collision geometry should be watertight, stable, and no more complex than interaction fidelity requires.
- All file references must be relative, portable, and contained by the variant directory.

## asset.json

Follow the repository's current manifest fields. A rigid generated asset normally resembles:

```json
{
    "schema_version": 1,
    "id": "codex_gen/storage_bin/001",
    "source_id": "procedural/storage_bin",
    "source": "codex_gen",
    "object_name": "storage_bin",
    "index": 1,
    "source_path": "scripts/assets/codex_gen/storage_bin.py",
    "kind": "rigid",
    "units": "m",
    "up_axis": "Z",
    "root_mobility": "free",
    "mass_kg": 0.8,
    "visual_meshes": [
        {
            "file": "meshes/visual/storage_bin.obj",
            "scale": [1.0, 1.0, 1.0],
            "position_m": [0.0, 0.0, 0.0],
            "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
            "material": "bin_material"
        }
    ],
    "collision_meshes": [
        {
            "file": "meshes/collision/storage_bin_left.obj",
            "scale": [1.0, 1.0, 1.0],
            "position_m": [0.0, 0.0, 0.0],
            "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
            "material": null
        }
    ],
    "warnings": []
}
```

Use `kind: "articulated"` for a jointed object. Set `root_mobility` to `fixed` for an authored fixture and `free` for a movable object. Mesh arrays must describe every corresponding mesh instance, including transforms; primitive-only collision geometry may leave `collision_meshes` empty when the models and provenance clearly record the primitives.

For imported content, include license and immutable source provenance in `source.json` where applicable. Never write secrets, temporary download URLs, or machine-specific absolute paths into either manifest.

## Engine files

`model.xml` should contain one normalized asset model with its reusable `<asset>` declarations and body tree. `model.urdf` should contain the paired robot/link tree. Both must retain the same interaction-critical geometry even if engine-specific material or contact properties differ.

For articulated assets, record joint units in metadata when a joint is prismatic or otherwise not naturally interpreted as radians by existing workspace fields.
