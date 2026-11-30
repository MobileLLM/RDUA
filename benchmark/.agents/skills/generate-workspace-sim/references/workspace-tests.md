# Workspace backend test contract

Create one `unittest` module at `tests/workspace/test_<NN>_<workspace_id>.py` for each generated workspace library. Use four-space indentation and give every helper and test method a concise docstring.

## Discovery and coverage

Derive the repository root from the test file and define the path to the generated library. Discover `layouts/*.yaml`, `styles/*.yaml`, and `workspaces/*.yaml` in sorted order. Fail clearly if any group is empty. Assert that layout stems and document IDs are exactly the contiguous `layout01`, `layout02`, ... series and style stems and document IDs are exactly the contiguous `style01`, `style02`, ... series; descriptions carry their human-readable names.

Validate source documents with `load_validated_document` and these schemas:

| Document | Schema |
| --- | --- |
| `layouts/*.yaml` | `workspace.layout.schema.yaml` |
| `styles/*.yaml` | `workspace.style.schema.yaml` |
| `workspaces/*.yaml` | `workspace.schema.yaml` |

Resolve each composed document's `layout` and `style` paths relative to that document. Assert that every discovered layout and style is referenced by at least one composition. Extra composed documents or references outside the generated library must fail. Compatibility exceptions are represented by absent pairs, so do not require a full Cartesian product unless the design brief says every pair is compatible.

Call `load_workspace_file` on every composition. This is the authoritative check for layout/style compatibility, semantic style-key coverage, relative asset paths, and conversion to the engine-neutral `Workspace` model.

## Workspace-only native backend load

Do not load a robot YAML, construct `RobotSpec` or `CompositeRobot`, call `serialize_robot`, use a robot task environment, or add placeholder robot geometry. These tests certify the workspace library by itself.

For each composed document, use `load_workspace_file` and collect the resolved `NormalizedObjectAsset` sources from `workspace.fixture_articulations` and `workspace.all_objects`. Key each test case by the composition path, workspace entity ID, resolved asset root, and scale so every layout/style selection remains visible in failure output. It is acceptable to cache a successful native load by `(asset root, scale)` within one test method, but do not reduce coverage to assets from only one style.

Before native loading, parse each selected asset's `model.xml` and `model.urdf`. Require at least one visual triangle-mesh reference in each format, require `asset.json` to declare non-empty visual mesh provenance, and resolve every mesh, material, and texture reference beneath the localized asset root. Reject absolute paths, escaping `..` paths, missing dependencies, and normalized assets whose visuals contain only primitives. This structural check enforces the mesh requirement; the renderer inspection remains responsible for judging whether the mesh actually resembles the requested object.

In the MuJoCo test, use native `mujoco` APIs to load every selected `model.xml`, allocate `MjData`, call `mujoco.mj_forward`, and advance at least one `mujoco.mj_step`. Loading from the file path is required so relative mesh and texture dependencies resolve as they do in production. Also compile the workspace-only MJCF produced by an existing public workspace serializer when the repository provides one. Do not route through the robot scene serializer just to gain access to workspace serialization.

In the SAPIEN test, create a native scene from `sapien.physx.PhysxCpuSystem` and `sapien.render.RenderSystem` without creating a viewer. For every selected `model.urdf`, configure a URDF loader with the resolved asset scale and fixture mobility, then use `load`; if the normalized rigid model is represented as multiple fixed actors, use `load_multiple` in the same way as the production normalized-object loader. Advance the scene at least once. Create a fresh scene per asset or remove loaded entities between cases so names and physics state cannot leak between subtests.

The SAPIEN scene must include `sapien.render.RenderSystem`. A physics-only scene does not load visual geometry and cannot certify the mesh-backed styled assets. Close or release scenes and renderer resources even when loading raises.

Use separate test methods for MuJoCo and SAPIEN so failures identify the backend. Wrap each composition and resolved asset in `self.subTest(workspace=path.stem, entity=entity_id, asset=str(asset.root))`. Do not catch native loading exceptions, skip missing packages or Vulkan support, mock native APIs, or substitute XML parsing. A generated library is complete only after every composition resolves and every selected asset loads in both native backends.

Keep the test self-contained. Do not import the renderer or generation scripts, since those may contain generation-only dependencies and do not represent the production loading path.

Run the generated module from the repository root:

```bash
uv run python -m unittest discover -s tests/workspace -p 'test_<NN>_<workspace_id>.py'
```
