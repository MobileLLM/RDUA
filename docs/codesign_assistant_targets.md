# Assistant target catalogs (suites 02–06)

Catalogs mirror the benchmark's numbered task-suite directories:

| Folder in `codesign/targets/` | Tasks |
| --- | ---: |
| `02_workstation_assistant/` | 12 |
| `03_pantry_assistant/` | 15 |
| `04_wardrobe_assistant/` | 15 |
| `05_storage_assistant/` | 15 |
| `06_laboratory_assistant/` | 16 |

`load_task_targets` accepts an optional logical `suite` argument. Existing callers
that supply only the task ID still work when the ID is unique. Verification
reports live separately in `codesign/targets/verification/`.

## Authoring

```bash
uv run python -m codesign.targets.author
uv run python -m codesign.targets.author_storage
uv run python -m codesign.targets.author_assistants
```

Authoring preserves existing per-target tolerances by target ID. Storage defaults
are 1 cm / 15° for grasps, 8 cm / 60° for bin placements, and 8 cm / 20° for rack
placements. See `docs/codesign_target_tolerances.md` for the other limits.

Pantry, wardrobe and laboratory catalogs include manipulation objects selected
by the benchmark task class, not distractors. Source and destination access
fixtures have closed/open endpoints; placement and grasp states open only the
fixtures needed for that endpoint. Pantry catalogs additionally include microwave
knob and coffee button endpoints. Closed/open endpoints can be traversed in
reverse where the benchmark requires closure. These catalogs describe endpoint
coverage, not a complete ordered action plan.

New handle frames use `interaction: handle` to resolve the selected variant's
actual handle collision geometry. `interaction: control` resolves the knob or
button. This avoids fixed offsets that become incorrect when layouts or styles
change the fixture. Catalog poses are relative to that interaction frame. Other
poses retain object-relative TCP conventions (metres, wxyz).

Special goal recipes place the hanger hook at the rod, insert test tubes upright,
keep sample-area placements clear of the rack, use the open half of the laboratory
sliding cabinet, and give the three bowls ordered stack heights. Stack heights
are initial geometry annotations; nested-bowl contact and stability still need
sequential physics execution.

## Verification

```bash
uv run python -m codesign.targets.validate --all-variants \
  --output codesign/targets/verification/geometry_all_variants.json
uv run python -m codesign.targets.verify --suite all \
  --output codesign/targets/verification/physics_layout01_style01.json
uv run python -m unittest tests.test_codesign_targets \
  tests.test_codesign_assistant_targets tests.test_codesign_storage_targets
```

Geometry validation checks registered task coverage, every target's world-frame
resolution, normalized orientations, placement footprints/support planes, hanger
hook alignment, and isolation from the live simulator state. The all-variants
run covers layouts 01–04 and styles 01–04. Gripper opening incompatibility is
reported separately: a geometrically valid endpoint may need a wider gripper.

Physics verification uses a floating Piper with force-limited fingers, implicit
integration and damped finger joints. Transfers test contact, lift, release,
containment, support and settling. Articulations follow their joint arc and
return to the initial endpoint. Every check lists both endpoint IDs it covers.
Transfers assume access fixtures open; they do not certify the complete task
sequence, arm IK, appliance latching, or the benchmark's continuous stability
window. Ordered stacks are explicitly marked unsuccessful in the isolated probe.
Failed checks stay failed; reports do not promote annotation status to verified.
Both commands return a nonzero exit status if any of their checks fail.

Reports include catalog SHA-256 hashes so edits invalidate previous evidence.
