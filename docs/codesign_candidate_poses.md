# Alternative TCP targets

A target may provide `candidate_poses`, a nonempty ordered list of poses with
`position_m` and unit `quaternion_wxyz`. All candidates use the target's frame,
scene state, object state, opening, and position/orientation tolerances.
`pose` remains the nominal pose for legacy consumers; when candidates are present,
the validator uses the candidate list. Old catalogs containing only `pose` still work.
Indices in reports are zero-based; rendered C1–C3 labels are one-based.

Reachability tries candidates in order and stops at the first endpoint satisfying
both tolerances, joint limits, gripper compatibility, and collision checks.
`candidate_results` retains attempted results; `selected_candidate_index` identifies
the successful alternative, or is null when none passed. Both the local and cuRobo
backends use this rule, including design submission validation. These checks do
not certify continuous motion, stable grasps, or full task execution.

The workstation catalog contains 32 targets (including drawer-access endpoints
inside transfer tasks), each with three alternatives: 96 poses. Object candidates
rotate the approach around the jaw closing axis so the required opening stays
constant. Book, calculator, card box, and remote candidates pinch thickness instead
of an oversized horizontal span. The speaker's solid collision box has a minimum
span of approximately 84 mm, so it remains explicitly incompatible with the
70 mm Piper hand. Reducing its opening number would not create a feasible grasp.

Regenerate the catalog with `uv run python -m codesign.targets.author`.

## Validation and images

```bash
MUJOCO_GL=egl uv run python -m codesign.targets.render_candidates \
  --output codesign/targets/verification/workstation_candidates --size 800
MUJOCO_GL=egl uv run python -m codesign.targets.validate \
  --suite workstation_assistant \
  --output codesign/targets/verification/workstation_candidates/geometry.json
```

The render command produces one PNG per target, an HTML gallery, and
`validation.json`. Each PNG shows all three actual Piper meshes at their candidate
TCP poses, colored cyan/orange/purple, in the default scene cameras 1–3 side by
side. Ghost alternatives intentionally overlap. An incompatible opening is rendered
at the physical 70 mm limit and remains a failed candidate in the report.

Static endpoint screening uses each floating hand independently, ignores other
ghost hands, and rejects penetrations deeper than 1 mm. This screening does not
require a robot arm and is distinct from arm reachability. All candidate frames
and placement geometry are also checked. The report records the catalog hash,
layout, style, and seed. These results cover layout01/style01/seed 0 only.

Current screening: 21 of 32 targets have at least one compatible, clear endpoint.
The remaining 11 targets include both speaker endpoints and collisions involving
the lamp, book placement, calculator, card box, and remote. Thickness-compatible
opening does not imply support clearance: a side pinch can intersect the supporting
desk, shelf, or drawer. These failures are retained in the report.
