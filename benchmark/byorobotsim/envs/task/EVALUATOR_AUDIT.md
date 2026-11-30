# Task evaluator audit — 2026-11-08

[中文报告](EVALUATOR_AUDIT-zh.md)

## Result and scope

Audited all **100 registered tasks in 20 suites**, covering every authored
`layout01`–`layout03` / `style01` combination. All **300 MuJoCo task/layout/style
cases passed after fixes**. An additional **282 SAPIEN cases** passed for
every supported workspace, for **582 task/engine/layout cases** overall. Catalogue discovery
reported zero errors and exactly 100 tasks / 300 compatible task scenes.

Three subagents independently rechecked workspaces 01–04, 05–07, and 08–10.
The five fixes in sections 1–5 were already present when this follow-up began;
they were preserved and verified. This pass found and fixed an additional
tilted-pad false rejection and an episode-duration accounting defect, described
in sections 6–7. Existing door edits and the chair suite's rename to
`suite05-medium-1` were preserved.

| Workspace | Suites | Tasks | MuJoCo cases | Additional SAPIEN cases |
| --- | ---: | ---: | ---: | ---: |
| 01 Door | 1 | 2 | 6 | 6 |
| 02 Assembly line | 1 | 5 | 15 | 15 |
| 03 Counter wiping | 1 | 6 | 18 | Unsupported by the current tasks |
| 04 Wall drilling | 1 | 6 | 18 | 18 |
| 05 Bar counter | 1 | 7 | 21 | 21 |
| 06 Parallel shelves | 3 | 17 | 51 | 51 |
| 07 Laboratory | 3 | 13 | 39 | 39 |
| 08 Machine tending | 3 | 15 | 45 | 45 |
| 09 Server rack | 3 | 14 | 42 | 42 |
| 10 Two chambers | 3 | 15 | 45 | 45 |
| **Total** | **20** | **100** | **300** | **282** |

## Confirmed failures and fixes

### 1. Protected wiping contact could be missed

**False acceptance:** In `wipe_all_red` and `wipe_in_order`, a broad robot face
could cover a protected blue spot or a future ordered target while all reported
MuJoCo contact vertices lay outside its disk. The evaluator inspected the
vertices and missed the contact between them.

Fixed `_multi_spot_task.py` in `suite03-easy-1` to check the convex contact
manifold of each supported robot collision geometry against protected disks.
Separate geometries are evaluated separately; supported mesh collisions follow
MuJoCo's convex hull convention. Native contact reproductions now fail correctly
on all three layouts. Valid wiping, hovering rejection, order, reset, and reward
checks also pass.

### 2. Shelf goals imposed unrequested exact positions

**False rejection:** Nine shelf tasks inherited a 45 mm goal-circle radius.
Upright, supported, released cans displaced 100 mm along their correct shelves
were rejected even though their instructions specify shelf destinations or
relative order. The radius also incorrectly restricted red and blue in the
exchange task whose only explicitly named slot belongs to green.

Affected tasks:

- `gather_cans_on_left_level_2_shelf`
- `sort_cans_across_left_shelf_levels`
- `swap_cans_across_level_2_shelves`
- `arrange_cans_on_right_level_2_shelf`
- `move_blue_can_to_right_level_1_shelf`
- `distribute_cans_across_both_racks`
- `reverse_cans_across_rack_levels`
- `sort_cans_on_opposite_rack`
- `exchange_cans_between_alternating_shelves`

Fixed the shared shelf-goal evaluator to accept safe placements anywhere on the
specified shelves. The two front-to-rear tasks explicitly compare relative
order in live shelf coordinates. The exchange task constrains only green to
the rear slot. Explicit matching marks and the physical middle pocket retain
their constraints. Off-center positives, wrong shelves/order, overhang, missing
support, robot-held objects, and misplaced green were checked across layouts
and both engines.

### 3. Half a drawer swap could happen before opening

**False acceptance:** `open_second_drawer_swap_close` accepted moving red to
the rack before opening the drawer, then opening it, moving green, and closing
it. This invalid sequence could earn reward 1 because the opening stage rejected
only an already completed two-object swap.

Fixed `suite08-easy-1/_sequence_task.py` to reject any completed required
transfer before access, including either half of the swap. The shared guard is
used by all five hard drawer workflows. The partial-swap reproducer and valid
workflows pass on every layout in MuJoCo and SAPIEN.

### 4. Cassette seating reused an interrupted timer

**False acceptance:** In the five hard two-chamber loading tasks, a cassette's
120 ms seating timer survived an interval during which the selected door was
moving. When the door became stationary again, the evaluator could immediately
advance the seating stage using the old elapsed time.

Fixed `suite10-easy-1/_sequence_task.py` to discard that timer whenever the door
fails its open-and-stationary condition. A diagnostic with a valid seating
predicate and a 150 ms moving-door interval now requires a fresh uninterrupted
timer. Native supported-loading success cases still pass on all layouts in
both engines.

### 5. Combined chamber tasks stopped validating button travel

**Invalid-state acceptance:** The ten medium/hard two-chamber tasks checked
finite, physically valid button travel only until their button prerequisites
finished. During later door/loading stages, NaN or excessively negative travel
could pass through the extra-press check without failure.

Fixed the shared sequence evaluator to keep using the full button validator
after prerequisites. NaN, infinity, negative out-of-range, and excessive positive
travel now fail; extra-press rejection remains active. These guards were checked
on every affected layout in both engines.

### 6. Tilted wiping pads could cover a spot completely and still be rejected

**False rejection:** `wipe_red_spot`, `wipe_all_red`, and `wipe_in_order` used
`distance_from_pad_axis + spot_radius` to decide whether a disk fit inside the
pad. Under tilt, the disk projects to an ellipse. The old circular bound could
reject a valid placement. A native 0.04 rad tilted-pad reproduction put the
entire spot within the 50 mm pad radius (maximum radial distance 49.9945 mm)
and axial compliance (8.8948 mm versus 9 mm), but the evaluator did not clear it.

The shared wiping evaluator now checks the actual projected ellipse together
with the complete disk's axial extent. The same predicate is used for single
and multiple spots. All 54 native tilted-contact/boundary probes passed across
the three layouts, along with 2,000 independent numerical boundary comparisons.

### 7. Episode duration counted a partial physics interval as a complete action

**Incorrect accounting:** A wiping failure can stop physics within an action.
`evaluation/runner.py` reported elapsed time as `steps * control_timestep`, so
`wipe_upper_half` on layout02 reported 50 ms after actually simulating 26 ms.

The runner now uses the final simulator time minus its reset time. Environments
without a time field retain the previous fallback. The native reproduction also
confirmed that the task failure itself was correct: the example arm contacted
the protected half at surface-local X = −55 mm, beyond the −10 mm tolerance.
This correction changes duration reporting; the failure classification remains
correct.

## Reproduction and verification

Fresh recheck evidence is saved in these ignored local artifacts:

- `runs/validation/evaluator_audit_recheck.json`: consolidated results, with an
  exact comparison confirming 582 unique validated cases match the registry.
- `runs/validation/recheck_registry_composition.json`: registry/YAML agreement,
  schema validation, and scenario composition for all 300 compatible scenes.
- `runs/validation/recheck_01_04_summary.json`: 96 cases, including the 39
  SAPIEN door, box-transfer, and drilling cases omitted from the earlier audit.
- `runs/validation/recheck_05_07_summary.json`: 222 cases; an additional 66
  laboratory placements passed 528 individual rejection probes.
- `runs/validation/recheck_08_both.json`, `recheck_09_both.json`, and
  `recheck_10_both.json`: 264 cases. `recheck_08_10_adversarial.json` records
  another 270 cassette checks in 30 cases.
- `runs/validation/recheck_runner_smoke.py` exercises the public controller and
  episode-runner path across all 300 MuJoCo scenes; all runner checks passed.
  The upper-half wiping case
  above correctly terminates with failure; the other scenes remain incomplete
  with zero reward after two hold actions.

Run from the repository root:

```sh
uv run python examples/task/validate_01_door.py --engine mujoco --layout all
uv run python examples/task/validate_01_door.py --engine sapien --layout all
uv run python examples/task/audit_02_03_evaluators.py
uv run python examples/task/validate_04_wall_drilling.py --engine mujoco --layout layout01 --output runs/validation/04_wall_drilling/layout01 --reuse-poses
uv run python examples/task/validate_04_wall_drilling.py --engine mujoco --layout layout02 --output runs/validation/04_wall_drilling/layout02 --reuse-poses
uv run python examples/task/validate_04_wall_drilling.py --engine mujoco --layout layout03 --output runs/validation/04_wall_drilling/layout03 --reuse-poses
uv run python examples/task/validate_05_bar_counter.py --engine both --output runs/validation/05_bar_counter_audit.json
uv run python examples/task/validate_06_parallel_shelves.py --engine both --output runs/validation/06_parallel_shelves_audit.json
uv run python examples/task/validate_07_laboratory.py --engine both --skip-assets --output runs/validation/07_laboratory_audit.json
uv run python examples/task/validate_08_machine_tending.py --engine mujoco --skip-assets --output runs/validation/audit_08_mujoco.json
uv run python examples/task/validate_08_machine_tending.py --engine sapien --skip-assets --output runs/validation/audit_08_sapien.json
uv run python examples/task/validate_09_server_rack.py --engine both --output runs/validation/audit_09_both.json
uv run python examples/task/validate_10_two_chambers.py --engine both --output runs/validation/audit_10_final.json
uv run python runs/validation/recheck_runner_smoke.py
```

Drilling used existing reachability witnesses from the matching layout's output
directory. Omit `--reuse-poses` to regenerate them when those ignored files are
absent. Reports under `runs/validation/` are local ignored artifacts. All listed
commands completed successfully. SAPIEN emitted a Vulkan ICD warning; its
headless physics checks passed. Changed Python files passed compile/whitespace
checks.

Required MuJoCo previews were refreshed with zero rendering errors:

| Scope | Scenes | Camera PNGs |
| --- | ---: | ---: |
| Counter wiping workspace and all six tasks, all layouts | 21 | 42 |
| Entire parallel-shelves workspace and its tasks, all layouts | 54 | 162 |
| Five hard drawer workflows, all layouts | 15 | 45 |
| Ten medium/hard chamber workflows, all layouts | 30 | 90 |
| **Total** | **120** | **339** |

The follow-up refreshed the full wiping workspace with `--force`: 21 scenes,
42 camera PNGs, zero errors (`runs/validation/recheck_03_previews.log`). The other
rows retain the earlier refresh evidence; their environments were unchanged by
this follow-up.

## Limits of the conclusion

The checks combine canonical YAML review, native scene construction and physics,
controlled placements/joint events, boundary probes, and targeted state/contact
injection. Wiping probes relocate collision geometry to exercise native contact
handling; they do not demonstrate robot reachability. The chamber timer and
invalid-state probes isolate evaluator guards with mocked predicates or state.
These are evaluator checks, not autonomous controller demonstrations. Finite
checks cannot prove the absence of every possible false positive or false
negative. Every authored layout/style combination is covered; unprovided future
layouts are outside this audit. The six wiping tasks currently support MuJoCo
only, so their 18 SAPIEN combinations are excluded.
