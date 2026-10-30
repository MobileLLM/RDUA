# Target verification results

Final catalogs: 73 tasks, 264 endpoints across suites 02–06.

Geometry checks pass for all 1,168 task/layout/style combinations (4,224 endpoint resolutions).
Physics checks cover all 264 endpoints in layout01/style01 through 132 paired interaction checks: **41 pass, 91 fail**. These results do not certify full benchmark task execution.

| Suite | Geometry scene checks | Physics interaction checks passed | Tasks with all probe checks passing |
| --- | ---: | ---: | ---: |
| workstation_assistant | 192/192 | 9/16 | 5/12 |
| pantry_assistant | 240/240 | 3/29 | 2/15 |
| wardrobe_assistant | 240/240 | 18/28 | 5/15 |
| storage_assistant | 240/240 | 11/32 | 0/15 |
| laboratory_assistant | 256/256 | 0/27 | 0/16 |

## Evidence and limits

Geometry reports: `codesign/targets/verification/geometry_all_variants.json` and `geometry_layout01_style01.json`.
Physics report: `codesign/targets/verification/physics_layout01_style01.json`.

Every physics check names its covered endpoint IDs; all catalog IDs are covered, and no check ended in an exception. Report catalog hashes match the final JSON files.

Failures include loss of grasp/contact, insufficient articulation travel, dropped objects, and unsupported or out-of-region placements. The isolated probe deliberately cannot pass an ordered bowl stack. The nominal 70 mm Piper opening is also too small for some authored object grasps; geometry validity does not imply gripper compatibility.

The probe uses force-limited fingers and follows hinge arcs. Implicit integration and finger damping prevent the unstable finger-limit violations observed in the original probe. Access fixtures are assumed open for isolated transfers. Full action sequences, appliance latching, arm motion and the benchmark stability window are not certified.

Catalogs retain `geometry_authored_unverified` status. Do not interpret the passing geometry report as successful physical task execution. See `codesign_assistant_targets.md` for reproduction commands.

Regression validation: 14 tests passed using `uv run python -m unittest
 tests.test_codesign tests.test_codesign_targets tests.test_codesign_assistant_targets
 tests.test_codesign_storage_targets`. This includes all storage variants, suite
semantics, special goal frames, alternate handle styles and a physical drawer
probe regression.
