# Frozen submission reevaluation after MuJoCo mesh fix

Batch: `.log/codesign/coding/batches/frozen-mesh-reevaluation-20261111T045235Z/`.

Source runs: suites06–10, layout01/style01, UR5, gpt-6.1-sol, launched 2026-11-11 at 00:36 Asia/Shanghai.
Only offline evaluation was rerun; no model invocation or controller edits occurred.
Original score seed 100, 90-second episode limit, 25 fps recording and 16 scoring workers were retained.
Each complete source submission and reevaluation copy matched the original recorded SHA256 hashes.
Headless rendering used MUJOCO_GL=egl.

| Suite | Episodes rerun | Successes | Result |
| --- | ---: | ---: | --- |
| 06 | 7 | 0 | Controller errors: no collision-free posture reaches the can |
| 07 | 5 | 0 | Controller interface rejected: inherit MotionController.control and use MuJoCo planner |
| 08 | 5 | 0 | All completed 4500 steps / 90 seconds; time limit reached |
| 09 | 5 | 0 | Controller messages exceed 64 MiB protocol limit |
| 10 | 0 | — | No frozen candidate: required controller missing in original submission |

All 22 attempted episodes passed mesh setup; all 22 videos decode.
The original reports contained seven setup failures across suites07–09; none recurred.
Task success remains 0/22; removing the setup failure does not repair the submitted controllers.
Original runs were preserved. Fresh per-suite result/report.json, result/demo and private evaluation logs are stored under this batch.
The earlier batch ending 044902Z was interrupted and superseded after detecting the missing EGL setting.
