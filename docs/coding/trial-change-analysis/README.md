# Trial Change Analysis

This audit follows the 180 Modular, Franka, and Adaptive Franka reports cited by [`result.md`](../../../codesign/coding/result/result.md), at its 2026-11-11 snapshot. It resolves the frozen-submission reevaluation reports to their original design reports where possible, verifies the reevaluation provenance and final artifact hashes, then reads every persisted reset request. No archived agent commands are executed.

At each reset, `request.json` contains the complete submitted robot YAML and mount YAML; the paired `result.json` contains the outcome when a result was recorded. The analysis parses YAML and compares semantic values, so formatting-only differences do not count as design changes. A reset is counted even when setup fails, consistent with the trial budget.

| Robot | Runs | Resets | Design-changing transitions | Changed / comparable transitions | Median distinct designs per run | Median resets | Final task success (macro mean) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Modular | 60 | 2,766 | 1,164 | 43.0% | 17.5 | 51.5 | 60.4% |
| Franka | 60 | 1,275 | 222 | 18.3% | 3 | 23 | 24.8% |
| Adaptive Franka | 60 | 1,998 | 505 | 26.1% | 7 | 37 | 36.2% |

The transition denominator excludes each run's first reset, which establishes its initial candidate. The macro success rate averages each cited report's task success rate equally across runs; it is descriptive and is not a causal estimate of exploration quality.

![Hardware exploration counts and their relationship to final task success](design-exploration.png)

![Hardware change fraction over the per-run trial sequence](changes-by-trial.png)

The main pattern is that Modular runs explored more hardware variants and used more resets than the two Franka conditions. Adaptive Franka lies between them for both measures. Modular also has the highest macro final success in this snapshot, but the logged data alone do not show that additional hardware changes caused that gap: the conditions differ in embodiment, tasks can differ by suite, and controller iteration is not measured here.

Hardware changes are classifiable as **design-only** at a reset: the robot or mount YAML changed. In 4 Modular, 22 Franka, and 16 Adaptive Franka runs, the frozen final hardware did not receive a reset for every task; 7, 26, and 21 runs respectively did not step-test that final design on every task (a reset can fail before the first simulation step). The final candidate hash still matches the selected frozen report in every run, and it was seen in at least one trial in 59/60 runs for each Franka condition and 60/60 Modular runs.

The requested **controller-only** and **both design and controller** categories cannot be recovered exactly from these logs. `request.json` records hardware only. The design session's `codex.jsonl` contains command history and tool output but no guaranteed controller-source snapshot per trial; final controller hashes identify only the frozen end state. Thus controller changes between resets, including controller edits paired with an unchanged design, remain unknown. This analysis deliberately does not infer controller changes from unchanged hardware. The `controller_source_change` field in `trials.csv` records that uncertainty for every reset.

The counts also show a validation cost: 431, 68, and 141 trial resets ended in setup errors for Modular, Franka, and Adaptive Franka. These are about 15.6%, 5.3%, and 7.1% of resets. The audit does not imply every failed setup was caused by a design change. All 180 source sessions completed; none used the full 100-reset cap.

## Files

- `trials.csv`: one row per accepted reset, including semantic hardware transition, task, trial outcome and provenance path.
- `runs.csv`: one row per result-table report, including final-design validation coverage and success.
- `summary.csv` / `summary.json`: aggregate counts.
- `by_budget.csv`: per robot and trial number, observed run counts and design-change fractions. `not_used` distinguishes runs that stopped before a given trial from unchanged designs.
- `design-exploration.png` and `changes-by-trial.png`: figures embedded above.

Regenerate from the repository root with:

```sh
uv run python codesign/coding/analysis/trial_changes.py
```
