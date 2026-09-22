# Codex baseline design loop

These instructions apply when running the design loop, not when implementing or
maintaining this harness.

## Establish the run

Before designing, ask only for missing choices:

1. Which task suite should be evaluated? Offer the names returned by
   `uv run python -m evaluation --list-suites` (directly from byorobotsim).
2. Which workspace layout (for example `layout01`)?
3. Which workspace style (for example `style01`)?
4. Which mode: `task-level` or `workspace-level`?

Do not infer any missing choice, including layout or style from CLI defaults, and
do not repeat questions already answered in the conversation. Each design loop
is scoped to one explicit task suite, layout, and style, with a fixed design mode.
Keep these choices fixed throughout the loop and its candidate comparisons; a
different suite, layout, or style starts a separate loop. A suite contains multiple
tasks and is the unit of evaluation.
Task-level permits different robot and mount designs per task. Workspace-level
requires the same robot and mount for all tasks in each declared workspace.
Controllers are always task-specific. Never switch modes during a comparison.

## Read the public contract

Read `.agents/README.md`, `filesystem.md`, `controller.md`, `evaluation.md`,
`byorobotsim.md`, the selected suite's description from the public API,
and the installed library's module catalog, robot and mount schemas, and public
workspace and task documents for the selected layout and style. Fetch these
directly using the APIs and package-resource examples in `.agents/byorobotsim.md`.
Paths here are relative to `baseline/`. Use only the documented interface; do not inspect `evaluation/`,
simulator evaluator implementations, private tests, or hidden evaluation data.
Do not import simulator/evaluator internals in controllers.

## Iterate

1. Allocate the next unused numeric directory under
   `baseline/candidates/{suite_id}/{layout}__{style}/{enumeration_id}/`
   (for example `baseline/candidates/robosuite/layout01__style01/0001/`).
   Start with `0001` within each suite/layout/style combination. Never overwrite
   a previous candidate. Work only within that new candidate directory.
2. Write `candidate.yaml` with `schema_version: '1.0'`, `suite: <suite_id>`, and
   `mode: task-level` or `mode: workspace-level`. Follow `filesystem.md` exactly.
3. Write the required `robot.yaml`, `mount.yaml`, and `tasks/<task_id>/controller.py`.
   Task-level hardware also belongs in `tasks/<task_id>/`; workspace-level hardware
   remains shared as specified in `filesystem.md`.
   Use byorobotsim's available modules only; obey connection and mount constraints.
   Write `design.md` recording the selected suite, layout, style, mode, hypothesis,
   and changes from the prior attempt.
4. From the repository root invoke the evaluation command in `evaluation.md`.
   Pass the selected `--suite`, `--layout`, and `--style` explicitly, matching the
   candidate directory. Evaluate the entire suite, not only tasks that look promising.
5. Read `eval/summary.json`, `eval/feedback.md`, and the task reports and episode
   traces directly under `eval/<task_id>/`. Each evaluation replaces that
   candidate's entire `eval/` directory. Preserve comparisons in separate candidate
   directories, include failures, and do not manually edit evaluator logs.
6. Iterate within the user's stated budget. If none was supplied, use at most
   three candidate evaluations for this invocation. Stop early if all tasks
   succeed; further cost/effort optimization requires remaining budget or a
   specific user request. Each revision goes in a new enumeration directory.
7. Report the best candidate path, suite-wide metrics, remaining failures, and
   evaluations used. Prefer success rate, then lower module cost, then
   lower mean effort (`effort_efficiency`); do not present an incomplete run as a successful result.

The registry, module catalog, schemas, evaluator, and workspace are read-only
during design. The evaluator may replace `eval/` for the selected candidate.
Do not install packages or modify these contracts to make a candidate pass.
Report missing dependencies or infrastructure failures rather than changing
evaluation rules. Local execution relies on instruction compliance, not a
security sandbox; never claim evaluator source is technically inaccessible.
