# Codex baseline design loop

These instructions apply when running the design loop, not when implementing or
maintaining this harness.

## Establish the run

Before designing, ask only for missing choices:

1. Which task suite should be evaluated? Offer the names returned by
   `uv run python -m codesign.evaluation --list-suites` (directly from byorobotsim).
2. Which workspace layout (for example `layout01`)?
3. Which workspace style (for example `style01`)?
4. Which mode: `task-level` or `workspace-level`?
5. What is the maximum design budget for this loop? Ask for the maximum number
   of full-suite candidate evaluations the user is willing to run. Do not infer
   a maximum design budget.
6. How many evaluation seeds should be run for each candidate? Ask for a
   positive integer. Do not infer the seed count from CLI defaults.

Do not infer any missing choice, including layout or style from CLI defaults, and do not repeat questions already answered in the conversation. Each design loop
is scoped to one explicit task suite, layout, and style, with a fixed design mode. Keep these choices fixed throughout the loop and its candidate comparisons; a
different suite, layout, or style starts a separate loop. A suite contains multiple tasks and is the unit of evaluation.
Task-level permits different robot and mount designs per task. Workspace-level requires the same robot and mount for all tasks in each declared workspace.
Controllers are always task-specific. Never switch modes during a comparison.

## Read the public contract

Read `.agents/README.md`, `filesystem.md`, `controller.md`, `evaluation.md`, `byorobotsim.md`, the selected suite's description from the public API,
and the installed library's module catalog, robot and mount schemas, and public workspace and task documents for the selected layout and style. Fetch these
directly using the APIs and package-resource examples in `.agents/byorobotsim.md`. Paths here are relative to `codesign/baseline/`.

IMPORTANT!
Use only the documented interface; do not inspect `codesign/evaluation/`, simulator evaluator implementations, private tests, or hidden evaluation data.
Do not import simulator/evaluator internals in controllers.

## Iterate

1. Allocate the next unused numeric directory under `codesign/baseline/candidates/{suite_id}/{layout}__{style}/{enumeration_id}/`
   (for example `codesign/baseline/candidates/robosuite/layout01__style01/0001/`). Start with `0001` within each suite/layout/style combination. Never overwrite
   a previous candidate. Work only within that new candidate directory.
2. Write `candidate.yaml` with `schema_version: '1.0'`, `suite: <suite_id>`, and `mode: task-level` or `mode: workspace-level`. Follow `filesystem.md` exactly.
3. Write the required `robot.yaml`, `mount.yaml`, and `tasks/<task_id>/controller.py`.
   Task-level hardware also belongs in `tasks/<task_id>/`; workspace-level hardware remains shared as specified in `filesystem.md`.
   Use byorobotsim's available modules only; obey connection and mount constraints. Write `design.md` recording the selected suite, layout, style, mode, hypothesis,
   and changes from the prior attempt. For each task, translate the public instruction into an ordered plan of observable subgoals before writing the controller.
   Multi-step tasks must include their prerequisites (for example, approach and open a drawer, verify it is open, grasp and transport the object, place it,
   verify placement, then close the drawer). Implement task-specific control as a state machine or equivalent closed-loop policy: advance on observed subgoal
   completion, not just elapsed steps; check the current object and mechanism state before acting; and allow bounded retries or recovery when a grasp, motion,
   or contact does not produce the expected change. Use only observations and actions allowed by `controller.md`. Check that the planned path, gripper, and
   time allocation can execute the full sequence within the episode limit.
4. Before running the full-suite evaluation, experimentation is encouraged to check the validity of the robot and controller. Create an `experiment/`
   folder inside the candidate directory and put all experimentation code and artifacts there. Use the documented public interfaces and respect the same
   read-only contract restrictions as the candidate design. Do not put experimentation files in shared harness, evaluation, or simulator paths.
5. From the repository root invoke the evaluation command in `evaluation.md`. Pass the selected `--suite`, `--layout`, and `--style` explicitly, matching the
   candidate directory. Pass `--seeds` with the requested number of consecutive
   seeds, `0` through `N-1`, for every candidate. Evaluate the entire suite, not
   only tasks that look promising.
6. Read `eval/summary.json`, `eval/feedback.md`, and the task reports and episode traces directly under `eval/<task_id>/`. Each evaluation replaces that
   candidate's entire `eval/` directory. Preserve comparisons in separate candidate directories, include failures, and do not manually edit evaluator logs.
7. After **every** evaluation, write a reflection in that candidate's `design.md` before making another candidate. Review every task and seed, including
   successes, errors, and timeouts. Use the feedback, episode reports, traces, and available videos to identify the first subgoal that failed, the observed
   state before and after the attempted action, and whether the same failure repeats across tasks or seeds. Record evidence, likely cause, uncertainty,
   and the next test or change for each failure. A final `success=False` or timeout alone is not a diagnosis. Preserve successful behavior when revising
   shared hardware or controller code.

   Classify causes by the evidence:

   - **Design or mount:** target, handle, or placement region is outside the arm's reachable workspace; required approach orientation is unavailable;
     joints hit limits or lack torque; the gripper cannot span, hold, or fit around the object; mounting or links cause unavoidable collisions.
   - **Controller planning or sequencing:** a prerequisite is missing or ordered incorrectly (such as trying to place into a closed drawer); a controller
     omits a required final action; it commits to a stale target; fixed timing advances before a subgoal is achieved; it runs out of steps before the
     complete task; or it repeats an ineffective action without checking progress.
   - **Controller execution:** wrong action ID, normalization, or gripper polarity; inaccurate target pose, frame, or approach; IK or trajectory error;
     collision on an otherwise feasible path; grasp closes off target, slips, or loses the object; release or placement is unstable; mechanism contact
     does not move the handle, switch, or door as intended.
   - **Evaluation or infrastructure:** invalid artifacts, controller exceptions, or simulator timeouts. Record these separately from physical task failure.

   Use public observations and visible evidence to distinguish these causes. For example, an object staying put may mean the gripper never reached it,
   closed incorrectly, or could not grasp it; do not call it a reach failure without checking the commanded and observed motion. If evidence is
   insufficient, mark the cause uncertain and run a focused experiment inside `experiment/` using the documented public interface. For the next
   candidate, state a specific, falsifiable hypothesis and change the implicated design or controller behavior. Do not repeat the same hardware and
   open-loop controller with only arbitrary waypoint or timing tweaks when the same prerequisite fails. Recheck all affected tasks after a shared change.
8. Iterate within the user's stated maximum design budget. Stop early if all tasks succeed; further cost/effort optimization requires remaining budget or a
   specific user request. Each revision goes in a new enumeration directory.
9. Report the best candidate path, suite-wide metrics, remaining failures, and evaluations used. Prefer success rate, then lower module cost, then
   lower mean effort (`effort_efficiency`); do not present an incomplete run as a successful result.

The registry, module catalog, schemas, evaluator, and workspace are read-only during design. The evaluator may replace `eval/` for the selected candidate.
Do not install packages or modify these contracts to make a candidate pass. Report missing dependencies or infrastructure failures rather than changing
evaluation rules. Local execution relies on instruction compliance, not a security sandbox; never claim evaluator source is technically inaccessible.
