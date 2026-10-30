# Simulator-backed codesign agent

See the [agent loop diagram](codesign_agent_loop.md) for the generation, evaluation,
selection, and finalization flow.

Run `uv run python -m codesign.runner --help` for configuration. Each turn is one
generation of **three distinct complete designs**, proposed together through
`propose_designs`. The runner evaluates all three sequentially using the existing
`submit` validation and collision-aware endpoint IK checks.

A separate critic model call compares the three new evaluations with the retained
best three (only three candidates exist in the first generation). It selects three
candidate IDs and explains its ranking. `--critic-model` optionally selects a
different model; otherwise the critic uses a separate client with the designer's
model. Both roles receive the specification in an explicit developer message.

Selection orders designs by validity, all-target success, number of satisfied
targets, then lowest module count. The critic resolves ties using evaluation
errors and diagnostics. An objective guard corrects critic selections that would
discard a strictly better measured design. Consequently the best retained score
cannot regress, but strict improvement every turn is not guaranteed. The first
turn establishes a baseline, not an improvement. No physical task execution is
measured by this search.

Every designer request is rebuilt from the fixed task specification, initial
workspace images, and the current three best designs with their complete YAML,
assignments, and evaluation evidence. Discarded generations and critic reasoning
are not appended to the next designer request. Malformed model decisions receive
at most three attempts per generation; partial batches are never executed.

`--max-turns` counts generations, so four turns evaluate twelve proposals. After
the final turn the runner restores and re-evaluates the best design before calling
`finish`. This extra evaluation ensures that the saved/live design is the winner,
not merely the last challenger. If no design passes or restoration fails, the run
reports failure while preserving the search records.

`search_state.json` records the current top three and every generation's proposals,
critic decision, objective-guard correction, best quality tuple, and strict
improvement flag. Full historical records stay on disk, not in model context.
`requests.jsonl` records designer and critic inputs with role, turn, and attempt;
model responses and submission results remain available in the viewer event log.
`result.json` retains the existing final evaluation contract.

Target physical verification is separate from endpoint reachability; see
[the target guide](codesign_workstation_targets.md).

## Live loop verification (2026-10-27)

The run `20261027-094934-18f02181-3331-4744-9766-94381e5fcdcc` recorded
both schemas in `instructions`, but produced empty hardware, invented module
types and incorrect assignment IDs. A live comparison with the configured
`gpt-6.1-sol` endpoint could not recover schema fields from `instructions` alone;
the same specification in a developer input message returned all fields correctly.

After fixing delivery and clarifying the prompt, this command completed:

```bash
uv run python -m codesign.runner \
  --suite workstation_assistant --task throw_cyan_cube_to_trash \
  --layout layout01 --style style01 \
  --model gpt-6.1-sol --reasoning-effort medium --max-turns 4 \
  --port 0 --exit-on-complete --output .log/codesign/debug-schema-loop-01
```

All four submissions passed both document schemas and collision-aware endpoint
reachability. The agent reduced the module count from 9 to 8 to 7, then resubmitted
the passing 7-module design on the final turn. `result.json` records
`finished: true`, revision 4. Final grasp/release position errors were 5.7 mm and
58.4 mm, within the authored 10 mm and 80 mm tolerances. All saved requests were
checked for both schemas in the developer message and a submit-only tool list.
This verifies the design/feedback loop and endpoint checks, not physical task execution.

## Three-design search verification (2026-10-27)

```bash
uv run python -m codesign.runner \
  --suite workstation_assistant --task open_top_drawer \
  --layout layout01 --style style01 \
  --model gpt-6.1-sol --reasoning-effort medium --max-turns 4 \
  --max-output-tokens 18000 --port 0 --exit-on-complete \
  --output .log/codesign/open-top-drawer-population-02
```

The completed experiment evaluated 12 proposals and made four independent critic
decisions. All designer requests had three messages: specification, initial image
observation, and current population state. The first population was empty; each
subsequent request included exactly three retained designs. No objective guard
correction was needed in this run.

| Turn | Best candidate | Endpoints reached | Modules | Strict improvement |
| --- | --- | --- | --- | --- |
| 1 | t1-d1 | 0/2 | 10 | Baseline |
| 2 | t2-d1 | 1/2 | 10 | Yes |
| 3 | t2-d1 | 1/2 | 10 | No |
| 4 | t2-d1 | 1/2 | 10 | No |

The winner reached the open-drawer endpoint (3.0 mm position error, 0.0223 rad
orientation error), but failed the closed-drawer endpoint. Turn 3's strongest
challenger also reached one endpoint but used 11 modules. The incumbent was
retained. No design passed both endpoints, so the runner exited with status 1
and did not write a successful result. This experiment shows improvement on one
transition and a plateau afterward; it does not establish superiority over the
previous loop or successful physical drawer opening.

Detailed candidates, YAML, evaluations, and critic explanations are saved in
`.log/codesign/open-top-drawer-population-02/search_state.json`. The first launch
(`open-top-drawer-population-01`) stopped before proposals because of a logging
argument collision; that issue was fixed before this experiment.
