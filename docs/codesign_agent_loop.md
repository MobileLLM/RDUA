# Codesign agent loop

The agent searches for a modular robot system that reaches every required target
with as few modules as possible. Each generation proposes three complete designs,
evaluates them sequentially in simulation, and retains the best three from the
new candidates and the previous population.

```mermaid
flowchart TD
    A["Load task, workspace, target annotations<br/>and robot / mount schemas + module catalog"]
    B["Render initial workspace images<br/>Start with an empty retained population"]
    C["Build fresh designer context<br/>Fixed specification + initial images + retained best three"]
    D["Designer: propose_designs<br/>Exactly three distinct, complete designs<br/>Robot YAML + mount YAML + target assignments"]
    E["Evaluate each design sequentially with submit<br/>Validate and assemble; recover initial pose if needed<br/>Check assignments and collision-aware endpoint IK"]
    F["Candidate pool<br/>Three new designs + up to three incumbents"]
    G["Independent critic: select_best<br/>Rank three candidate IDs and explain the comparison"]
    H["Apply objective guard and retain best three<br/>Measured quality takes priority; critic breaks ties"]
    I{"Generation budget remaining?"}
    J{"Best design passes all targets?"}
    K["Restore winner's YAML and assignments<br/>Re-evaluate with submit"]
    L{"Restored winner passes?"}
    M["finish<br/>Save successful result.json"]
    N["Report failure<br/>Preserve search records"]

    A --> B --> C --> D --> E --> F --> G --> H --> I
    I -->|Yes| C
    I -->|No| J
    J -->|Yes| K --> L
    J -->|No| N
    L -->|Yes| M
    L -->|No| N
```

**What changes between generations.** The designer can change robot architecture,
module choices and dimensions, mounting poses, robot count, and which mounted
robot handles each target. It receives the retained designs' complete YAML,
assignments, and evaluation evidence. The first generation has no incumbents;
later generations compare six candidates and keep three. Designer and critic use
separate model calls; `--critic-model` can give the critic a different model.

**How selection works.** The objective guard sorts the whole pool by the following
tuple, in descending lexicographic order:

```text
(valid, all_targets_satisfied, number_of_satisfied_targets, -module_count)
```

Validity comes first, followed by reaching all targets, reaching more targets,
and using fewer modules across mounted instances. The critic's ordering breaks
ties in that tuple. The best retained score cannot decrease, but a generation
can plateau. Even after finding a passing design, the loop uses the remaining
generation budget to search for improvements.

**What evaluation establishes.** `submit` checks schemas, assembly, mounting,
budgets, and initial collisions, attempting initial-pose recovery when needed.
It then checks exact target-to-instance assignment coverage and independent
collision-aware endpoint inverse kinematics (IK). Target checks can try multiple
authored poses and end effectors, using local IK or the optional cuRobo backend.
Feedback includes validity, target outcomes, pose errors, collision diagnostics,
module count, and image paths. These checks establish endpoint reachability;
they do not establish a collision-free trajectory, stable grasp, or physical task
completion.

**Context and recovery.** Each designer request is rebuilt from the fixed
specification, original workspace images, and current population. Discarded
generations and critic explanations remain in disk records rather than being
replayed into designer context. Malformed designer or critic decisions get at
most three attempts in total; malformed batches are never partially evaluated.
Exhausting those attempts stops the run. A candidate rejected during evaluation
can still be recorded and ranked as a failed candidate.

**Finalization and records.** `--max-turns T` evaluates `3T` proposals in a normal
run. A passing winner is submitted once more to restore and re-evaluate its saved
design before `finish`, because the last challenger evaluated may not be the
winner. `search_state.json` stores populations, evaluations, critic decisions,
guard corrections, and improvement flags; `requests.jsonl` stores model requests.
Per-revision files and viewer events preserve submission evidence. Successful
finalization writes `result.json`; a failed search retains its diagnostic records.

Implementation: [search loop and selection](../codesign/agents/client.py),
[designer specification](../codesign/agents/prompts.py),
[submission and finalization](../codesign/tools/registry.py),
[endpoint evaluation](../codesign/tools/reachability.py), and
[runner configuration](../codesign/runner.py).
See also [running the codesign agent](codesign_agent.md).
