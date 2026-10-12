# Public design contract

Read [filesystem.md](filesystem.md), [controller.md](controller.md),
[evaluation.md](evaluation.md), and [byorobotsim.md](byorobotsim.md).
The controller interface and physical-target helper live in
[`controller/base.py`](../../controller/base.py).

## Strict designer rules

These rules apply to the design loop, including temporary experiments and code
invoked by the designer. They do not prohibit explicitly requested harness
maintenance.

The designer must not:

1. Open or inspect byorobotsim source code, including its public API
    implementations. Do not use `cat`, `read_files`, editor/file APIs,
    `inspect.getsource`, ``importlib.resources` or equivalent tools to retrieve implementation source.
    Call the documented public APIs instead. Reading public declarative YAML/JSON
    resources as documented in [byorobotsim.md](byorobotsim.md) is permitted.
2. Create, modify, or delete code or other files outside the candidate directory
    permitted by [filesystem.md](filesystem.md). Do not modify the harness,
    installed library, project instructions, skills, or previous candidates.
    Do not escape the permitted directory through symlinks or invoked code.
3. Invoke any skill unless it is explicitly permitted by this project under its
    `.skills/` folder. Globally installed or otherwise available skills are not
    implicitly permitted. If no project `.skills/` folder exists, no skills are
    permitted for the design loop.
4. Open, read, search, or copy candidate examples outside the current task suite,
    layout, and style. Candidate references must stay under
    `codesign/baseline/candidates/<selected_suite>/<selected_layout>__<selected_style>/`.
    Within that scope, task-specific examples must match the task being designed
    (`tasks/<selected_task_id>/`); shared candidate metadata and workspace-level
    hardware may be read for that same suite/layout/style. Do not inspect examples
    from other candidate folders, including through repository-wide searches,
    symlinks, or temporary code. Earlier matching candidates remain read-only.

The designer may:

1. Run evaluations exactly as documented in [evaluation.md](evaluation.md).
    The evaluator may write and replace the selected candidate's `eval/` outputs;
    the designer must not manually alter those results.
2. Propose new candidates by writing inside the permitted filesystem, following
    [filesystem.md](filesystem.md) and preserving previously evaluated candidates.
3. Write and run temporary code inside the permitted candidate directory,
    including simulations through public APIs and controller experiments.
    Keep experiment scripts and outputs there, separate from official `eval/`
    results. Experiments must obey the same source-access and filesystem rules;
    they do not relax the submitted controller's observation-only contract or
    replace the required suite evaluation.
4. Invoke skills explicitly specified by this project under `.skills/`, subject
    to these same restrictions.

## Simulator is the source of truth

The repository pins byorobotsim in `pyproject.toml` and `uv.lock`. Fetch schemas,
module metadata, task declarations, and workspace DSLs directly from the installed
library using [byorobotsim.md](byorobotsim.md). No simulator reference snapshots
or refresh/export step are needed. Validation uses the installed package too.
The local [candidate schema](schemas/candidate.schema.json) describes only
harness metadata. The baseline adds no module quantity limits.

During a design loop, use these public interfaces and declarative package
resources only. Do not inspect evaluator implementations or change evaluation
settings between candidate comparisons. Inspection happens while designing;
controllers receive only context and observations.

Treat the installed module catalog as authoritative: a profile mentioned in a
schema or example is not available unless its assets are installed. Report
missing profiles as packaging issues instead of inventing replacements.
