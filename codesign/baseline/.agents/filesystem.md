# Candidate filesystem

All design work goes under
`codesign/baseline/candidates/<suite_name>/<layout>__<style>/<enumeration_id>/`.
For example: `codesign/baseline/candidates/robosuite/layout01__style01/0001/`.
Use upstream suite names and the selected layout and style names. Use increasing
numeric IDs such as `0001`, `0002`, numbered independently within each
suite/layout/style combination. Each loop fixes all three choices and its design
mode. Never revise an evaluated candidate in place. Paths below are relative to that
candidate directory. Use this required metadata:

```yaml
schema_version: '1.0'
suite: robosuite
mode: workspace-level
```

## Task-level: independent hardware per task

```text
candidate.yaml
design.md
tasks/
    cube_lift/
        robot.yaml
        mount.yaml
        controller.py
    cube_stack/
        robot.yaml
        mount.yaml
        controller.py
eval/
```

## Workspace-level: shared hardware, separate controllers

For a suite with one workspace (the current upstream suites):

```text
candidate.yaml
design.md
robot.yaml
mount.yaml
tasks/
    cube_lift/controller.py
    cube_stack/controller.py
eval/
```

For an upstream suite spanning multiple workspace types, put shared hardware in
`workspaces/<workspace_type>/robot.yaml` and `mount.yaml` instead of the root.
Controllers remain at `tasks/<task_id>/controller.py`. All tasks assigned to a
workspace must use its one shared pair. The layout and style are fixed for the whole run.

These mode names follow the semantic definitions: task-level permits hardware
per task; workspace-level shares hardware. Do not mix layouts or add task-specific
hardware overrides in workspace-level mode. There is no fallback to upstream
example hardware if a candidate file is missing. Each mount instance must refer
to the single hardware input using `robot: robot`. Multiple mounted instances
are supported; upstream costs count all of them.

Controllers must be self-contained Python files using the standard library,
installed NumPy, and optionally the public `controller.base.BaseController` API.
The evaluator reads these artifacts directly and records their hashes; do not
edit candidate files while evaluation is running. Do not depend on sibling helper
files, candidate-local assets, current working directory, or evaluator imports. Symlinks escaping the candidate are rejected.

The evaluator replaces the entire `eval/` directory on each invocation, including
stale task and seed outputs. Each candidate holds only its latest evaluation:
`codesign/baseline/candidates/<suite_name>/<layout>__<style>/<enumeration_id>/eval/`.
The layout and style in the path must match the explicit evaluation arguments;
the evaluator does not infer these settings from directory names.

```text
eval/
    summary.json
    feedback.md
    <task_id>/summary.json
    <task_id>/seed_<seed>/
        request.json
        episode.json
        context.json
        trace.jsonl
        worker.log
        videos/<camera_id>.mp4
```

Files requiring a successful stage (for example `context.json`) may be absent
when an earlier stage failed. There are no run-ID directories, input copies, or
intermediate `tasks/` directory inside `eval/`. Do not evaluate the same candidate
concurrently. Use separate candidate directories to preserve comparisons.

Each episode records one MP4 per RGB observation camera, including workspace
and robot cameras. Camera IDs are percent-encoded when used as filenames.
The episode report maps the original IDs to video paths and frame metadata.
