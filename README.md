# MobilizeAnything

Codex baseline for designing modular robots, mounting configurations, and
task-specific controllers against byorobotsim task suites.

```sh
uv sync
uv run python -m evaluation --list-suites
uv run python -m evaluation --describe-suite --suite robosuite --layout layout01 --style style01
uv run python -m evaluation --suite robosuite --layout layout01 --style style01 --candidate baseline/candidates/robosuite/layout01__style01/0001
```

The pinned byorobotsim dependency uses GitHub SSH authentication. Your SSH key
must have access to `MobileLLM/SwarmAgent`. If installation reports bad ownership
or permissions on `/etc/ssh/ssh_config.d/20-systemd-ssh-proxy.conf`, bypass the
system SSH configuration for the install:

```sh
GIT_SSH_COMMAND='ssh -F /dev/null -o BatchMode=yes -o StrictHostKeyChecking=yes' uv sync
```

Ask Codex to run the design loop; [baseline/AGENTS.md](baseline/AGENTS.md) asks for
the task suite, workspace layout, workspace style, and design mode if missing. See the [public contract](baseline/.agents/README.md)
for controller, filesystem, and evaluation details. Task-level designs have
hardware per task; workspace-level designs share hardware across tasks.

Schemas, available modules, suite membership, and cost/effort metrics come from
the pinned byorobotsim dependency. Fetch public reference data directly from the
installed library using [byorobotsim.md](baseline/.agents/byorobotsim.md).

The local baseline is instruction-governed, not a security sandbox. It evaluates
whole suites, replaces the candidate's `eval/` with the latest results, and reports
stage-specific failures. No candidate design is included by default.

Task-specific artifacts live in `tasks/<task_id>/`. Evaluation reports live
directly in `eval/<task_id>/`, alongside `eval/summary.json` and `eval/feedback.md`.

All camera RGB observations are rendered and saved as MP4 videos under
`eval/<task_id>/seed_<seed>/videos/`, at the simulation control frame rate.
