# Agent Instructions

## Project overview

MobilizeAnything provides VLM agents and manipulation tools for robot tasks across
multiple benchmarks. The project contains several components and Git submodules:

- `benchmark/`: benchmark source code and integrations, including the
  `byorobotsim` and `libero-pro` submodules.
- `manipulation_tools/`: source code for the tool server used by the VLM agent.
  External repositories for individual tools live in `manipulation_tools/ext/`,
  including `curobo`, `GraspGenX`, and `sam3`.
- `controller/`: VLM controller and tool integration code.
- `evaluation/`: evaluation runners and configurations.
- `tests/`: tests for the main project.
- `docs/`: project documentation.

Use `uv` to manage dependencies and run Python commands in this repository, for
example `uv sync` and `uv run python ...`.

## Documentation

Write new Markdown documentation in the main repository's `docs/` directory.
This root `AGENTS.md` is the exception because it defines repository-wide agent
instructions. Keep existing Markdown files in place unless asked to move them.

## Repository and commit boundaries

- Make commits in the main MobilizeAnything repository by default.
- Make atomic commits: each commit must contain one logical change, including
  any tests or documentation needed for that change. Split unrelated changes
  into separate commits, even when they belong to the same task or file.
- Never create commits in submodule repositories except `benchmark/byorobotsim`.
- Commit changes in `benchmark/byorobotsim` to its own repository only when
  explicitly instructed to commit those changes. Record the updated submodule
  reference in the main repository when appropriate.
- Main-repository commits can record submodule references, but cannot include
  uncommitted file contents inside a submodule. If a task requires changes in
  another submodule, explain this limitation; do not commit inside it or change
  its repository structure to bypass the restriction.
- Before committing, check the repository root and staged diff. Stage only
  changes belonging to the current task and preserve unrelated user changes.

## Commit messages

Use Conventional Commits:

```text
<type>[optional scope]: <short imperative description>
```

Choose the type that describes the change:

- `feat:` adds a feature.
- `fix:` fixes a bug.
- `docs:` changes documentation only.
- `refactor:` restructures code without changing its behavior.
- `test:` adds or updates tests.
- `perf:` improves performance.
- `build:` changes build tooling or dependencies.
- `ci:` changes continuous integration workflows.
- `chore:` covers maintenance that does not fit the other types.

Use an optional scope to identify the affected component, such as
`fix(controller): handle missing camera observations` or
`docs: document repository commit rules`. For breaking changes, add `!` after the
type or scope and explain the change in a `BREAKING CHANGE:` footer.
