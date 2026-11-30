# RDUA repository instructions

- Run commands from the supplement root and use `uv` with Python 3.13.
- Use `uv sync --locked` to install the environment. When changing dependencies,
  update `pyproject.toml` and regenerate `uv.lock` together.
- Run the coding suite with
  `uv run --locked python -m unittest discover -s tests -p 'test_coding_*.py'`.
- Keep experiment code in `codesign/`, shared utilities in `utils/`, and
  coding test fixtures in `tests/fixtures/codesign/`. Keep documentation and
  example YAMLs in `docs/`. Keep deployment skills and their prompt templates
  in `codesign/.skills/`. The runner and tests load the templates and examples
  by repository-relative path.
- Treat `benchmark/` as vendored source. Follow its local
  `AGENTS.md` for changes there.
- Store generated runs, virtual environments, and credentials locally.
