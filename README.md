# RDUA: Robot Design-and-Use Agent

This companion to the paper contains the robot co-design workflow and its simulation
benchmark.

| Path | Contents |
| --- | --- |
| `benchmark/` | BYORobotSim source, task suites, workspaces, and checked-in assets |
| `codesign/` | Experiment entry point, deployment skills and templates, simulation service, and final evaluator |
| `tests/` | Coding tests and their fixtures |
| `utils/` | Shared agent and viewer utilities |
| `docs/` | Experiment guides and example robot and mount configurations |
| `run_demo.py` | Replay a saved task controller in MuJoCo |

## Setup

Use Linux with Python 3.13 and `uv`. Run the following commands from this directory.

```sh
uv sync --locked
uv run --locked python -m codesign --help
```

Place the provided embodiment assets under `benchmark/byorobotsim/embodiments/`.
The current bundle contains `arms/franka-panda/`, `arms/armbot/`, and
`grippers/piper_hand/`. Keep that directory layout when extracting the assets.
To use a different location, set `BYOROBOTSIM_EMBODIMENTS_DIR` to the directory
containing `arms/` and `grippers/` before launching Python.

Full experiments require Bubblewrap (`bwrap`) with working unprivileged user
namespaces, a headless MuJoCo rendering backend such as EGL, and an authenticated
host Codex CLI on `PATH`. See the [authentication and session guide](docs/session.md)
for supported credentials and provider configuration. Install the optional viewer
dependencies with `uv sync --locked --extra visualization`.

## Run a demo

From the `code` directory, run a saved controller with its robot and mount in
MuJoCo. The demo uses saved experiment artifacts under
`.log/<robot-kind>/<suite>/LxxSxx/<run>/result/`.

```sh
uv run --locked python run_demo.py \
  --robot-kind modular --suite suite01-easy-1 \
  --layout layout01 --task open_door --headless
```

Omit `--headless` to watch the episode in the MuJoCo viewer. On macOS, use
`mjpython` in place of `python` when opening the viewer.

Choose `modular`, `franka`, or `adaptive-franka` for `--robot-kind`. Use
`--style` to select a workspace style other than `style01` and `--seed` to
override the saved scoring seed. Run `uv run --locked python run_demo.py --help`
to see all options.

## Run an experiment

Replace `YOUR_MODEL` with a model available through the configured provider.

```sh
uv run --locked python -m codesign \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL --robot-kind franka
```

Each invocation runs one design session and evaluates the final submission on
separate scoring seeds. By default, run artifacts go under `.log/codesign/`.
See the [experiment guide](docs/codesign.md) for robot variants, RGB-D inputs,
controller interfaces, and evaluation settings.

The tables in `codesign/result/` refer to original run artifacts. Those
artifacts are required to rerun the historical analysis.

## Open the catalogue and results

From this directory, install the visualization dependencies and start the web
interface:

```sh
uv sync --locked --extra visualization
PYTHONPATH=benchmark uv run --locked --extra visualization \
  python -m tools.catalogue --port 8080
```

Keep the server running and open [http://127.0.0.1:8080](http://127.0.0.1:8080)
in your browser. Select a workspace to explore its layouts, styles, task suites,
and scene previews. Choose **Show Robots** to view experiment results, then select
the layout, style, task suite, and sample. The result page shows the mounted robot,
recorded task videos, reward and success metrics, and session token usage and cost.
Use **Scene candidate** to inspect saved trials alongside the final design.

## Run the tests

```sh
uv run --locked python -m unittest discover -s tests -p 'test_coding_*.py'
```

The simulation tests use the embodiment assets and headless rendering. Tests
that launch isolated subprocesses also depend on Bubblewrap. The suite uses
local fixtures and test doubles for model calls.
