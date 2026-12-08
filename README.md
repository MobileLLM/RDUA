# RDUA · Robot Design-and-Use Agent

<i>Towards Autonomous Embodied Morphology-Control Co-Design for Modular Manipulators</i>

<p>
  <a href="https://example.com/rdua/arxiv"><img src="https://img.shields.io/badge/arXiv-Coming_soon-B31B1B" alt="arXiv (coming soon)"></a>
  <a href="https://example.com/rdua"><img src="https://img.shields.io/badge/Project-Webpage-00979D" alt="Project webpage (placeholder)"></a>
  <a href="https://example.com/rdua/demo"><img src="https://img.shields.io/badge/Demo-Videos-8877B5" alt="demo"></a>
</p>

![RDUA project demo](docs/media/rdua-film.gif)

## Overview

RDUA extends Robot Use Agent from programming a given robot to jointly designing
the robot and programming its behavior. A single agent assembles a robot arm from
interchangeable modules and writes a controller for each manipulation task in a
suite.

We demonstrate that an off-the-shelf coding agent can jointly optimize morphology
and control in code space. The agent edits YAML files that define the robot's
hardware and mounting configuration, writes Python controllers, and uses feedback
from MuJoCo trials to revise both.

## Repository layout

| Path | Contents |
| --- | --- |
| `benchmark/` | BYORobotSim (RDUA-Bench) source, task suites, workspaces, and checked-in assets |
| `codesign/` | Experiment entry point, deployment skills and templates, simulation service, and final evaluator |
| `tests/` | Coding tests and their fixtures |
| `utils/` | Shared agent and viewer utilities |
| `docs/` | Experiment guides and example robot and mount configurations |
| `run_demo.py` | Replay a saved task controller in MuJoCo |

<a id="setup"></a>

## Quick Setup

From the repository root, install the dependencies with `uv` using Python 3.13.

```sh
uv sync --locked
```

### 1. Run a demo

Replay the `open_door` task in MuJoCo using a saved modular robot and controller.
The demo looks for saved results under `.log/modular/suite01-easy-1/L01S01/`.
If you need to generate a result for this example, run step 2 first.

```sh
uv run --locked python run_demo.py \
  --robot-kind modular --suite suite01-easy-1 \
  --layout layout01 --task open_door --headless
```

Omit `--headless` to watch the episode in the MuJoCo viewer. On macOS, use `mjpython` in place of `python` when opening the viewer.

Choose `modular`, `franka`, or `adaptive-franka` for `--robot-kind`. Use `--style` to select a workspace style other than `style01` and `--seed` to override the saved scoring seed. Run `uv run --locked python run_demo.py --help` to see all options.

### 2. Run a co-design experiment

On Linux, install Bubblewrap (`bwrap`) with working unprivileged user namespaces
and make sure the authenticated Codex CLI is on `PATH`. Use a headless MuJoCo
backend such as EGL. Replace `YOUR_MODEL` with a model available through your
configured provider.

```sh
MUJOCO_GL=egl uv run --locked python -m codesign \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL --robot-kind modular \
  --output .log/modular/suite01-easy-1/L01S01/<path>
```

The command runs one design session and evaluates the final robot and controllers.
The output path puts the saved result where the demo can find it. For another run,
replace `<path>` with a new directory name. For robot variants, RGB-D inputs,
controller interfaces, and evaluation settings, see the [experiment guide](docs/codesign.md).

### 3. Open task and robot visualization

Install the visualization dependencies and start the browser-based catalogue.

```sh
uv sync --locked --extra visualization
PYTHONPATH=benchmark uv run --locked --extra visualization \
  python -m tools.catalogue --port 8080
```

Keep the server running and open the catalogue in your browser. [http://127.0.0.1:8080](http://127.0.0.1:8080)

- **Browse tasks.** Select a workspace to explore its layouts, styles, task suites,
  and scene previews.
- **Inspect robot results.** Choose **Show Robots**, then select a layout, style,
  task suite, and saved run to see the mounted robot, task videos, and scores.
  Use **Scene candidate** to inspect saved trials alongside the final design.
