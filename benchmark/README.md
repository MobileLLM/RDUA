# BYORobotSim for RDUA-Bench

[简体中文](README-zh.md)

BYORobotSim (Build Your Own Robot) is the simulation toolkit behind RDUA-Bench.
It combines a robot design and mount configuration with a workspace layout,
visual style, and manipulation task. MuJoCo is the default physics backend.
The simulator also supports SAPIEN through its shared Gymnasium interface.

The benchmark contains 10 workspaces, 20 task suites, and 100 tasks. Each suite
belongs to one workspace and identifies its required end-effector tool. Browse
the workspaces, suite IDs, and task instructions in the [task catalogue](docs/task_catalogue.md).

## Setup

Run the examples from the RDUA repository root with Python 3.13 and `uv`.

```sh
uv sync --locked
```

The task definitions and workspace-local assets are part of the benchmark.
Extract the supplied embodiment bundle into `benchmark/byorobotsim/embodiments/`,
or set `BYOROBOTSIM_EMBODIMENTS_DIR` to the bundle's root. The bundle contains
`arms/franka-panda/`, `arms/armbot/`, and `grippers/piper_hand/`. UR5
experiments require the separate `arms/ur5-wsg/` assets.

## Run the bundled door demo

The demo uses a bundled modular robot, mount, and controller to run
`open_door` in `suite01-easy-1` with `layout01` and `style01`.

```sh
uv run --locked python benchmark/examples/demo/open_door_example.py --headless
```

Omit `--headless` to open the MuJoCo viewer. For saved experiment replays and
co-design runs, see the [RDUA quick setup](../README.md#quick-setup).

## Browse tasks and robots

```sh
uv sync --locked --extra visualization
PYTHONPATH=benchmark uv run --locked --extra visualization \
  python -m tools.catalogue --port 8080
```

Open [http://127.0.0.1:8080](http://127.0.0.1:8080) and select a workspace to
explore its layouts, styles, camera previews, and task suites. Choose
**Show Robots** to browse saved experiment results under the repository's
`.log/` directory. See the [catalogue guide](tools/catalogue/README.md).

## Repository layout

| Path | Contents |
| --- | --- |
| `byorobotsim/envs/workspace/` | Workspace layouts, styles, local assets, and previews |
| `byorobotsim/envs/task/` | Suite metadata, task scenarios, and Python task implementations |
| `byorobotsim/envs/robot/` | Robot specifications |
| `byorobotsim/schemas/` | Schemas for robot, mount, workspace, task, and suite documents |
| `byorobotsim/sim/` | Simulation core, physics engines, and Gymnasium environments |
| `evaluation/` | Tools for evaluating saved designs |
| `examples/` | Task demos and simulation utilities |
| `tools/` | Catalogue, robot editor, and URDF export tools |

## Develop with BYORobotSim

The RDUA environment already installs BYORobotSim from `benchmark/`. To use
it in another project, install the local package from that project.

```sh
uv add --editable /path/to/RDUA/benchmark
```

- [Task and environment authoring](docs/robot_task_environments.md) explains how to
  author workspaces and task suites.
- [Simulator reference](byorobotsim/sim/README.md) documents the simulation
  data model, physics engines, and runtime API.
- [Robot editor](tools/robot_editor/README.md) describes how to assemble
  modular robots.
- [Evaluation tools](evaluation/README.md) document how to score saved designs.
