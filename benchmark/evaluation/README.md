# Controller evaluation

`evaluation/runner.py` contains the single ground-truth episode loop:
`run_episode(env, controller, ...)`. Pass an existing simulation and a prepared
`BaseController` instance. The runner resets the environment, calls
`controller.control(obs)` followed by `env.step(action)` once per control
interval, validates actions, and returns measured episode results.

Environment selection, configuration, controller construction, and cleanup
belong to the caller. The runner contains no task-specific launcher, planning
backend selection, or scene exporter. The command-line entrypoint selects the
requested setup and delegates every episode to this same function.

## Python API

```python
from byorobotsim.envs.task.door import OpenDoorTask
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
from evaluation import run_episode
from evaluation.catalogue import load_controller

design = "byorobotsim/envs/task/01_door/robots/L01S01/001"
OpenDoorController = load_controller(f"{design}/controllers/open_door.py:OpenDoorController")

with OpenDoorTask(
    robot_path=f"{design}/robot_1.yaml",
    mount_path=f"{design}/mount.yaml",
    workspace_layout="layout01", workspace_style="style01", engine="mujoco",
    sim_config=SimulationConfig(headless=True, graphics=False),
    gym_config=RobotGymnasiumConfig(
        control_timestep=0.02, max_episode_time_sec=60.0, allow_privileged_obs=True,
    ),
) as env:
    controller = OpenDoorController.from_environment(env)
    result = run_episode(env, controller, seed=0)
    print(result["success"], result["steps"], result["final_info"])
```

Create a fresh controller for every episode. Controllers may also be constructed
directly with their static context: `OpenDoorController(context)`.
`BaseController.from_environment(env)` is an optional setup helper that copies
action specifications, joint IDs, task identity, and timing. For the bundled
reference controllers, their MuJoCo backend also exports static geometry and
compiles an independent planning model. This preparation belongs to
`byorobotsim/controller/`; the prepared controller retains no live environment
or runtime. Changing world state comes from observations in `control(obs)`.
Reference policies require `absolute_joint` actions and
`allow_privileged_obs=True`.

The caller owns the environment. Every evaluation episode is capped at 60
simulated seconds, including environments with longer or unlimited episodes.
The runner executes at most `floor(60 / control_timestep)` complete control
intervals and reports truncation when the time budget is exhausted. Shorter
environment limits still apply, and `max_steps` can shorten the episode further.
An optional
`on_step(env, obs, info)` callback receives reset and post-step states for
recording or diagnostics outside the controller. Each callback must manage its
own recording resources and sample frames according to simulation time.

Results contain success, failure, reward, control steps, simulated seconds,
termination/truncation flags, stop reason, peak joint effort, and `final_info`.
Controller exceptions and invalid actions produce `controller_error` results.
Success, failure, environment termination/truncation, or the step cap stops the
loop. `final_info` retains task metrics including `effort_efficiency` and
`module_cost` when available.

## Metrics

For an episode with `T` completed control steps and `J` robot joints, the
reported values can be read with these simple formulas:

| Metric | Formula | Meaning |
| --- | --- | --- |
| Success | `1` if the task succeeds, otherwise `0` | Whether the task's success condition was reached. |
| Episode reward | `R = sum(r_t, t = 1..T)` | Sum of the task rewards returned at each control step. |
| Effort (`effort_efficiency`) | `E = (1 / T) * sum(abs(tau[j,t]), j = 1..J, t = 1..T)` | Mean total absolute joint effort per control step. Lower means less measured effort for the recorded episode; this value is not normalized by task progress or duration. It is `0` when no step completed. |
| Module cost | `C = sum(cost(module_i), i = 1..M)` | Sum of configured costs for arm and tool modules and motorized joints. It is a design cost, not a money amount or measured runtime expense. |

Here `r_t` is the task reward at step `t`, and `tau[j,t]` is the measured
effort of joint `j` after that step. `module_cost` uses the repository's
configured cost table, including joint cost keyed by rated torque. Compare
effort alongside success and reward: an unsuccessful short episode can have a
small effort value simply because it stopped early.

The previous `evaluate`, `create_environment`, and `controller_context` helpers
have been removed. Construct the environment directly, prepare the controller,
and call `run_episode` as shown above.

## Controller structure

Layout01 task controllers subclass `MotionController` and override `program()`
to yield motion commands. Their constructors call
`super().__init__(context, planner, feedback=...)` to initialize shared execution
state. Inherited `control(obs)` synchronizes the planner and initializes
`self.targets` before calling and advancing `program()` for the first time.
Commands are called directly on `self`; no policy wrapper or forwarding
`control()` method is needed. `self.dt` provides the control timestep, and
`self.targets` stores current joint targets, so geometry helpers need distinct
names such as `door_targets()`.

`MotionController` executes standard `move_to`, `move_joints`, `open`, `close`,
`hold`, `settle`, and single-tick `track` commands. It uses the configured control
timestep for durations, tracks physical joint targets, and returns one normalized
action per observation. Completing a program holds its final targets; only the
environment decides success. The only episode loop remains `run_episode`.

Use `settle` to hold the current arm targets and gripper state until every
configured arm joint's position error and speed stay strictly below their
tolerances for the specified duration:

```python
yield self.settle(
    position_tolerance=0.015, velocity_tolerance=0.03,
    stable_seconds=0.3, timeout_seconds=5.0,
)
```

A violation resets the stable-time counter. Tolerances must be finite and
positive: scalars apply to all configured joints, while
mappings must specify every configured joint. Angular units are radians and
radians/second; linear units are metres and metres/second. The optional timeout
raises `TimeoutError`, reported as `controller_error` by the episode runner;
`timeout_seconds=None` (the default) waits without a time limit. Durations use
control intervals, rounding a timeout up to the next complete interval.

The backend implements `Planner`: observation synchronization, forward and
inverse kinematics, collision checks, joint paths, and gravity compensation on
private state. `joint_positions()` and `joint_velocities()` expose the configured
arm measurements in physical units. Backend modules contain no task names or
task sequences. Task controllers copy their own static parameters through
`context_metadata`.

Task suites share helpers only where operations are reused: `_planning.py`
calculates contact constraints and routes; `_motion.py` produces motion commands
for reusable operations. For example, shelf controllers explicitly prepare a
transfer, pick up, carry, and place. These helpers do not own a program, run an
episode, or select a task. `_reference.py` provides their shared geometry and
observation access. Layout02–04 retain their existing strategies through
`_legacy.py` adapters and have not received new task programs.

The nine existing drilling controller files retain their original single-hole
task IDs. The current drilling environments expose five different tasks and a
sequence of hole frames; their task mapping and observation contract still need
a separate migration. Use an explicit `--suite` for the other suites until then.

## Command line

Run commands from the repository root:

```sh
uv run python -m evaluation --list
uv run python -m evaluation --suite door --task open_door --output runs/evaluation/open_door.json
uv run python -m evaluation --suite assembly_line --seed 0 1 --output runs/evaluation/assembly.json
uv run python -m evaluation --output runs/evaluation/all.json
```

Omitting `--task` runs every authored controller in the selected suite. Omitting
both suite and task runs all controllers for the selected layout, style, and
design. `--layout`, `--style`, and `--design` default to `layout01`, `style01`,
and `001`. `--robot`, `--mount`, `--controller path.py:Class` (or `module:Class`),
`--engine`, and `--config` override the selected setup. A JSON configuration
contains `env_config`, `sim_config`, and `gym_config` mappings whose values
override command defaults. `--max-steps` can shorten each episode. All suites
default to 60-second episodes with 0.02-second control intervals (3,000 steps).
Configuration can change the control interval or shorten the episode time limit;
longer or unlimited time limits are capped at 60 seconds.

The command creates a fresh controller for each seed and retains unsuccessful
results. JSON output is refreshed after each task, and any unsuccessful episode
makes the process exit with status 1. All tasks, including drilling, use this
entrypoint. Do not add standalone launchers inside task controller files.

Each controller file defines one concrete `BaseController` subclass, such as
`XController(MotionController)`, with a matching task ID. Discovery accepts
indirect subclasses and excludes abstract classes.
`evaluation.catalogue.load_controller` accepts `path.py:Class` or `module:Class`,
including files in numeric design directories. Actions are
keyed by robot ID and follow `context["actions"][robot_id]["ids"]` ordering.
`BaseController.joint_targets_to_action(targets, grippers={"gripper": closure})`
converts physical joint targets and gripper closure fractions to normalized
absolute actions.
