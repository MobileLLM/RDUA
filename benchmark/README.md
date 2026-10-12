# Benchmark evaluation

The controller runs in the repository's Python environment. BYORobotSim runs
in a separate worker; LIBERO-Pro runs in its own Python 3.10 worker. Both expose
the same observation and normalized absolute-joint action contract to
`VLMController`. The separate manipulation service remains unchanged.

## Install LIBERO-Pro

From the repository root:

```sh
git submodule update --init benchmark/libero-pro
uv venv --python 3.10 benchmark/.venv-libero-pro
uv pip install --python benchmark/.venv-libero-pro/bin/python \
    --extra-index-url https://download.pytorch.org/whl/cpu \
    -r benchmark/libero-pro-requirements.txt
```

This is a simulation-only dependency set. Torch CPU loads the benchmark's
initial-state banks; policy training packages and CUDA Torch are unnecessary.
The worker imports the checked-out submodule directly, so no editable install is
required. Its LIBERO configuration is temporary and does not modify `~/.libero`.
Keep the interpreter's virtualenv path; resolving its symlink to system Python
would discard the environment.

The submodule is the [official LIBERO-Pro repository](https://github.com/Zxy-MLlab/LIBERO-PRO),
pinned by the parent repository's gitlink. Base LIBERO tasks ship with it.
Download perturbation `bddl_files` and `init_files` from the
[official dataset](https://huggingface.co/datasets/zhouxueyang/LIBERO-Pro) to evaluate
Pro variants. Put both directories under a separate data root and pass
`"data_root": "/path/to/libero_data"` in the environment config. Missing files fail explicitly; the runner
never substitutes an unperturbed task. Use upstream suite names such as
`libero_spatial_task`, `libero_spatial_swap`, `libero_goal_lan`,
`libero_object_object`, or `libero_10_env`.

## Run

Both benchmarks use the [shared config-driven runner and protocol](../evaluation/README.md):

```sh
uv run python -m evaluation --eval-config evaluation/configs/cube_stack.yaml --model MODEL
uv run python -m evaluation --eval-config evaluation/configs/libero-pro.yaml --model MODEL
```

Initialize BYORobotSim with `git submodule update --init benchmark/byorobotsim`
and install it with `uv sync`. It is an editable dependency inside this repository.
Use `--joint-tools-only` to bypass the manipulation service; automatic
manipulation is the default. Environment settings belong directly in the config, including `data_root`, `init_state_index`, `bddl_file`, and
`init_state_file` for LIBERO-Pro perturbations. `task` accepts a name or suite index.

Controller, viewer, worker, manipulation, and logging settings are CLI flags.
The benchmark-specific CLIs have been removed.

LIBERO defaults to automatic manipulation preparation: exports the actual
compiled robot into a content-addressed URDF cache and registers it with
`--manipulation-url` (default `http://127.0.0.1:18765`). Start the service using
[its documentation](../docs/manipulation_server.md). The service needs its
existing `franka_panda` grasp assets/checkpoint. `--joint-tools-only` bypasses
export and service startup; `--manipulation-config` uses an explicit existing
configuration instead. These modes are mutually exclusive.

Automatic scenes contain fixed collision geometry only. Infinite floor planes,
free objects, the robot, and moving fixture descendants are omitted. Cylinders
and capsules are conservatively boxed, and mesh collisions use convex hulls.
`--scene /path/to/obstacles.json` overrides automatic static geometry. It is a
JSON list in the manipulation service's obstacle format. This does not supply
moving-object ground truth to the controller.

Reports identify the suite/task, seed, initial-state index, and native
`JOINT_POSITION` controller. This is a joint-space controller evaluation;
LIBERO VLA results using the usual seven-dimensional `OSC_POSE` actions use a
different low-level control setup. The benchmark's BDDL success predicate and
published reset state are retained. The runner settles for ten steps before the
controller's budget begins (`settle_steps` in the environment config). Success and time limits are
reported separately from the controller's own completion decision.

## Process boundary

`RemoteEnvironment` starts the selected `--worker-python` using a local socket
pair. A versioned JSON protocol carries numeric arrays as base64-encoded raw
bytes with explicit dtype/shape. No pickle or simulator objects cross the
boundary. The commands are initialize, step, and close; closing the socket closes the
worker. `--worker-timeout` bounds each request and failed workers are reaped.
Worker logs use normal stdout/stderr without interfering with the socket.

The worker alone imports robosuite/LIBERO. It sends the language instruction,
joint IDs/ranges, calibrated RGB-D images, and robot proprioception. Privileged
object observations are discarded. The controller returns per-robot normalized
absolute joint targets plus a logical gripper command (-1 open, +1 close).
Robosuite 1.4's `set_qpos` API applies the physical targets without repeatedly
integrating deltas. Camera extrinsics use optical axes (X right, Y down, Z
forward); RGB and depth use the matching OpenCV orientation.

## Add another embodiment or benchmark

`prepare_robot(robot=RobotDescription(...), cache_dir=...)` is the portable
preparation API:

```python
from controller.tools.manipulation import RobotDescription, prepare_robot

prepared = prepare_robot(
    robot=RobotDescription(
        registration={
            "asset_root": "/absolute/path/to/robot_assets",
            "urdf": "robot.urdf",
            "base_link": "base",
            "tool_link": "tool",
            "active_joints": ["joint1"],
            "default_joints": {"joint1": 0.0},
            "locked_joints": {"finger": 0.04},
            "gripper_id": "franka_panda",
            "tool_from_grasp": grasp_transform,
        },
        metadata={
            "joint_map": {"joint1": "benchmark_joint1"},
            "gripper_id": "franka_panda",
            "tool_from_grasp": grasp_transform,
        },
        world_from_base=base_pose,
    ),
    cache_dir="./.cache",
)
```

Poses contain `position` in metres and `quaternion_wxyz`. Registration names
refer to the URDF; `joint_map` maps active URDF joints to controller observation
and action IDs. Every movable joint must be either active or locked, with authored
rest/open defaults inside its limits. Mesh/texture references must resolve inside
`asset_root`; resolve `package://` references before calling this API. Referenced
assets are bundled and hashed by content. Placement is cached separately, so a
new mounting pose reuses physical assets. Existing BYORobotSim robot/mount YAML,
`RobotSpec`, and `CompositeRobot` inputs remain supported.

Compiled MuJoCo robots use the same `prepare_robot` API with a `MujocoRobot`
input from `controller.tools.manipulation.preparation`. Supply the model, robot
root body, tool site, active/default/locked joints, gripper metadata, world base
pose, and optional visible geometry groups. Conversion to URDF and meshes,
validation, and caching all live in that shared preparation module. It accepts
modern MuJoCo models and robosuite's legacy model wrapper.

Isolated simulator workers can call `describe_mujoco_robot(robot, directory)`
to export a portable `RobotDescription` using only NumPy/SciPy, then hand it to
the controller for `prepare_robot`. `mujoco_static_obstacles` in the same module
exports fixed collision geometry, excluding the robot, free objects, moving
fixture descendants, and infinite planes.

The API is independent of robot construction, but service capabilities are still
explicit: learned grasps support `franka_panda`, `gloria_m`, and `piper_hand`.
A new gripper needs a matching service profile and grasp-frame transform. The
included LIBERO adapter supports one fixed-base arm and PandaGripper. The shared MuJoCo
exporter supports fixed bodies and one zero-reference hinge/slide joint per body;
unsupported embodiments fail rather than silently using Panda geometry. A future
benchmark can provide its own URDF descriptor without using that exporter.

For another benchmark, implement an environment adapter that supplies the same
context, observations and step tuple, plus a `RobotDescription` for manipulation.
All benchmarks use the shared worker process protocol.
No controller or planner/actor prompt changes are required.

## Verify

```sh
uv run python -m unittest tests.test_robot_preparation tests.test_evaluation_runner \
    tests.test_benchmark_bridge
LIBERO_PYTHON="$PWD/benchmark/.venv-libero-pro/bin/python" \
    uv run python -m unittest tests.test_benchmark_bridge.LiberoIntegrationTests
```

The real simulator tests mock only model transport. They exercise the controller
loop, RGB-D, subprocess shutdown, absolute joint holds, and exported URDF forward
kinematics against MuJoCo. No model API calls or manipulation GPU service are
needed for these tests.

### Live manipulation verification

With the manipulation service running and its SAM3 / Franka grasp checkpoints
installed, run the opt-in diagnostic:

```sh
uv run python -m tests.smoke_libero_manipulation
```

This uses real LIBERO cameras and the real GPU service (no doubles). It segments
bowls with SAM3, projects depth into a point cloud, requests learned Franka grasps,
checks scene-aware IK, and executes a 2 cm upward Cartesian tool motion. It fails
unless measured endpoint error is at most 5 mm / 0.05 rad. Results, tool responses,
and images are saved under `runs/libero_manipulation_smoke/`. This checks tool
integration, not benchmark task success. For a live planner/actor episode, use
`python -m evaluation` without `--joint-tools-only` and supply model credentials.

The live check on 2026-10-12 passed all four tools, generated eight learned grasps,
and executed ten simulation steps with 3.05 mm position error and 0.00135 rad
orientation error. The model-driven `libero_spatial_task` run also executed a
scene-aware approach, descent, lift, and intermediate motions successfully.
That 180-step episode made 17 live model calls and ended at its step limit
without completing the placement task; this is tool-integration evidence, not
a successful benchmark score. Its report and full event trace are recorded
under `runs/libero_pro_live/`.
