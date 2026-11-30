"""Replay a saved RDUA controller in MuJoCo."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from importlib import import_module
from importlib.util import module_from_spec, spec_from_file_location
from inspect import isabstract
import json
from pathlib import Path
import random
import re
import sys
import time


CODE_ROOT = Path(__file__).resolve().parent


def find_result(args: argparse.Namespace) -> Path:
    """Find the most recent saved result containing the requested task artifacts."""
    layout = re.fullmatch(r"(?:layout|L)([0-9]{2,})", args.layout)
    style = re.fullmatch(r"style([0-9]{2,})", args.style)
    if layout is None or style is None:
        raise ValueError("Use --layout layoutNN (or LNN) and --style styleNN")
    for name in (args.suite, args.task):
        if re.fullmatch(r"[A-Za-z0-9_-]+", name) is None:
            raise ValueError("Suite and task must be single IDs")
    args.layout = f"layout{layout[1]}"
    directory = CODE_ROOT / ".log" / args.robot_kind / args.suite / f"L{layout[1]}S{style[1]}"
    available = set()
    for result in sorted(directory.glob("*/result"), reverse=True):
        if not all((result / name).is_file() for name in ("report.json", "mount.yaml")):
            continue
        if not any(result.glob("robot*.yaml")):
            continue
        if (result / "controllers" / f"{args.task}.py").is_file():
            return result
        available.update(path.stem for path in (result / "controllers").glob("*.py"))
    options = f". Available tasks: {', '.join(sorted(available))}" if available else ""
    raise ValueError(f"No saved controller for {args.task} under {directory}{options}")


def load_controller(path: Path):
    """Load the concrete policy class defined by a trusted saved controller file."""
    from byorobotsim.controller import BaseController

    spec = spec_from_file_location("submitted_controller", path)
    if spec is None or spec.loader is None:
        raise ValueError(f"Cannot import controller from {path}")
    module = module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    classes = [
        cls for cls in vars(module).values()
        if isinstance(cls, type) and issubclass(cls, BaseController)
        and cls.__module__ == spec.name and not isabstract(cls)
    ]
    if len(classes) != 1:
        raise ValueError(f"{path} must define exactly one concrete BaseController")
    return classes[0]


def run_demo(args: argparse.Namespace, result: Path) -> int:
    """Construct the saved scene and replay one episode in viewer or physics-only mode."""
    import numpy as np
    import yaml

    from byorobotsim.envs import task as task_library
    from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
    from codesign.config import CONTROL_TIMESTEP

    if args.suite not in {suite["id"] for suite in task_library.discover_suites()}:
        raise ValueError(f"Unknown benchmark suite {args.suite}")
    package = import_module(f"{task_library.__name__}.{args.suite.replace('-', '_')}")
    task_type = next((task for task in package.TASK_TYPES if task.TASK_ID == args.task), None)
    if task_type is None:
        raise ValueError(f"Unknown task {args.task} in {args.suite}")

    report = json.loads((result / "report.json").read_text(encoding="utf-8"))
    seed = args.seed if args.seed is not None else report["score_seeds"][0]
    mount = result / "mount.yaml"
    if args.robot_kind == "modular":
        robots = sorted(result.glob("robot_*.yaml"))
        instances = yaml.safe_load(mount.read_text(encoding="utf-8"))["robots"]
        keys = {instance["robot"] for instance in instances.values()}
        hardware = robots[0] if keys == {"robot"} and len(robots) == 1 else {
            path.stem: path for path in robots
        }
    else:
        hardware = result / "robot.yaml"

    print(f"Replaying {args.robot_kind}/{args.suite}/{args.layout}/{args.style}/{args.task} "
          f"with seed {seed}\nArtifacts: {result}", flush=True)
    random.seed(seed)
    np.random.seed(seed % (2**32))
    controller_type = load_controller(result / "controllers" / f"{args.task}.py")

    class ReplayController(controller_type):
        @staticmethod
        def context_metadata(env):
            """Supply the episode metadata normally added by the scoring evaluator."""
            rendering = env.workspace.rendering
            cameras = [camera.id for camera in rendering.cameras]
            return {"episode_seed": seed, "cameras": cameras,
                    "main_camera": rendering.main_camera_id or next(iter(cameras), None)}

    with ExitStack() as stack:
        env = stack.enter_context(task_type(
            robot_path=hardware, mount_path=mount, workspace_layout=args.layout,
            workspace_style=args.style, workspace_seed=seed, engine="mujoco",
            sim_config=SimulationConfig(headless=True, graphics=False),
            gym_config=RobotGymnasiumConfig(
                control_timestep=CONTROL_TIMESTEP, max_episode_time_sec=report["episode_seconds"],
                allow_privileged_obs=True,
            ),
        ))
        controller = ReplayController.from_environment(env)
        observation, info = env.reset(seed=seed)
        viewer = None
        if not args.headless:
            import mujoco
            import mujoco.viewer

            model, data = env.runtime.model, env.runtime.data
            viewer = stack.enter_context(mujoco.viewer.launch_passive(model, data))
            camera = controller.context["main_camera"]
            if camera is not None:
                with viewer.lock():
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                    viewer.cam.fixedcamid = model.camera(f"scene/camera/{camera}").id
            viewer.sync()

        start = time.monotonic()
        steps = 0
        terminated = truncated = False
        while not (terminated or truncated or info.get("success") or info.get("failure")):
            if viewer is not None and not viewer.is_running():
                print("Viewer closed. Episode stopped.")
                return 0
            action = controller.control(observation)
            if not env.action_space.contains(action):
                raise ValueError("Controller returned an action outside the environment's action space")
            observation, _, terminated, truncated, info = env.step(action)
            steps += 1
            if viewer is not None:
                viewer.sync()
                time.sleep(max(0.0, start + steps * env.control_timestep - time.monotonic()))

        success = bool(info.get("success", False))
        print(f"task={args.task} success={success} steps={steps} "
              f"simulated_seconds={steps * env.control_timestep:.2f}")
        return 0 if success else 1


def main() -> int:
    """Parse demo selections and report missing or invalid inputs at the command line."""
    parser = argparse.ArgumentParser(
        description="Replay a trusted saved RDUA controller from .log.",
        epilog="From the code folder, use uv run --locked python run_demo.py. "
               "On macOS, replace python with mjpython to open the viewer.",
    )
    parser.add_argument("--robot-kind", required=True, choices=("modular", "franka", "adaptive-franka"))
    parser.add_argument("--suite", required=True, help="Task suite ID, e.g. suite01-easy-1")
    parser.add_argument("--layout", required=True, help="Workspace layout, e.g. layout01 or L01")
    parser.add_argument("--task", required=True, help="Task ID, e.g. open_door")
    parser.add_argument("--style", default="style01", help="Workspace style (default: style01)")
    parser.add_argument("--seed", type=int, help="Override the saved scoring seed")
    parser.add_argument("--headless", action="store_true", help="Run without a viewer or real-time pacing")
    args = parser.parse_args()
    try:
        return run_demo(args, find_result(args))
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    except KeyboardInterrupt:
        print("Demo interrupted.", file=sys.stderr)
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
