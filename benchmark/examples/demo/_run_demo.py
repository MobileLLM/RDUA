"""Replay a copied modular benchmark design with an optional MuJoCo viewer."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from pathlib import Path
import time

from byorobotsim.controller import BaseController
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig


def run_demo(
    task: type, controller_type: type[BaseController], directory: Path,
    *, layout: str, style: str, camera: str, episode_seconds: float, default_seed: int,
) -> int:
    """Run the logged task and return its success as a process exit code."""
    parser = argparse.ArgumentParser(description=task.__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without a viewer or real-time pacing")
    parser.add_argument("--seed", type=int, default=default_seed, help=f"Episode seed (default {default_seed})")
    args = parser.parse_args()

    class ReplayController(controller_type):
        @staticmethod
        def context_metadata(env: object) -> dict:
            """Supply the scoring seed used by the copied planning controllers."""
            return {**controller_type.context_metadata(env), "episode_seed": args.seed}

    with ExitStack() as stack:
        env = task(
            robot_path={"robot": directory / "robot_1.yaml"}, mount_path=directory / "mount.yaml",
            workspace_layout=layout, workspace_style=style, workspace_seed=args.seed,
            engine="mujoco", sim_config=SimulationConfig(headless=True),
            gym_config=RobotGymnasiumConfig(
                control_timestep=0.02, max_episode_time_sec=episode_seconds, allow_privileged_obs=True,
            ),
        )
        stack.callback(env.close)
        observation, info = env.reset(seed=args.seed)
        controller = ReplayController.from_environment(env)
        viewer = None
        if not args.headless:
            import mujoco
            import mujoco.viewer

            viewer = stack.enter_context(mujoco.viewer.launch_passive(env.runtime.model, env.runtime.data))
            with viewer.lock():
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid = env.runtime.model.camera(f"scene/camera/{camera}").id
            viewer.sync()

        started = time.monotonic()
        steps = 0
        while viewer is None or viewer.is_running():
            observation, _, terminated, truncated, info = env.step(controller.control(observation))
            steps += 1
            if viewer is not None:
                viewer.sync()
                time.sleep(max(0.0, started + steps * env.control_timestep - time.monotonic()))
            if terminated or truncated:
                break

        success = bool(info.get("success", False))
        print(f"task={task.TASK_ID} success={success} steps={steps} "
              f"simulated_seconds={steps * env.control_timestep:.2f}")
        return 0 if success else 1
