"""Open suite01-easy-1's door in layout01/style01 with one modular robot.

Run from the supplement root with Python 3.13 and the locked environment.

    uv run --locked python benchmark/examples/demo/open_door_example.py

Use --headless to check the episode without opening the real-time MuJoCo viewer.
The copied design is specific to layout01/style01 and defaults to scoring seed 100.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from pathlib import Path
import time

from byorobotsim.envs.task import OpenDoorTask
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

from example_door.open_door_controller import DoorController


def main() -> int:
    """Load the copied design and run its observation-driven controller to completion."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without a viewer or real-time pacing")
    parser.add_argument("--seed", type=int, default=100, help="Episode seed (default 100)")
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent / "example_door"

    with ExitStack() as stack:
        env = OpenDoorTask(
            robot_path={"robot": directory / "robot_1.yaml"}, mount_path=directory / "mount.yaml",
            workspace_layout="layout01", workspace_style="style01", workspace_seed=args.seed,
            engine="mujoco", sim_config=SimulationConfig(headless=True),
            gym_config=RobotGymnasiumConfig(
                control_timestep=0.02, max_episode_time_sec=30.0, allow_privileged_obs=True,
            ),
        )
        stack.callback(env.close)
        observation, info = env.reset(seed=args.seed)
        controller = DoorController.from_environment(env)
        viewer = None
        if not args.headless:
            import mujoco
            import mujoco.viewer

            viewer = stack.enter_context(mujoco.viewer.launch_passive(env.runtime.model, env.runtime.data))
            with viewer.lock():
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid = env.runtime.model.camera("scene/camera/main").id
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
        print(f"success={success} steps={steps} simulated_seconds={steps * env.control_timestep:.2f} "
              f"door_open_percent={info['door_open_percent']:.2f}")
        return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
