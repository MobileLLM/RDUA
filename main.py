"""Load the workstation assistant ``put_book_to_reachable`` task."""

from pathlib import Path

import byorobotsim
from byorobotsim.envs.task.registry import task_class
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

TASK_ID = "put_book_to_reachable"


def main() -> None:
    """Create and reset the requested workstation task."""
    environment = task_class(TASK_ID)(
        robot_path=SETUP_ROOT / "robot.yaml",
        mount_path=MOUNT_PATH,
        workspace_layout="layout01",
        workspace_style="style01",
        engine="mujoco",
        sim_config=SimulationConfig(headless=True, timestep=0.00005),
        gym_config=RobotGymnasiumConfig(
            control_timestep=0.05,
            max_episode_time_sec=30.0,
            allow_privileged_obs=True,
            joint_action_space="absolute_joint",
        ),
    )

    with environment:
        observation, info = environment.reset(seed=0)
        print("Task:", TASK_ID)
        print("Robot IDs:", environment.robot_ids)
        print("Action IDs:", environment.action_ids_by_robot)
        print("Observation keys:", observation.keys())
        print("Task info:", info)


if __name__ == "__main__":
    main()
