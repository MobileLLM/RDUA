"""Build and run a modular robot with the MuJoCo or SAPIEN engine.

Examples:
    uv run python examples/robot/example.py --engine mujoco
    uv run python examples/robot/example.py --engine sapien --duration 5
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import random
import sys
import time


PROJECT_ROOT = Path(__file__).resolve().parents[2]
ROBOT_PATH = PROJECT_ROOT / "byorobotsim" / "envs" / "robot" / "tabletop_arm_6dof.yaml"
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=10.0, help="wall-clock run time in seconds")
    parser.add_argument("--target-interval", type=float, default=1, help="seconds between random targets")
    parser.add_argument("--seed", type=int, default=None, help="random seed for repeatable motion")
    parser.add_argument(
        "--engine",
        choices=("mujoco", "sapien"),
        default="mujoco",
        help="physics engine (default: mujoco)",
    )
    parser.add_argument("--headless", action="store_true", help="run without an interactive viewer")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    # SAPIEN uses Vulkan for its viewer; pass --headless for CPU-only physics.
    headless = args.headless
    if args.engine == "mujoco":
        os.environ.setdefault("MUJOCO_GL", "egl" if headless else "glfw")

    # Import after selecting MuJoCo's GL mode because it is chosen at import time.
    from byorobotsim.sim import (
        CompositeRobot,
        RobotGymnasium,
        RobotGymnasiumConfig,
        RobotSpec,
        SimulationConfig,
    )

    rng = random.Random(args.seed)

    print(f"engine: {args.engine} ({'headless' if headless else 'interactive'})")
    robot = CompositeRobot.from_spec(RobotSpec.from_yaml(ROBOT_PATH))
    with RobotGymnasium(
        robot,
        engine=args.engine,
        initial_pose=robot.joint_pose_zero(),
        sim_config=SimulationConfig(headless=headless),
        gym_config=RobotGymnasiumConfig(
            control_timestep=max(0.05, args.target_interval),
        ),
    ) as sim:
        observation, _ = sim.reset()


        steps = round(args.duration / sim.timestep_info["control_timestep"])
        for _ in range(steps):
            action = {
                robot_id: [rng.uniform(-1.0, 1.0) for _ in action_ids]
                for robot_id, action_ids in sim.action_ids_by_robot.items()
            }
            observation, _, _, _, _ = sim.step(action)
        print("final state:")
        for joint_id in sim.joint_ids:
            state = sim.joint_states[joint_id]
            print(
                f"  {joint_id}: position={state.position_rad:.3f} rad, "
                f"velocity={state.velocity_rad_s:.3f} rad/s, torque={state.torque_nm:.3f} N m"
            )


if __name__ == "__main__":
    main()
