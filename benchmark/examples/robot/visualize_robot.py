"""Open a static 3D view of the tabletop six-DoF robot's initial pose.

Run with: ``uv run python examples/robot/visualize_robot.py``.
"""

from __future__ import annotations

from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[2]
ROBOT_ID = "door_robot"
ROBOT_PATH = PROJECT_ROOT / "byorobotsim" / "envs" / "robot" / f"{ROBOT_ID}.yaml"
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from byorobotsim.sim import CompositeRobot, RobotSpec  # noqa: E402
from byorobotsim.sim.core import CollisionReport  # noqa: E402


def print_collision_report(report: CollisionReport) -> None:
    """Print collision contacts or the closest observed self-clearance."""
    if report.collision_free:
        clearance = report.minimum_clearance_m
        if clearance is None:
            print("Collision report: collision-free; no non-adjacent pairs to measure.")
        else:
            print(f"Collision report: collision-free; minimum clearance {clearance:.4f} m.")
        return
    print(f"Collision report: {len(report.contacts)} self-collision(s) detected.")
    for contact in report.contacts:
        print(
            f"  - {contact.link_a}/{contact.geometry_a} with "
            f"{contact.link_b}/{contact.geometry_b}: "
            f"{contact.penetration_depth_m:.4f} m penetration"
        )


def main() -> None:
    """Display the robot document's initial pose without loading a task."""
    robot = CompositeRobot.from_spec(RobotSpec.from_yaml(ROBOT_PATH))
    pose = robot.joint_pose_zero()
    print_collision_report(robot.check_collisions(pose))
    robot.visualize(pose)


if __name__ == "__main__":
    main()
