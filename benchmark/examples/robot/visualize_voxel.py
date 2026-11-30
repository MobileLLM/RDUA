"""Open the voxel-grid view for the example tabletop ArmBot.

Run with: ``uv run python examples/robot/visualize_voxel.py``.
"""

from __future__ import annotations

from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[2]
ROBOT_PATH = PROJECT_ROOT / "byorobotsim" / "envs" / "robot" / "simple_robot2.yaml"
OUTPUT_PATH = PROJECT_ROOT / "voxel_robot.png"
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from byorobotsim.sim import RobotSpec  # noqa: E402


def main() -> None:
    """Load the example robot and save its root-aligned voxel topology."""
    spec = RobotSpec.from_yaml(ROBOT_PATH)
    spec.voxel.visualize(OUTPUT_PATH, show=False)
    print(f"Saved voxel visualization to {OUTPUT_PATH}")


if __name__ == "__main__":
    main()
