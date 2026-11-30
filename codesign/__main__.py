"""Run one coding experiment through the public command-line interface."""

import os

# Task imports can load MuJoCo before the simulation engine sets its default.
os.environ.setdefault("MUJOCO_GL", "egl")

from .cli import main


if __name__ == "__main__":
    raise SystemExit(main())
