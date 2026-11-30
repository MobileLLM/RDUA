"""Drill the left-to-right, top-to-bottom diagonal of holes.

Run from the supplement root with the locked environment.

    uv run --locked python benchmark/examples/demo/drill_example.py

On macOS, use mjpython in place of python to open the viewer.
Pass --headless to run without a viewer. The copied setup was scored at seed 100 in
.log/modular/suite04-easy-1/L03S01/20261108T150811.798343+0800/result/results.log
"""

from __future__ import annotations

from pathlib import Path

from byorobotsim.envs.task import DrillLeftToRightDiagonalTask

from _run_demo import run_demo
from example_drill.drill_left_to_right_diagonal import DrillingController


if __name__ == "__main__":
    raise SystemExit(run_demo(
        DrillLeftToRightDiagonalTask, DrillingController, Path(__file__).resolve().parent / "example_drill",
        layout="layout03", style="style01",
        camera="main", episode_seconds=30.0, default_seed=100,
    ))
