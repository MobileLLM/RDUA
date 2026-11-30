"""Pull the single chair into the rightmost circle.

Run from the supplement root with the locked environment.

    uv run --locked python benchmark/examples/demo/bar_counter_example.py

On macOS, use mjpython in place of python to open the viewer.
Pass --headless to run without a viewer. The copied setup was scored at seed 100 in
.log/modular/suite05-medium-1/L01S01/20261108T022957.148302+0800/result/results.log
"""

from __future__ import annotations

from pathlib import Path

from byorobotsim.envs.task import PullChairToRightmostCircleTask

from _run_demo import run_demo
from example_bar_counter.pull_chair_to_rightmost_circle import ChairController


if __name__ == "__main__":
    raise SystemExit(run_demo(
        PullChairToRightmostCircleTask, ChairController, Path(__file__).resolve().parent / "example_bar_counter",
        layout="layout01", style="style01",
        camera="main", episode_seconds=60.0, default_seed=100,
    ))
