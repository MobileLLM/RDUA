"""Move the box from the left conveyor to the right conveyor.

Run from the supplement root with the locked environment.

    uv run --locked python benchmark/examples/demo/assembly_line_example.py

On macOS, use mjpython in place of python to open the viewer.
Pass --headless to run without a viewer. The copied setup was scored at seed 100 in
.log/modular/suite02-easy-1/L02S01/20261108T064859.014111+0800/result/results.log
"""

from __future__ import annotations

from pathlib import Path

from byorobotsim.envs.task import MoveBoxLeftToRightTask

from _run_demo import run_demo
from example_assembly_line.move_box_left_to_right import TransferController


if __name__ == "__main__":
    raise SystemExit(run_demo(
        MoveBoxLeftToRightTask, TransferController, Path(__file__).resolve().parent / "example_assembly_line",
        layout="layout02", style="style01",
        camera="main", episode_seconds=30.0, default_seed=100,
    ))
