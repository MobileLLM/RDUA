"""Move a sample tube from rack slot 02 to slot 06.

Run from the supplement root with the locked environment.

    uv run --locked python benchmark/examples/demo/move_tube_example.py

On macOS, use mjpython in place of python to open the viewer.
Pass --headless to run without a viewer. The copied setup was scored at seed 100 in
.log/modular/suite07-medium-2/L01S01/20261108T022957.416342+0800/result/results.log
"""

from __future__ import annotations

from pathlib import Path

from byorobotsim.envs.task import MoveTubeR2ToR6Task

from _run_demo import run_demo
from example_laboratory.move_tube_r2_to_r6 import TransferController


if __name__ == "__main__":
    raise SystemExit(run_demo(
        MoveTubeR2ToR6Task, TransferController, Path(__file__).resolve().parent / "example_laboratory",
        layout="layout01", style="style01",
        camera="instruments", episode_seconds=60.0, default_seed=100,
    ))
