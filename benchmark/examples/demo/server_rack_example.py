"""Open the right rack, press its yellow button, and close the door.

Run from the supplement root with the locked environment.

    uv run --locked python benchmark/examples/demo/server_rack_example.py

On macOS, use mjpython in place of python to open the viewer.
Pass --headless to run without a viewer. The copied setup was scored at seed 100 in
.log/modular/suite09-hard-3/L02S01/20261108T091608.161271+0800/result/results.log
"""

from __future__ import annotations

from pathlib import Path

from byorobotsim.envs.task import OpenRightYellowCloseTask

from _run_demo import run_demo
from example_server.open_right_yellow_close import RackController


if __name__ == "__main__":
    raise SystemExit(run_demo(
        OpenRightYellowCloseTask, RackController, Path(__file__).resolve().parent / "example_server",
        layout="layout02", style="style01",
        camera="main", episode_seconds=90.0, default_seed=100,
    ))
