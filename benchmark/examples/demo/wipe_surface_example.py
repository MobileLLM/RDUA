"""Wipe the whole black target square on the slanted surface.

Run from the supplement root with the locked environment.

    uv run --locked python benchmark/examples/demo/wipe_surface_example.py

On macOS, use mjpython in place of python to open the viewer.
Pass --headless to run without a viewer. The copied setup was scored at seed 100 in
.log/modular/suite03-easy-1/L01S01/20261108T022957.086577+0800/result/results.log
"""

from __future__ import annotations

from pathlib import Path

from byorobotsim.envs.task import WipeWholeSurfaceTask

from _run_demo import run_demo
from example_wiping.wipe_whole_surface import WipeController


if __name__ == "__main__":
    raise SystemExit(run_demo(
        WipeWholeSurfaceTask, WipeController, Path(__file__).resolve().parent / "example_wiping",
        layout="layout01", style="style01",
        camera="main", episode_seconds=30.0, default_seed=100,
    ))
