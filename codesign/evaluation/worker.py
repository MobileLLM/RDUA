"""Import and execute one submitted controller only inside its offline namespace."""

from __future__ import annotations

import contextlib
from importlib.util import module_from_spec, spec_from_file_location
from inspect import isabstract
from pathlib import Path
import random
import sys

import numpy as np

from byorobotsim.controller import BaseController, MotionController
from byorobotsim.controller.backends.mujoco import MujocoPlanner
from codesign_protocol import receive, send
from planning_context import PlannerAssets


def main() -> None:
    """Seed before import, enforce the controller contract, and exchange finite JSON lines."""
    output = sys.stdout.buffer
    assets = PlannerAssets()
    try:
        with contextlib.redirect_stdout(sys.stderr):
            request = receive(sys.stdin.buffer)
            seed = request["context"]["episode_seed"]
            random.seed(seed)
            np.random.seed(seed % (2**32))
            path = Path(sys.argv[1])
            spec = spec_from_file_location("submitted_controller", path)
            if spec is None or spec.loader is None:
                raise ValueError("Cannot load controller")
            module = module_from_spec(spec)
            sys.modules[spec.name] = module
            spec.loader.exec_module(module)
            rgbd = request["context"].get("input_type") == "rgbd"
            base = BaseController if rgbd else MotionController
            classes = [value for value in vars(module).values()
                       if isinstance(value, type) and issubclass(value, base)
                       and value.__module__ == spec.name and not isabstract(value)]
            if len(classes) != 1:
                raise ValueError(f"Each task file must define exactly one concrete {base.__name__}")
            cls = classes[0]
            if rgbd and (cls.requires_privileged_obs or cls.planning_backend is not None):
                raise ValueError("RGB-D controllers must use sensor observations without privileged planning metadata")
            if not rgbd and (cls.control is not MotionController.control or cls.planning_backend != "mujoco"):
                raise ValueError("Inherit MotionController.control and use the MuJoCo planner")
            controller = cls(assets.unpack(request["context"]))
            if not rgbd and not isinstance(controller.planner, MujocoPlanner):
                raise ValueError("Construct an independent MujocoPlanner from the supplied context")
            while True:
                send(output, {"action": controller.control(request["observation"])})
                request = receive(sys.stdin.buffer)
    finally:
        assets.close()


if __name__ == "__main__":
    main()
