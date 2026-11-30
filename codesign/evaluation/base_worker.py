"""Execute a base-only submitted controller inside its offline namespace."""

from __future__ import annotations

import contextlib
from importlib.util import module_from_spec, spec_from_file_location
from inspect import isabstract
from pathlib import Path
import random
import sys

import numpy as np

from byorobotsim.controller import BaseController


def load_controller(path: Path, context: dict) -> BaseController:
    """Require a direct concrete BaseController with its own observation policy."""
    spec = spec_from_file_location("submitted_controller", path)
    if spec is None or spec.loader is None:
        raise ValueError("Cannot load controller")
    module = module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    classes = [value for value in vars(module).values()
               if isinstance(value, type) and issubclass(value, BaseController)
               and value.__module__ == spec.name and not isabstract(value)]
    if len(classes) != 1:
        raise ValueError("Each task file must define exactly one concrete BaseController")
    cls = classes[0]
    if cls.__bases__ != (BaseController,) or "control" not in cls.__dict__:
        raise ValueError("Directly inherit BaseController and implement control(obs)")
    if cls.planning_backend is not None:
        raise ValueError("Base controllers must set planning_backend = None")
    if context.get("input_type") == "rgbd" and cls.requires_privileged_obs:
        raise ValueError("RGB-D controllers must use sensor observations")
    return cls(context)


def validate_action(action: object, context: dict) -> dict:
    """Check complete, finite and representable action vectors before serialization."""
    specs = context["actions"]
    if not isinstance(action, dict) or set(action) != set(specs):
        raise ValueError("Action must contain exactly the declared robot IDs")
    validated = {}
    for robot, spec in specs.items():
        values = np.asarray(action[robot], dtype=float)
        low, high = np.asarray(spec["low"]), np.asarray(spec["high"])
        if (values.shape != (len(spec["ids"]),) or not np.isfinite(values).all()
                or np.any(values < low) or np.any(values > high)):
            raise ValueError(f"Invalid action vector for {robot}")
        converted = values.astype(spec["dtype"])
        if not np.isfinite(converted).all() or np.any(converted < low) or np.any(converted > high):
            raise ValueError(f"Action cannot be represented for {robot}")
        validated[robot] = converted
    return validated


def main() -> None:
    """Seed before import and preserve the existing bounded worker wire protocol."""
    from codesign_protocol import receive, send
    from planning_context import PlannerAssets

    output = sys.stdout.buffer
    assets = PlannerAssets()
    try:
        with contextlib.redirect_stdout(sys.stderr):
            request = receive(sys.stdin.buffer)
            context = request["context"]
            if context.get("controller_api") != "base":
                raise ValueError("Base worker requires controller_api=base")
            seed = context["episode_seed"]
            random.seed(seed)
            np.random.seed(seed % (2**32))
            controller = load_controller(Path(sys.argv[1]), assets.unpack(context))
            while True:
                action = validate_action(controller.control(request["observation"]), context)
                send(output, {"action": action})
                request = receive(sys.stdin.buffer)
    finally:
        assets.close()


if __name__ == "__main__":
    main()
