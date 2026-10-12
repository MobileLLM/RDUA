"""Simulator-side robot preparation and static scene setup for cube stacking."""

import time

from controller.simulation import sensor_observation
from controller.tools.manipulation import ExecutionConfig
from controller.tools.manipulation import setup_manipulation as setup_tools
from controller.tools.manipulation.preparation import GLORIA_REGISTRATION, export_robot, pose
from controller.tools.manipulation.simulation import (
    prepare_environment_robot as prepare_environment, static_obstacles, table_obstacles,
)
from manipulation_tools.client import Client, ManipulationError


def prepare_environment_robot(env, directory="./.cache"):
    """Compatibility wrapper retaining the example's gripper asset override."""
    return prepare_environment(env, directory, gripper_registration=GLORIA_REGISTRATION)


def cached_setup(env, obs, directory):
    """Compatibility wrapper for callers needing the export path and spec."""
    prepared = prepare_environment_robot(env, directory)
    return prepared.directory, prepared.registration


def setup_manipulation(env, obs, *, server_url, directory="./.cache", client=None):
    client = client or Client(server_url, read_timeout=125)
    try:
        client.ready()
    except ManipulationError as exc:
        raise RuntimeError(
            f"Manipulation service unavailable at {server_url}: {exc}. "
            "Start manipulation-server as described in docs/cube_stack_vlm.md "
            "or use --manipulation-url to select a running service."
        ) from exc
    started = time.monotonic()
    prepared = prepare_environment_robot(env, directory)
    exported = time.monotonic()
    obstacles = static_obstacles(env)
    registry = setup_tools(
        prepared=prepared, server_url=server_url, client=client, scene=obstacles,
        execution=ExecutionConfig(
            chunks=1024, joint_tolerance=0.003, tool_position_tolerance=0.003,
            tool_rotation_tolerance=0.03, max_settle_steps=120,
            max_joint_angle_target_change=0.8,
        ),
    )
    print(f"Manipulation tools ready; export/cache {exported - started:.2f}s, "
          f"registration/preparation {time.monotonic() - exported:.2f}s; "
          f"robot assets: {prepared.directory}", flush=True)
    return registry
