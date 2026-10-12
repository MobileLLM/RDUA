"""Sensor configuration and cached robot registration for the workstation example."""

from dataclasses import replace
import time

import numpy as np

from controller.tools.manipulation import ExecutionConfig
from controller.tools.manipulation import setup_manipulation as setup_tools
from examples.experiments.cube_stack_setup import prepare_environment_robot, sensor_observation
from controller.tools.manipulation.simulation import static_obstacles
from manipulation_tools.client import Client


def configure_sensors(env):
    """Reduce workspace image resolution and enable robot-camera depth."""
    rendering = replace(env.workspace.rendering, cameras=tuple(
        replace(camera, resolution=(800, 600)) for camera in env.workspace.rendering.cameras))
    env.workspace = replace(env.workspace, rendering=rendering)
    env.runtime.scene_artifact = replace(env.runtime.scene_artifact, workspace=env.workspace)
    # Robot YAML does not yet support depth; only workspace cameras default to it.
    env.robot = replace(env.robot, cameras=tuple(replace(camera, depth=True) for camera in env.robot.cameras))
    env.runtime.robot = env.robot
    # The current simulator lacks a public sensor override constructor. Keep its
    # observation declaration consistent with the rendering-only override.
    from gymnasium import spaces
    env._camera_specs.update({camera.id: camera for camera in (*rendering.cameras, *env.robot.cameras)})
    env._depth_camera_ids = tuple(name for name in env._visual_camera_ids if env._camera_specs[name].depth)
    rgb, depth = {}, {}
    for name in env._visual_camera_ids:
        camera = env._camera_specs[name]
        width, height = camera.resolution
        rgb[name] = spaces.Box(0, 255, shape=(height, width, 3), dtype=np.uint8)
        if name in env._depth_camera_ids:
            depth[name] = spaces.Box(camera.near_m, camera.far_m, shape=(height, width), dtype=np.float32)
    env.observation_space.spaces["camera_rgb"] = spaces.Dict(rgb)
    if depth:
        env.observation_space.spaces["camera_depth"] = spaces.Dict(depth)
    env._reset_camera_frames()


def setup_manipulation(env, obs, *, server_url, directory="./.cache"):
    started = time.monotonic()
    client = Client(server_url, read_timeout=125)
    client.ready()
    prepared = prepare_environment_robot(env, directory)
    exported = time.monotonic()
    registry = setup_tools(
        prepared=prepared, server_url=server_url, client=client, scene=static_obstacles(env),
        execution=ExecutionConfig(
            chunks=1024, joint_tolerance=0.008, tool_position_tolerance=0.006,
            max_settle_steps=60, max_joint_angle_target_change=1.5,
        ),
    )
    print(f"Manipulation setup: export/cache {exported-started:.2f}s; "
          f"registration/preparation {time.monotonic()-exported:.2f}s", flush=True)
    return registry
