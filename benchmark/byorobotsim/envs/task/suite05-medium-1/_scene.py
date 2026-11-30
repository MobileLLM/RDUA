"""Shared stool dimensions, painted targets, and reproducible initial arrangements."""

from __future__ import annotations

from dataclasses import replace
from itertools import permutations

import numpy as np

from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.spatial import Transform, Vec3
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody
from byorobotsim.sim.gym.task import SCENARIO_SURFACE_CLEARANCE_M


COLORS = {"black": (.025, .025, .03, 1.), "navy": (.025, .055, .18, 1.),
          "maroon": (.32, .025, .055, 1.)}
HEIGHTS = {"black": .74, "navy": .62, "maroon": .68}
CIRCLE_REGIONS = {color: f"{color}_chair_goal" for color in COLORS}
MATCHING_START_REGIONS = {color: f"{color}_chair_start" for color in COLORS}
CIRCLE_RADIUS_M = .32
FRONT_START_REGION = "front_chair_start"
SORTED_COLORS = tuple(sorted(HEIGHTS, key=HEIGHTS.get))


def initial_placements(task_id: str, rng: np.random.Generator) -> dict[str, tuple[str, Vec3]]:
    """Sample starts relative to the layout's circles or its front aisle."""
    own = {color: (region, (0., 0., 0.)) for color, region in CIRCLE_REGIONS.items()}
    if task_id == "pull_chairs_to_matching_circles":
        # Layouts can keep the start lanes away from other targets when the circles move.
        return {color: (region, (float(rng.uniform(-.10, .10)), float(rng.uniform(-.115, .115)), 0.))
                for color, region in MATCHING_START_REGIONS.items()}
    if task_id == "pull_black_chair_to_black_circle":
        return {"black": own["maroon"]}
    if task_id == "swap_maroon_and_navy_chairs":
        return {"maroon": own["black"], "navy": own["navy"]}
    if task_id == "pull_chair_to_rightmost_circle":
        return {"black": (FRONT_START_REGION, (float(rng.uniform(-1., 1.)), float(rng.uniform(-.23, .23)), 0.))}
    if task_id == "sort_chairs_by_height":
        orders = [order for order in permutations(COLORS) if order != SORTED_COLORS]
        order = orders[int(rng.integers(len(orders)))]
        return {color: own[target_color] for color, target_color in zip(order, CIRCLE_REGIONS)}
    return own


def chair_start_poses(workspace: Workspace, task_id: str, rng: np.random.Generator) -> dict[str, Transform]:
    """Resolve the shared reset and preview starts just above their supporting floor."""
    return {color: workspace.region_world_pose(region, (x, y, z + SCENARIO_SURFACE_CLEARANCE_M))
            for color, (region, (x, y, z)) in initial_placements(task_id, rng).items()}


def decorate_workspace(workspace: Workspace, task_id: str, seed: int = 0) -> Workspace:
    """Compose non-colliding floor paint and the same seeded chairs as runtime reset."""
    fixtures = dict(workspace.fixtures)
    for color, region in CIRCLE_REGIONS.items():
        marker = WorkspaceBody(f"{color}_circle", pose=workspace.region_world_pose(region, (0., 0., .0002)),
            visuals=(GeometrySpec("paint", "cylinder", (CIRCLE_RADIUS_M, .0001), rgba=COLORS[color]),))
        fixtures[marker.id] = marker
    objects = dict(workspace.task_objects)
    for color, pose in chair_start_poses(workspace, task_id, np.random.default_rng(seed)).items():
        identifier = f"{color}_chair"
        objects[identifier] = replace(objects[identifier], root_pose=pose)
    return replace(workspace, fixtures=fixtures, task_objects=objects)
