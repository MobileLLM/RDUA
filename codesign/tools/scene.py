"""Read-only scene/frame helpers shared by spatial and reachability tools."""

import importlib.util
from pathlib import Path
import sys
from urllib.parse import quote
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from byorobotsim.sim.core.workspace import WorkspaceBody

from byorobotsim.sim.engines.base.naming import (
    workspace_object, workspace_body, workspace_articulation,
)


def scene_helpers():
    name = '_codesign_workspace_view'
    if name not in sys.modules:
        path = Path(__file__).resolve().parents[2] / 'benchmark/byorobotsim/examples/viewer/view_scene.py'
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return sys.modules[name]


def scoped_id(env, robot_id, local_id):
    """Match the simulator's multi-instance naming convention."""
    if robot_id not in env.robots:
        raise ValueError(f'Unknown robot {robot_id}; available: {list(env.robots)}')
    return local_id if robot_id == next(iter(env.robots)) else f"{quote(robot_id, safe='')}/{quote(local_id, safe='')}"


def entity_body(owner, entity_id, link_id=None):
    """Resolve workspace entities in both robot-free previews and compiled scenes."""
    workspace = owner.workspace
    item = workspace.articulations.get(entity_id) or workspace.all_objects.get(entity_id)
    if isinstance(item, WorkspaceBody):
        names = [workspace_object(entity_id)] if link_id in (None, 'root') else []
    elif item is not None:
        root = ET.parse(item.source.mujoco_path).find('./worldbody/body')
        root_name = root.get('name') if root is not None else None
        names = ([workspace_object(entity_id)] if link_id in (None, root_name, 'root') else
                 [workspace_object(entity_id, link_id), workspace_articulation(entity_id, link_id)])
    elif entity_id in workspace.bodies:
        names = [workspace_body(entity_id)]
    else:
        raise ValueError(f'Unknown workspace entity: {entity_id}')
    for name in names:
        index = mujoco.mj_name2id(owner.model, mujoco.mjtObj.mjOBJ_BODY, name)
        if index >= 0:
            return index
    raise ValueError(f'Unknown workspace link: {entity_id}:{link_id}')


def matrix(quaternion):
    result = np.empty(9)
    mujoco.mju_quat2Mat(result, np.asarray(quaternion, dtype=float))
    return result.reshape(3, 3)


def compose(position, quaternion, local_position, local_quaternion):
    result = np.empty(4)
    mujoco.mju_mulQuat(result, np.asarray(quaternion), np.asarray(local_quaternion, dtype=float))
    return np.asarray(position) + matrix(quaternion) @ local_position, result


def region_pose(owner, data, region_id):
    if region_id not in owner.workspace.regions:
        raise ValueError(f'Unknown region: {region_id}')
    region = owner.workspace.regions[region_id]
    body = entity_body(owner, region.frame.entity_id, region.frame.link_id)
    return compose(data.xpos[body], data.xquat[body], *region.frame.local_pose)


def pose_dict(position, quaternion):
    return dict(position_m=np.asarray(position).tolist(), quaternion_wxyz=np.asarray(quaternion).tolist())
