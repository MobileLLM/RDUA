"""Shared simulation preparation and authored static collision geometry.

Moving task objects and moving fixture links are excluded from the static scene.
"""

from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry import compose, rotation
from .preparation import prepare_robot, pose


def prepare_environment_robot(env, cache_dir="./.cache", *, gripper_registration=None, manipulation=None):
    """Prepare one resolved robot using authored defaults and mounting."""
    if len(env.action_ids_by_robot) != 1:
        raise ValueError("Automatic manipulation setup requires one robot")
    return prepare_robot(
        robot=env.robot, mount=env.mounts, workspace=env.workspace,
        initial_joints=env.initial_pose.positions_rad,
        active_joints=[joint for ids in env.action_ids_by_robot.values() for joint in ids
                       if joint in env.initial_pose.positions_rad
                       and not any(joint in control.open_targets for control in env.robot.gripper_controls.values())],
        cache_dir=cache_dir, gripper_registration=gripper_registration, manipulation=manipulation,
    )


def table_obstacles(env, table):
    """Static tabletop, excluding the welded base's intentional contact footprint.

    MuJoCo exempts the mount/root contact. The service has no per-obstacle link
    exemptions, so partition this axis-aligned table around that fixed footprint.
    Moving objects are not read here and remain outside this static scene.
    """
    if not np.allclose(table.pose[1], [1, 0, 0, 0]):
        raise ValueError("Automatic table registration requires an axis-aligned table")
    base = env.runtime.robot_link_pose(env.robot.root_link)
    root = next(link for link in env.robot.links if link.id == env.robot.root_link)
    points = []
    for item in root.collisions:
        if item.shape == "mesh":
            vertices = np.asarray(env.robot.meshes[item.mesh].vertices)
        else:
            size = (list(item.size) if item.shape == "box" else
                    [item.size[0]] * 3 if item.shape == "sphere" else
                    [item.size[0], item.size[0], item.size[1]])
            vertices = np.array([[x, y, z] for x in [-size[0], size[0]]
                                 for y in [-size[1], size[1]] for z in [-size[2], size[2]]])
        p, q = item.transform
        vertices = vertices @ Rotation.from_quat([*q[1:], q[0]]).as_matrix().T + p
        vertices = vertices @ Rotation.from_quat([*base.quaternion[1:], base.quaternion[0]]).as_matrix().T + base.position
        points.append(vertices)
    bounds = np.concatenate(points)
    mount_min, mount_max = bounds.min(axis=0) - 0.01, bounds.max(axis=0) + 0.01
    lower = np.asarray(table.pose[0]) - np.asarray(table.size_m) / 2
    upper = np.asarray(table.pose[0]) + np.asarray(table.size_m) / 2
    x0, x1 = np.clip([mount_min[0], mount_max[0]], lower[0], upper[0])
    y0, y1 = np.clip([mount_min[1], mount_max[1]], lower[1], upper[1])
    rectangles = [(lower[0], x0, lower[1], upper[1]), (x1, upper[0], lower[1], upper[1]),
                  (x0, x1, lower[1], y0), (x0, x1, y1, upper[1])]
    return [{"name": f"table_top_{i}", "kind": "box",
             "dimensions": [float(b - a), float(d - c), float(table.size_m[2])],
             "pose": {"position": [float((a + b) / 2), float((c + d) / 2), float(table.pose[0][2])],
                      "quaternion_wxyz": [1, 0, 0, 0]}}
            for i, (a, b, c, d) in enumerate(rectangles) if b > a and d > c]


def static_obstacles(env):
    """Register authored fixed fixture geometry, never moving task/object state.

    Cylinders use conservative oriented boxes. Only root links and fixed-joint
    descendants are included, leaving moving drawers outside this static scene.
    """
    obstacles = []

    def local_pose(element):
        origin = element.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ") if origin is not None else np.zeros(3)
        rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ") if origin is not None else np.zeros(3)
        return pose(xyz, Rotation.from_euler("xyz", rpy).as_matrix())

    for name, fixture in env.workspace.fixture_articulations.items():
        if not fixture.fixed_root:
            continue
        if fixture.source.scale != 1:
            raise ValueError("Automatic static scene requires unit-scale fixture assets")
        root = ET.parse(Path(fixture.source.root) / "model.urdf").getroot()
        joints = root.findall("joint")
        child_links = {j.find("child").get("link") for j in joints}
        base_link = next(link for link in root.findall("link") if link.get("name") not in child_links)
        transforms = {base_link.get("name"): {"position": fixture.root_pose[0],
                                              "quaternion_wxyz": fixture.root_pose[1]}}
        pending = [joint for joint in joints if joint.get("type") == "fixed"]
        while pending:
            ready = [joint for joint in pending if joint.find("parent").get("link") in transforms]
            if not ready:
                break
            for joint in ready:
                transforms[joint.find("child").get("link")] = compose(
                    transforms[joint.find("parent").get("link")], local_pose(joint))
                pending.remove(joint)
        for link in root.findall("link"):
            if link.get("name") not in transforms:
                continue
            for index, collision in enumerate(link.findall("collision")):
                world = compose(transforms[link.get("name")], local_pose(collision))
                geometry = collision.find("geometry")
                box, cylinder, sphere, mesh = (geometry.find(kind) for kind in ("box", "cylinder", "sphere", "mesh"))
                obstacle = {"name": f"{name}_{link.get('name')}_{index}", "pose": world}
                if name == "lamp" and collision.get("name", "").startswith(("base_", "oak_collar", "switch_bezel")):
                    obstacle["name"] = f"lamp_base_{index}"
                if box is not None or cylinder is not None:
                    dimensions = (np.fromstring(box.get("size"), sep=" ").tolist() if box is not None else
                                  [2 * float(cylinder.get("radius"))] * 2 + [float(cylinder.get("length"))])
                    if name == "desk" and collision.get("name") == "main_worktop_collision":
                        obstacles.extend(table_obstacles(env, SimpleNamespace(
                            pose=(world["position"], world["quaternion_wxyz"]), size_m=dimensions)))
                        continue
                    obstacle.update(kind="box", dimensions=dimensions)
                elif sphere is not None:
                    obstacle.update(kind="sphere", radius=float(sphere.get("radius")))
                elif mesh is not None:
                    if not np.allclose(np.fromstring(mesh.get("scale", "1 1 1"), sep=" "), 1):
                        raise ValueError("Static collision mesh scaling is unsupported")
                    obstacle.update(kind="mesh", asset_root=str(fixture.source.root), mesh=mesh.get("filename"))
                else:
                    raise ValueError(f"Unsupported fixed collision geometry in {name}")
                obstacles.append(obstacle)
    for body in env.workspace.bodies.values():
        if not body.is_static:
            continue
        for index, collision in enumerate(body.collisions):
            if collision.shape != "box":
                raise ValueError(f"Unsupported fixed body shape in {body.id}")
            world = compose({"position": body.pose[0], "quaternion_wxyz": body.pose[1]},
                            {"position": collision.transform[0], "quaternion_wxyz": collision.transform[1]})
            if body.id == "table_top":
                obstacles.extend(table_obstacles(env, SimpleNamespace(
                    pose=(world["position"], world["quaternion_wxyz"]),
                    size_m=[2 * x for x in collision.size])))
            else:
                obstacles.append({"name": f"{body.id}_{index}", "kind": "box", "pose": world,
                                  "dimensions": [2 * x for x in collision.size]})
    # Fine keyboard keys and bin slats exceed the service's 128-obstacle budget.
    # Conservative whole-fixture boxes are appropriate for these non-targets;
    # preserve the desk mounting gap and the cabinet's hollow interior exactly.
    for name in ("keyboard", "mouse", "trash_bin", "chair", "lamp_base"):
        group = [item for item in obstacles if item["name"].startswith(name + "_")
                 and item["kind"] in {"box", "sphere"}]
        if not group:
            continue
        corners = []
        for item in group:
            half = (np.asarray(item["dimensions"]) / 2 if item["kind"] == "box"
                    else np.full(3, item["radius"]))
            xyz = np.array([[x, y, z] for x in [-half[0], half[0]]
                            for y in [-half[1], half[1]] for z in [-half[2], half[2]]])
            corners.append(xyz @ rotation(item["pose"]["quaternion_wxyz"]).T + item["pose"]["position"])
        vertices = np.concatenate(corners)
        lower, upper = vertices.min(axis=0), vertices.max(axis=0)
        names = {item["name"] for item in group}
        obstacles = [item for item in obstacles if item["name"] not in names]
        obstacles.append({"name": name + "_bounds", "kind": "box", "dimensions": (upper-lower).tolist(),
                          "pose": {"position": ((lower+upper)/2).tolist(), "quaternion_wxyz": [1, 0, 0, 0]}})
    if len(obstacles) > 128:
        from collections import Counter
        counts = Counter("_".join(item["name"].split("_")[:-2]) for item in obstacles)
        raise ValueError(f"Static scene exceeds service capacity: {len(obstacles)} obstacles: {dict(counts)}")
    return obstacles
