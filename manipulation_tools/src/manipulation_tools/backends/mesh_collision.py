"""Exact exported robot mesh checks shared by planning and execution."""

from pathlib import Path

import trimesh
from yourdfpy import URDF


class RobotMeshCheck:
    def __init__(self, registration):
        path = Path(registration["asset_root"]) / registration["urdf"]
        self.robot = URDF.load(str(path.resolve()), build_scene_graph=False, load_meshes=False,
                               build_collision_scene_graph=True, load_collision_meshes=True)
        self.scene = self.robot.collision_scene
        self.manager = trimesh.collision.CollisionManager()
        self.links = {}
        self.locked = dict(registration["locked_joints"])
        self.excluded = {frozenset(pair) for pair in registration["collision_exclusions"]}
        # A fixed chain is one rigid body, including geometry separated by
        # empty mounting frames. Its contact cannot change with arm motion;
        # floating-point transforms can make touching surfaces appear to overlap.
        parents = {link.name: link.name for link in self.robot.robot.links}

        def group(name):
            while parents[name] != name:
                name = parents[name]
            return name

        for joint in self.robot.robot.joints:
            if joint.type == "fixed":
                parents[group(joint.child)] = group(joint.parent)
        self.rigid_groups = {name: group(name) for name in parents}
        for node in self.scene.graph.nodes_geometry:
            transform, geometry = self.scene.graph[node]
            self.manager.add_object(node, self.scene.geometry[geometry], transform)
            self.links[node] = self.scene.graph.transforms.parents[node]
        expected = {link.name for link in self.robot.robot.links if link.collisions}
        if expected - set(self.links.values()):
            raise ValueError("Robot mesh check is missing declared collision geometry")

    def collisions(self, joints):
        self.robot.update_cfg(self.locked | joints)
        for node in self.links:
            self.manager.set_transform(node, self.scene.graph[node][0])
        _, pairs = self.manager.in_collision_internal(return_names=True)
        return sorted({tuple(sorted((self.links[a], self.links[b]))) for a, b in pairs
                       if self.links[a] != self.links[b]
                       and self.rigid_groups[self.links[a]] != self.rigid_groups[self.links[b]]
                       and frozenset((self.links[a], self.links[b])) not in self.excluded})

