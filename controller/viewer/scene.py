"""Optional Viser scene, showing robot, registered obstacles and measured tool geometry."""

from colorsys import hsv_to_rgb
from pathlib import Path

import numpy as np


class ControllerScene:
    def __init__(self, *, host, port=0):
        import viser

        self.server = viser.ViserServer(host=host, port=port, label="Controller scene", verbose=False)
        self.server.gui.configure_theme(dark_mode=True, show_logo=False,
                                        show_share_button=False)
        self.server.scene.set_up_direction("+z")
        self.server.scene.add_grid("/ground", width=4, height=4, cell_size=0.1)
        self.server.scene.add_frame("/world", axes_length=0.15, axes_radius=0.003)
        self.base = self.server.scene.add_frame("/robot", show_axes=False)
        self.robot = None
        self.joints = {}
        self.geometry = []
        self.obstacles = []
        self.obstacle_count = 0
        self.cloud_colors = {}
        self.cloud_count = 0
        self.grasp_count = 0
        self.step = None
        self.server.initial_camera.position = (1.8, 1.8, 1.5)
        self.server.initial_camera.look_at = (0, 0, 0.5)
        self.cloud_root = self.server.scene.add_frame("/clouds", show_axes=False)
        self.label_root = self.server.scene.add_frame("/clouds/labels", show_axes=False)
        self.grasp_root = self.server.scene.add_frame("/grasps", show_axes=False)
        self.obstacle_root = self.server.scene.add_frame("/obstacles", show_axes=False)
        self.obstacle_labels = self.server.scene.add_frame("/obstacles/labels", show_axes=False, visible=False)
        for label, node in (("Robot", self.base), ("Object clouds", self.cloud_root),
                            ("Object labels", self.label_root),
                            ("Grasp candidates", self.grasp_root),
                            ("Obstacles", self.obstacle_root),
                            ("Obstacle labels", self.obstacle_labels)):
            control = self.server.gui.add_checkbox(label, initial_value=node.visible)

            @control.on_update
            def toggle(event, node=node):
                node.visible = event.target.value

        self.caption = self.server.gui.add_markdown("Waiting for measured geometry.")
        if hasattr(self.server.gui, "main_panel"):
            self.server.gui.main_panel.minimize()

    def configure_robot(self, urdf, *, world_from_base=None, joints=None):
        from viser.extras import ViserUrdf

        if self.robot is not None:
            self.robot.remove()
        self.robot = ViserUrdf(self.server, Path(urdf), root_node_name="/robot",
                               load_collision_meshes=False)
        self.update({"world_from_base": world_from_base, "joints": joints or {}}, 0)
        if world_from_base:
            position = np.asarray(world_from_base["position"])
            self.server.initial_camera.look_at = tuple(position + [0, 0, 0.4])
            self.server.initial_camera.position = tuple(position + [1.5, 1.5, 1.2])

    def configure_obstacles(self, obstacles):
        """Display the service's world-space collision geometry separately from observations."""
        import trimesh
        from manipulation_tools.contracts import Obstacle
        from manipulation_tools.server.storage import relative

        prepared = []
        for value in obstacles:
            obstacle = Obstacle.model_validate(value)
            mesh = None
            if obstacle.kind == "mesh":
                path = relative(Path(obstacle.asset_root), obstacle.mesh)
                mesh = trimesh.load(path, force="mesh")
            prepared.append((obstacle, mesh))
        with self.server.atomic():
            for handle in reversed(self.obstacles):
                handle.remove()
            self.obstacles.clear()
            for index, (obstacle, mesh) in enumerate(prepared):
                path = f"/obstacles/{index}"
                options = dict(color=(145, 163, 190), opacity=0.3,
                               position=obstacle.pose.position, wxyz=obstacle.pose.quaternion_wxyz)
                if obstacle.kind == "box":
                    handle = self.server.scene.add_box(path, dimensions=obstacle.dimensions, **options)
                elif obstacle.kind == "sphere":
                    handle = self.server.scene.add_icosphere(path, radius=obstacle.radius, **options)
                else:
                    handle = self.server.scene.add_mesh_simple(
                        path, vertices=np.asarray(mesh.vertices), faces=np.asarray(mesh.faces), **options)
                self.obstacles.append(handle)
                self.obstacles.append(self.server.scene.add_label(
                    f"/obstacles/labels/{index}", text=obstacle.name, position=obstacle.pose.position))
            self.obstacle_count = len(prepared)

    def update(self, data, step):
        base = data.get("world_from_base")
        with self.server.atomic():
            if base:
                self.base.position = tuple(base["position"])
                self.base.wxyz = tuple(base["quaternion_wxyz"])
            self.joints.update(data.get("joints", {}))
            if self.robot is not None:
                names = self.robot.get_actuated_joint_names()
                self.robot.update_cfg(np.asarray([self.joints.get(name, 0.0) for name in names]))
            if "clouds" not in data and "grasps" not in data:
                return
            for handle in reversed(self.geometry):
                handle.remove()
            self.geometry.clear()
            clouds, grasps = data.get("clouds", []), data.get("grasps", [])
            self.cloud_count = 0
            occurrences = {}
            for index, cloud in enumerate(clouds):
                points = np.asarray(cloud["points"], dtype=np.float32).reshape(-1, 3)
                points = points[np.isfinite(points).all(axis=1)]
                if not len(points):
                    continue
                label = str(cloud.get("label") or f"Object #{index + 1}")
                occurrence = occurrences.get(label, 0)
                occurrences[label] = occurrence + 1
                # SAM3 labels include the prompt and detection index. They are
                # stable display identities, not tracking IDs across observations.
                key = (data.get("source", ""), label, occurrence)
                if key not in self.cloud_colors:
                    self.cloud_colors[key] = self._cloud_color(len(self.cloud_colors))
                lower, upper = np.quantile(points, [0.01, 0.99], axis=0)
                label_position = (lower + upper) / 2
                label_position[2] = upper[2] + 0.025
                points = points[np.linspace(0, len(points) - 1, min(len(points), 16384), dtype=int)]
                self.geometry.append(self.server.scene.add_point_cloud(
                    f"/clouds/{index}", points=points, colors=self.cloud_colors[key], point_size=0.003))
                self.geometry.append(self.server.scene.add_label(
                    f"/clouds/labels/{index}", text=label, position=tuple(label_position)))
                self.cloud_count += 1
            for index, grasp in enumerate(grasps[:64]):
                pose = grasp["world_grasp_pose"]
                path = f"/grasps/{index}"
                self.geometry.append(self.server.scene.add_frame(
                    path, position=tuple(pose["position"]), wxyz=tuple(pose["quaternion_wxyz"]),
                    axes_length=0.045, axes_radius=0.001))
                # Native +X closes the jaws; +Z approaches the object. The
                # learned pose is the gripper origin, not its contact center.
                contact = data.get("grasp_contact_center")
                width = data.get("grasp_max_width")
                if contact is not None and width is not None:
                    half = float(width) / 2
                    lines = np.asarray([[[-half, 0, 0.01], [-half, 0, -0.04]],
                                        [[half, 0, 0.01], [half, 0, -0.04]],
                                        [[-half, 0, -0.04], [half, 0, -0.04]]], dtype=np.float32)
                    lines += np.asarray(contact, dtype=np.float32)
                    self.geometry.append(self.server.scene.add_line_segments(
                        path + "/jaw", points=lines, colors=(242, 185, 97), thickness=0.002))
            self.grasp_count = min(len(grasps), 64)
            self.step = step
            self.caption.content = (f"Last measured geometry: **step {step}** · "
                                    f"{self.cloud_count} clouds · {self.grasp_count} grasp candidates.\n\n"
                                    "Observed surfaces only. Grasp glyphs are collision unchecked.")

    @staticmethod
    def _cloud_color(index):
        palette = [(95, 211, 185), (242, 185, 97), (145, 163, 255), (244, 133, 160),
                   (86, 190, 245), (202, 142, 240), (208, 220, 90), (245, 143, 83)]
        if index < len(palette):
            return palette[index]
        # Spread additional objects around the hue wheel instead of cycling
        # through the same few colors for a larger segmentation result.
        return tuple(round(channel * 255) for channel in
                     hsv_to_rgb((index * 0.61803398875) % 1, 0.65, 0.95))

    def snapshot(self):
        robot = "Robot connected" if self.robot is not None else "Robot not configured"
        geometry = ("waiting for object clouds" if self.step is None else
                    f"geometry step {self.step} · {self.cloud_count} clouds · {self.grasp_count} grasps")
        return {"port": self.server.get_port(), "status": f"{robot} · {self.obstacle_count} obstacles · {geometry}"}

    def close(self):
        self.server.stop()
