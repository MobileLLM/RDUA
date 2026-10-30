"""Codesign MuJoCo geometry, cameras and mounting overlays."""

import numpy as np
import mujoco
import trimesh

from utils.viewer.scene import ViserScene


class DesignScene(ViserScene):
    def __init__(self, *, host, port=0):
        super().__init__(host=host, port=port, label="Codesign scene")
        self.nodes = []
        self.server.initial_camera.position = (2.5, -2.5, 2)
        self.server.initial_camera.look_at = (0, 0, 0.7)

    def update(self, model, data, regions):
        """Mirror MuJoCo visual meshes and primitives at their resolved world poses."""
        with self.server.atomic():
            for node in reversed(self.nodes):
                node.remove()
            self.nodes = []
            for i in range(model.ngeom):
                if model.geom_group[i] >= 3 or model.geom_rgba[i, 3] <= 0:
                    continue
                kind, size = model.geom_type[i], model.geom_size[i]
                mesh = None
                if kind == mujoco.mjtGeom.mjGEOM_MESH:
                    mid = model.geom_dataid[i]
                    va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
                    fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
                    mesh = trimesh.Trimesh(model.mesh_vert[va:va+vn], model.mesh_face[fa:fa+fn], process=False)
                elif kind == mujoco.mjtGeom.mjGEOM_BOX:
                    mesh = trimesh.creation.box(extents=2 * size)
                elif kind == mujoco.mjtGeom.mjGEOM_SPHERE:
                    mesh = trimesh.creation.icosphere(subdivisions=2, radius=size[0])
                elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
                    mesh = trimesh.creation.cylinder(radius=size[0], height=2*size[1])
                elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
                    mesh = trimesh.creation.capsule(radius=size[0], height=2*size[1])
                elif kind == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
                    mesh = trimesh.creation.icosphere(subdivisions=2)
                    mesh.vertices *= size
                elif kind == mujoco.mjtGeom.mjGEOM_PLANE:
                    mesh = trimesh.creation.box(extents=(10, 10, 0.002))
                if mesh is None:
                    continue
                quat = np.empty(4)
                mujoco.mju_mat2Quat(quat, data.geom_xmat[i])
                self.nodes.append(self.server.scene.add_mesh_simple(
                    f"/scene/geom_{i}", vertices=mesh.vertices, faces=mesh.faces,
                    position=data.geom_xpos[i], wxyz=quat,
                    color=tuple((model.geom_rgba[i, :3]*255).astype(int)),
                    opacity=float(model.geom_rgba[i, 3])))
            for i in range(model.ncam):
                rotation = data.cam_xmat[i].reshape(3, 3)
                quat = np.empty(4)
                mujoco.mju_mat2Quat(quat, (rotation @ np.diag([1., -1., -1.])).ravel())
                self.nodes.append(self.server.scene.add_camera_frustum(
                    f"/cameras/{i}", fov=float(np.deg2rad(model.cam_fovy[i])), aspect=1.0,
                    scale=0.12, position=data.cam_xpos[i], wxyz=quat,
                    color=(100, 180, 255)))
                self.nodes.append(self.server.scene.add_label(
                    f"/cameras/{i}/label", text=model.camera(i).name or str(i)))
            if model.ncam:
                camera_id = next((i for i in range(model.ncam)
                                  if model.camera(i).name in {"camera_1", "scene/camera/camera_1"}), 0)
                rotation = data.cam_xmat[camera_id].reshape(3, 3)
                # Set the starting/reset view only, so scene updates never
                # override a client's freely orbiting, panning or zooming camera.
                camera = self.server.initial_camera
                camera.position = tuple(data.cam_xpos[camera_id])
                camera.look_at = tuple(data.cam_xpos[camera_id] - rotation[:, 2])
                camera.up = tuple(rotation[:, 1])
                camera.fov = float(np.deg2rad(model.cam_fovy[camera_id]))
            for region in regions:
                path = '/regions/' + region['id']
                self.nodes.append(self.server.scene.add_frame(path, position=region['origin_world_m'],
                    wxyz=region['quaternion_wxyz'], axes_length=0.12, axes_radius=0.003))
                self.nodes.append(self.server.scene.add_box(path + '/surface',
                    dimensions=(*region['size_uv_m'], 0.002), color=(255, 40, 40), opacity=0.35))
                self.nodes.append(self.server.scene.add_label(path + '/label', text=region['id']))

    def snapshot(self):
        return {"port": self.server.get_port(), "status": "Robot design and mounting regions"}
