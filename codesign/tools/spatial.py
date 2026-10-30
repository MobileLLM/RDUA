"""Scene camera rendering and workspace geometry for the design agent."""

import mujoco
import numpy as np
from PIL import Image

from byorobotsim.sim.engines.base.naming import scene_camera
from .scene import matrix, region_pose, scene_helpers


class SpatialTools:
    def __init__(self, owner):
        self.owner = owner

    def regions(self, *, mounts_only=True):
        owner = self.owner
        result = []
        for region in owner.workspace.regions.values():
            if region.kind != 'surface' or (mounts_only and 'robot_mount' not in region.allows):
                continue
            position, quat = region_pose(owner, owner.data, region.id)
            axes = matrix(quat)
            result.append(dict(id=region.id, size_uv_m=list(region.size_m), origin_world_m=position.tolist(),
                quaternion_wxyz=quat.tolist(), u_axis_world=axes[:, 0].tolist(),
                v_axis_world=axes[:, 1].tolist(), normal_world=axes[:, 2].tolist(), allows=list(region.allows)))
        return result

    def view_scene(self, camera='overview'):
        """Resolve a simulation scene camera; explicit free cameras live in view."""
        o = self.owner
        if camera == 'overview' and camera not in o.camera_names:
            main = o.workspace.rendering.main_camera_id
            camera = scene_camera(main) if main else (o.camera_names[0] if o.camera_names else None)
            if camera is None:
                raise ValueError('The simulation scene has no cameras')
        if camera not in o.camera_names:
            # Accept workspace IDs as well as fully qualified native camera names.
            camera = scene_camera(camera)
        if camera not in o.camera_names:
            raise ValueError(f'Unknown camera; available: {o.camera_names}')
        return self.render(o.data, camera, settings=dict(camera=camera))

    def render(self, data, camera, *, settings=None, markers=()):
        """Render temporary states; camera sequences form a left-to-right strip."""
        o = self.owner
        option = mujoco.MjvOption()
        option.geomgroup[3:] = 0
        cameras = list(camera) if isinstance(camera, (list, tuple)) else [camera]
        frames = []
        with mujoco.Renderer(o.model, height=o.args.image_size, width=o.args.image_size) as renderer:
            for selected in cameras:
                renderer.update_scene(data, camera=selected, scene_option=option)
                scene_helpers().annotate_mounts(renderer.scene, o.workspace, o.model, data)
                for position, quaternion, label in markers:
                    rotation = matrix(quaternion)
                    for axis, color in enumerate(([1,0,0,1], [0,1,0,1], [0,0,1,1])):
                        if renderer.scene.ngeom >= renderer.scene.maxgeom:
                            break
                        geom = renderer.scene.geoms[renderer.scene.ngeom]
                        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.asarray(position), np.eye(3).ravel(), np.asarray(color, dtype=np.float32))
                        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, .003, np.asarray(position), np.asarray(position) + .08 * rotation[:, axis])
                        if axis == 2:
                            geom.label = label
                        renderer.scene.ngeom += 1
                frames.append(renderer.render().copy())
        pixels = np.concatenate(frames, axis=1)
        o.image_sequence += 1
        name = f'images/{o.image_sequence:05d}.png'
        (o.output / 'images').mkdir(exist_ok=True)
        Image.fromarray(pixels).save(o.output / name)
        o.viewer.camera((settings or {}).get('camera', 'reachability'), pixels)
        result = dict(camera=(settings or {}).get('camera', 'reachability'), camera_settings=settings or {}, revision=o.loaded_revision, images=[name])
        if isinstance(camera, (list, tuple)):
            result['camera_names'] = cameras
        return result
