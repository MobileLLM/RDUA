"""Optional Viser integration without a simulator or graphics context."""

import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from controller.viewer.server import ControllerViewer


@unittest.skipUnless(importlib.util.find_spec("viser"), "visualization extra is optional")
class ControllerSceneTests(unittest.TestCase):
    def test_object_colors_labels_and_replacement(self):
        with ControllerViewer(port=0) as viewer:
            clouds = [{"label": f"cup #{index}",
                       "points": [[index, 0, 1], [index, 0, 2], [np.nan, 0, 0]]}
                      for index in range(10)]
            clouds.append({"label": "empty", "points": []})
            viewer({"event": "tool_result", "scene": {"clouds": clouds, "source": "front"}})
            scene = viewer._scene
            self.assertEqual(scene.cloud_count, 10)
            colors = {handle.name: tuple(np.asarray(handle.colors).reshape(-1))
                      for handle in scene.geometry if hasattr(handle, "colors")}
            self.assertEqual(len(set(colors.values())), 10)
            labels = [handle for handle in scene.geometry if hasattr(handle, "text")]
            self.assertEqual([handle.text for handle in labels], [f"cup #{index}" for index in range(10)])
            for index, label in enumerate(labels):
                self.assertTrue(label.name.startswith("/clouds/labels/"))
                self.assertTrue(np.isfinite(label.position).all())
                self.assertAlmostEqual(label.position[0], index)
                self.assertGreater(label.position[2], 2)
            viewer({"event": "tool_result", "scene": {
                "clouds": list(reversed(clouds[:-1])), "source": "front",
            }})
            new_clouds = [handle for handle in scene.geometry if hasattr(handle, "colors")]
            for index, handle in enumerate(new_clouds):
                self.assertEqual(tuple(np.asarray(handle.colors).reshape(-1)), colors[f"/clouds/{9 - index}"])
            viewer({"event": "tool_result", "scene": {"clouds": [{"points": [[0, 0, 0]]}]}})
            self.assertEqual([handle.text for handle in scene.geometry if hasattr(handle, "text")],
                             ["Object #1"])
            viewer({"event": "tool_result", "scene": {"clouds": []}})
            self.assertEqual(scene.geometry, [])

    def test_grasp_jaw_preview_uses_registered_contact_center_and_opening(self):
        pose = {"position": [1, 2, 3], "quaternion_wxyz": [1, 0, 0, 0]}
        contact = [0.000153, 0.000084, 0.11875]
        with ControllerViewer(port=0) as viewer:
            viewer({"event": "tool_result", "scene": {
                "clouds": [], "grasps": [{"world_grasp_pose": pose}],
                "grasp_contact_center": contact, "grasp_max_width": 0.1,
            }})
            scene = viewer._scene
            frame, jaw = scene.geometry
            np.testing.assert_allclose(frame.position, pose["position"])
            np.testing.assert_allclose(jaw.points[0, 0], np.array(contact) + [-0.05, 0, 0.01])
            np.testing.assert_allclose(jaw.points[1, 0], np.array(contact) + [0.05, 0, 0.01])
            # Without calibration, show pose axes without inventing jaw geometry.
            viewer({"event": "tool_result", "scene": {"grasps": [{"world_grasp_pose": pose}]}})
            self.assertEqual(len(scene.geometry), 1)

    def test_registered_obstacles_preserve_shapes_poses_and_survive_cloud_updates(self):
        with TemporaryDirectory() as directory, ControllerViewer(port=0) as viewer:
            mesh = Path(directory) / "triangle.obj"
            mesh.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
            pose = {"position": [1, 2, 3], "quaternion_wxyz": [0, 0, 0, 1]}
            obstacles = [
                {"name": "table", "kind": "box", "dimensions": [2, 3, 0.1], "pose": pose},
                {"name": "ball", "kind": "sphere", "radius": 0.4},
                {"name": "fixture", "kind": "mesh", "asset_root": directory, "mesh": mesh.name},
            ]
            self.assertTrue(viewer.configure_obstacles(obstacles))
            scene = viewer._scene
            box, label, sphere, _, triangle, _ = scene.obstacles
            np.testing.assert_allclose(box.position, [1, 2, 3])
            np.testing.assert_allclose(box.wxyz, [0, 0, 0, 1])
            np.testing.assert_allclose(box.dimensions, [2, 3, 0.1])
            self.assertEqual(label.text, "table")
            self.assertAlmostEqual(sphere.radius, 0.4)
            self.assertEqual(triangle.vertices.shape, (3, 3))
            self.assertEqual(scene.obstacle_count, 3)
            self.assertFalse(scene.obstacle_labels.visible)
            self.assertTrue(scene.obstacle_root.visible)
            viewer({"event": "tool_result", "scene": {"clouds": [], "grasps": []}})
            self.assertEqual(len(scene.obstacles), 6)
            self.assertIn("3 obstacles", viewer._snapshot()["scene"]["status"])
            viewer.configure_obstacles(obstacles[:1])
            self.assertEqual(scene.obstacle_count, 1)
            self.assertEqual(len(scene.obstacles), 2)
            viewer.configure_obstacles([])
            self.assertEqual(scene.obstacles, [])
            self.assertEqual(scene.obstacle_count, 0)

    def test_robot_geometry_replacement_and_shutdown(self):
        with TemporaryDirectory() as directory, ControllerViewer(port=0) as viewer:
            urdf = Path(directory) / "robot.urdf"
            urdf.write_text('''<robot name="test">
                <link name="base"/><link name="tip"/>
                <joint name="slide" type="prismatic">
                    <parent link="base"/><child link="tip"/><axis xyz="1 0 0"/>
                    <limit lower="0" upper="1" effort="1" velocity="1"/>
                </joint>
            </robot>''')
            pose = {"position": [1, 2, 3], "quaternion_wxyz": [1, 0, 0, 0]}
            self.assertTrue(viewer.configure_robot(urdf, world_from_base=pose, joints={"slide": 0.2}))
            viewer({"event": "observation", "scene": {"joints": {"slide": 0.6}}})
            scene = viewer._scene
            np.testing.assert_allclose(scene.base.position, [1, 2, 3])
            self.assertEqual(scene.joints["slide"], 0.6)
            viewer({"event": "tool_result", "scene": {
                "clouds": [{"label": "object", "points": np.zeros((64, 3))}],
                "grasps": [{"world_grasp_pose": pose}],
            }})
            self.assertEqual((scene.cloud_count, scene.grasp_count), (1, 1))
            self.assertNotIn("scene", viewer._snapshot()["history"][-1])
            self.assertGreater(viewer._snapshot()["scene"]["port"], 0)
            viewer({"event": "tool_result", "scene": {"clouds": [], "grasps": []}})
            self.assertEqual(scene.geometry, [])
            self.assertEqual((scene.cloud_count, scene.grasp_count), (0, 0))
        self.assertFalse(viewer._thread.is_alive())


if __name__ == "__main__":
    unittest.main()
