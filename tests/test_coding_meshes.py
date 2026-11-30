"""Check binary MuJoCo geometry and its portable controller context."""

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from byorobotsim.mujoco_assets import externalize_meshes, load_model
from codesign.protocol.context import PlannerAssets
from codesign.task_suite import TaskSuite


VERTICES = "0 0 0 1 0 0 0 1 0 0 0 1"
FACES = "0 2 1 0 1 3 0 3 2 1 2 3"
XML = (f'<mujoco><asset><mesh name="shape" vertex="{VERTICES}" face="{FACES}" '
       'scale="0.1 0.2 0.3"/></asset><worldbody><body><freejoint/>'
       '<geom type="mesh" mesh="shape" mass="2"/></body></worldbody></mujoco>')


class CodingMeshTests(unittest.TestCase):
    def test_binary_mesh_preserves_compiled_geometry_and_physics(self):
        original, binary = mujoco.MjModel.from_xml_string(XML), load_model(XML)
        for name in ("mesh_vert", "mesh_face", "mesh_pos", "mesh_quat", "geom_aabb",
                     "body_mass", "body_inertia", "body_ipos", "body_iquat"):
            with self.subTest(array=name):
                np.testing.assert_allclose(getattr(binary, name), getattr(original, name), atol=1e-7)

    def test_identical_meshes_share_one_asset_and_keep_mesh_attributes(self):
        tree = ET.fromstring(XML)
        mesh = tree.find("./asset/mesh")
        duplicate = deepcopy(mesh)
        duplicate.set("name", "other")
        tree.find("asset").append(duplicate)
        assets = externalize_meshes(tree)
        self.assertEqual(len(assets), 1)
        self.assertEqual(mesh.get("file"), duplicate.get("file"))
        self.assertEqual(mesh.get("scale"), "0.1 0.2 0.3")
        self.assertNotIn("vertex", mesh.attrib)
        self.assertNotIn("face", mesh.attrib)

    def test_file_meshes_and_explicit_normals_are_retained(self):
        tree = ET.fromstring(XML)
        mesh = tree.find("./asset/mesh")
        mesh.set("normal", VERTICES)
        ET.SubElement(tree.find("asset"), "mesh", name="source", file="source.obj")
        before = ET.tostring(tree)
        self.assertEqual(externalize_meshes(tree), {})
        self.assertEqual(ET.tostring(tree), before)

    def test_invalid_geometry_is_rejected(self):
        for attribute, value in (("vertex", "0 0"), ("vertex", "nan 0 0"),
                                 ("face", "0 1"), ("face", "0 -1 2"), ("face", "0 1 99"),
                                 ("face", "0 1 4294967296"), ("face", "0 1 2 junk"),
                                 ("vertex", VERTICES + " junk")):
            with self.subTest(attribute=attribute, value=value):
                tree = ET.fromstring(XML)
                tree.find("./asset/mesh").set(attribute, value)
                with self.assertRaises(ValueError):
                    externalize_meshes(tree)

    def test_large_meshes_compile_repeatedly_in_worker_threads(self):
        xml = XML.replace(VERTICES, (VERTICES + " ") * 5000)

        def compile_mesh(_):
            """Exercise independent MuJoCo models on reused allocator arenas."""
            return load_model(xml).nmesh

        with ThreadPoolExecutor(max_workers=5) as pool:
            self.assertEqual(list(pool.map(compile_mesh, range(15))), [1] * 15)

    def test_context_round_trip_materializes_binary_mesh_for_planner(self):
        suite = TaskSuite.__new__(TaskSuite)
        suite.config = SimpleNamespace(input_type="ground_truth", controller_api="motion")
        suite.cameras, suite.main_camera = (), None
        context = {"planning": {"scene_xml": XML}}
        with patch("codesign.task_suite._MetadataController.from_environment",
                   return_value=SimpleNamespace(context=context)):
            portable = suite.controller_context(None, 100)
        self.assertEqual(len(portable["planning"]["asset_files"]), 1)
        self.assertNotIn("vertex=", portable["planning"]["scene_xml"])
        assets = PlannerAssets()
        try:
            unpacked = assets.unpack(portable)
            tree = ET.fromstring(unpacked["planning"]["scene_xml"])
            self.assertTrue(Path(tree.find("./asset/mesh").get("file")).is_file())
            model = load_model(unpacked["planning"]["scene_xml"])
            self.assertEqual(model.nmesh, 1)
        finally:
            assets.close()


if __name__ == "__main__":
    unittest.main()
