"""Geometric regressions for learned-pose insertion, independent of the GPU."""
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from manipulation_tools.backends.grasp_depth import GraspDepthCalibrator


def box(extents, center):
    mesh = trimesh.creation.box(extents=extents)
    mesh.apply_translation(center)
    return mesh


class GraspDepthTests(unittest.TestCase):
    def calibrator(self, obstacle=None):
        meshes = [box([.01, .04, .04], [x, 0, .10]) for x in (-.055, .055)]
        meshes.append(box([.14, .06, .08], [0, 0, .04]))
        if obstacle is not None:
            meshes.append(obstacle)
        return GraspDepthCalibrator(SimpleNamespace(
            sweep_volume=np.array([.10, .02, .02, 0, 0, .11]),
            collision_mesh=trimesh.util.concatenate(meshes)))

    def points(self, depth):
        mesh = box([.03, .008, .012], [0, 0, depth])
        return np.asarray(trimesh.sample.sample_surface(mesh, 2048, seed=7)[0])

    def test_shallow_grasp_centers_on_pads_and_keeps_learned_axes(self):
        points = self.points(.125)
        grasp = np.eye(4)
        corrected, offset, status = self.calibrator().refine(points, [grasp])[0]
        self.assertAlmostEqual(offset, .015, delta=.001)
        np.testing.assert_array_equal(corrected[:3, :3], grasp[:3, :3])
        np.testing.assert_array_equal(corrected[:2, 3], grasp[:2, 3])
        self.assertEqual(status, 'pad_depth_centered')
        np.testing.assert_array_equal(grasp, np.eye(4))

    def test_correction_follows_rotated_approach_instead_of_world_z(self):
        grasp = np.eye(4)
        grasp[:3, :3] = Rotation.from_euler('xyz', [.5, 1.2, -.8]).as_matrix()
        grasp[:3, 3] = [2, -1, .3]
        points = self.points(.125) @ grasp[:3, :3].T + grasp[:3, 3]
        corrected, offset, _ = self.calibrator().refine(points, [grasp])[0]
        np.testing.assert_allclose(corrected[:3, 3] - grasp[:3, 3], grasp[:3, 2] * offset)
        self.assertAlmostEqual(offset, .015, delta=.001)

    def test_centered_and_too_deep_grasps_do_not_receive_a_fixed_offset(self):
        for depth in (.11, .10):
            corrected, offset, _ = self.calibrator().refine(self.points(depth), [np.eye(4)])[0]
            self.assertEqual(offset, 0.)
            np.testing.assert_array_equal(corrected, np.eye(4))

    def test_insertion_stops_before_target_collides_with_obstacle(self):
        calibrator = self.calibrator(box([.04, .02, .002], [0, 0, .104]))
        corrected, offset, status = calibrator.refine(self.points(.125), [np.eye(4)])[0]
        self.assertGreater(offset, .001)
        self.assertLess(offset, .005)
        self.assertEqual(status, 'target_collision_limited')
        hull = trimesh.convex.convex_hull(self.points(.125))
        self.assertFalse(calibrator.manager.in_collision_single(hull, transform=np.linalg.inv(corrected)))

    def test_unobserved_and_planar_targets_are_not_extrapolated(self):
        for points in (np.zeros((32, 3)), self.points(.125) + [0, .10, 0]):
            corrected, offset, _ = self.calibrator().refine(points, [np.eye(4)])[0]
            self.assertEqual(offset, 0.)
            np.testing.assert_array_equal(corrected, np.eye(4))

    def test_large_depth_error_is_bounded_by_calibrated_pad_length(self):
        _, offset, _ = self.calibrator().refine(self.points(.18), [np.eye(4)])[0]
        self.assertAlmostEqual(offset, .02)


if __name__ == '__main__':
    unittest.main()
