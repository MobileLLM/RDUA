"""Collision-only links remain covered when visual meshes are hidden."""

from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import Mock, patch

from manipulation_tools.backends.native import NativeBackend


class CollisionOnlyLinksTests(unittest.TestCase):
    def test_preparation_fits_links_missing_from_visual_discovery(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'robot.urdf').write_text('''<robot name="test">
    <link name="arm"><visual/><collision/></link>
    <link name="pad"><collision/></link>
    <joint name="pad_fixed" type="fixed"><parent link="arm"/><child link="pad"/></joint>
</robot>''')
            sphere = {'center': [0, 0, 0], 'radius': 0.01}
            builder = Mock()
            builder.fit_collision_spheres.return_value = {'arm': [sphere]}
            builder.refit_link_spheres.return_value = [sphere]
            builder.build.return_value = SimpleNamespace(self_collision_ignore={})

            def save(config, filename):
                path = Path(filename)
                path.parent.mkdir(parents=True)
                path.write_text('kinematics: {}\n')

            builder.save.side_effect = save
            backend = NativeBackend(None, None, SimpleNamespace(root=root))
            backend._solver = Mock()
            record = {'kinematics_id': 'test', 'spec': {
                'asset_root': str(root), 'urdf': 'robot.urdf', 'tool_link': 'arm',
                'locked_joints': {}, 'default_joints': {}, 'collision_exclusions': [],
            }}
            with patch.dict('sys.modules', {
                'curobo.robot_builder': SimpleNamespace(RobotBuilder=Mock(return_value=builder)),
                'curobo.sphere_fit': SimpleNamespace(SphereFitType=SimpleNamespace(VOXEL='voxel')),
            }):
                result = backend.prepare(record)
            builder.refit_link_spheres.assert_called_once_with(
                'pad', use_collision_mesh=True, fit_type='voxel', sphere_density=2.)
            self.assertTrue(result['collision_ready'])
            self.assertEqual(result['collision_geometry']['missing_links'], [])
            self.assertEqual(result['collision_geometry']['sphere_count'], 2)
