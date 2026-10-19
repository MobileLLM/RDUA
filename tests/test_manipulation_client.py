"""Detect stale running services without loading robot or GPU assets."""

from copy import deepcopy
import json
import unittest
from unittest.mock import Mock, patch

from manipulation_tools.client import Client, ManipulationError


def trajectory_schema():
    return {
        'paths': {
            path: {'post': {'requestBody': {'content': {'application/json': {
                'schema': {'$ref': f'#/components/schemas/{name}'},
            }}}}}
            for path, name in (('/v1/trajectory', 'Trajectory'),
                               ('/v1/trajectory/batch', 'TrajectoryBatch'))
        },
        'components': {'schemas': {
            'Trajectory': {'properties': {'continuation_poses': {}}},
            'TrajectoryBatch': {'properties': {'continuation_pose_sequences': {}}},
        }},
    }


class ManipulationClientTests(unittest.TestCase):
    def check_schema(self, schema):
        response = Mock(status=200)
        response.read.return_value = json.dumps(schema).encode()
        response.getheader.return_value = 'schema-request'
        connection = Mock()
        connection.getresponse.return_value = response
        with patch('http.client.HTTPConnection', return_value=connection):
            Client('http://localhost:18765').check_trajectory_support()
        connection.request.assert_called_once_with(
            'GET', '/openapi.json', body=None, headers={'Content-Type': 'application/json'})
        connection.close.assert_called_once()

    def test_current_openapi_without_response_envelope_is_supported(self):
        self.check_schema(trajectory_schema())

    def test_missing_continuation_in_either_endpoint_requires_restart(self):
        for name, field in (('Trajectory', 'continuation_poses'),
                            ('TrajectoryBatch', 'continuation_pose_sequences')):
            with self.subTest(name=name):
                schema = trajectory_schema()
                del schema['components']['schemas'][name]['properties'][field]
                with self.assertRaises(ManipulationError) as raised:
                    self.check_schema(schema)
                self.assertEqual(raised.exception.code, 'incompatible_server')
                self.assertFalse(raised.exception.retryable)
                self.assertIn(field, str(raised.exception))
                self.assertIn('Restart manipulation-server', str(raised.exception))
                self.assertIn('http://localhost:18765', str(raised.exception))

    def test_missing_endpoint_or_unresolvable_schema_is_incompatible(self):
        schema = trajectory_schema()
        del schema['paths']['/v1/trajectory/batch']
        missing_reference = deepcopy(trajectory_schema())
        del missing_reference['components']['schemas']['Trajectory']
        for invalid in ({}, schema, missing_reference):
            with self.subTest(schema=invalid), self.assertRaises(ManipulationError) as raised:
                self.check_schema(invalid)
            self.assertEqual(raised.exception.code, 'incompatible_server')

    def test_setup_rejects_stale_service_before_registration(self):
        from controller.tools.manipulation.setup import setup_manipulation

        prepared = Mock()
        prepared.metadata = {'gripper_id': 'test_hand', 'joint_map': {'j': 'arm/j'}}
        prepared.world_from_base = {
            'position': [0, 0, 0], 'quaternion_wxyz': [1, 0, 0, 0],
        }
        prepared.metadata['tool_from_grasp'] = prepared.world_from_base
        prepared.registration = {}
        client = Mock()
        client.check_trajectory_support.side_effect = ManipulationError(
            'incompatible_server', 'Restart manipulation-server')
        with self.assertRaisesRegex(ManipulationError, 'Restart manipulation-server'):
            setup_manipulation(prepared=prepared, client=client)
        client.ready.assert_called_once()
        client.check_trajectory_support.assert_called_once()
        client.register.assert_not_called()
        client.scene.assert_not_called()


if __name__ == '__main__':
    unittest.main()
