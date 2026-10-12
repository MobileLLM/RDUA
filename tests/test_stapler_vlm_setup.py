"""Native camera contract and authored static collision-scene checks."""

import os
from pathlib import Path
import unittest
import tempfile
from unittest.mock import Mock, patch

import numpy as np


class StaplerSetupTests(unittest.TestCase):
    def test_rgbd_cameras_and_static_scene(self):
        os.environ.setdefault('MUJOCO_GL', 'egl')
        from byorobotsim.envs.task.registry import task_class
        from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
        from examples.experiments.put_stapler_to_middle_drawer.setup import configure_sensors, static_obstacles
        from examples.experiments.cube_stack_setup import sensor_observation
        from manipulation_tools.contracts import Register, SceneRequest
        directory = Path(__file__).resolve().parents[1] / 'examples/experiments/put_stapler_to_middle_drawer'
        cameras = ('rear_upper', 'rear_lower', 'desk_side', 'drawer_side')
        env = task_class('put_stapler_to_middle_drawer')(
            robot_path=directory/'robot.yaml', mount_path=directory/'mount.yaml',
            workspace_layout='layout01', workspace_style='style01',
            sim_config=SimulationConfig(headless=True, timestep=.00025),
            gym_config=RobotGymnasiumConfig(enable_visual=True,
                visual_observation_camera_ids=cameras, allow_privileged_obs=False))
        try:
            configure_sensors(env)
            observation, info = env.reset(seed=0)
            import mujoco
            self.assertEqual(env.runtime.model.opt.cone, mujoco.mjtCone.mjCONE_ELLIPTIC)
            self.assertEqual(env.runtime.model.opt.impratio, 10.0)
            self.assertTrue(env.observation_space.contains(observation))
            self.assertNotIn('privileged_obs', observation)
            calibrated = sensor_observation(env, observation)
            self.assertEqual(set(observation['camera_depth']), set(cameras))
            for camera in cameras:
                self.assertEqual(observation['camera_rgb'][camera].shape, (600, 800, 3))
                self.assertEqual(observation['camera_depth'][camera].shape, (600, 800))
                self.assertTrue(np.isfinite(observation['camera_depth'][camera]).all())
                self.assertEqual(calibrated['camera_calibration'][camera]['resolution'], [800, 600])
            obstacles = static_obstacles(env)
            SceneRequest.model_validate({'session_id': 'test', 'obstacles': obstacles})
            names = {obstacle['name'] for obstacle in obstacles}
            self.assertIn('lamp_base_bounds', names)
            self.assertTrue(any(name.startswith('lamp_root_') for name in names))
            self.assertTrue(any(name.startswith('monitor_') for name in names))
            self.assertFalse(any(name.startswith('drawer_unit_middle') for name in names))
            self.assertFalse(any('rocker' in name for name in names))
            self.assertLessEqual(len(obstacles), 128)
            from examples.experiments.put_stapler_to_middle_drawer.setup import setup_manipulation
            client = Mock()
            client.register.side_effect = lambda **spec: (
                Register.model_validate(spec) and {"kinematics_id": "stapler-robot"})
            client.scene.side_effect = lambda **spec: (
                SceneRequest.model_validate(spec) and {"scene_id": "stapler-scene"})
            gripper = Path(__file__).resolve().parents[1] / (
                "manipulation_tools/assets/grippers/gloria_m/registration.reference.json")
            with tempfile.TemporaryDirectory() as cache, \
                    patch("examples.experiments.cube_stack_setup.GLORIA_REGISTRATION", gripper), \
                    patch("examples.experiments.put_stapler_to_middle_drawer.setup.Client", return_value=client):
                tools = setup_manipulation(env, observation, server_url="http://localhost:9999", directory=cache)
                self.assertIn("trajectory", {tool["name"] for tool in tools.descriptions()})
                self.assertTrue(list(Path(cache).glob("robots/*/registration.json")))
                self.assertFalse(list(Path(cache).rglob("manipulation-config.json")))
            client.wait_ready.assert_called_once_with("stapler-robot")
        finally:
            env.close()


if __name__ == '__main__':
    unittest.main()
