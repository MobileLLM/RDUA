"""Real simulator setup with a schema-checked manipulation service double."""

import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np

from controller.tools.geometry import compose, masked_points
from controller.vlm import VLMController
from examples.experiments.cube_stack_setup import cached_setup, pose, sensor_observation, setup_manipulation
from examples.experiments.cube_stack_vlm import SmokeAgents, main
from manipulation_tools.client import ManipulationError
from manipulation_tools.contracts import Register


class CubeStackSetupTests(unittest.TestCase):
    def test_default_run_registers_tools_and_calibrated_robot_without_json(self):
        os.environ.setdefault("MUJOCO_GL", "egl")
        import mujoco

        client = Mock()
        client.scene.return_value = {"scene_id": "table-scene"}
        client.register.side_effect = lambda **spec: (
            Register.model_validate(spec) and {"kinematics_id": "test-robot"}
        )
        controllers = []
        observations = []

        def create_controller(*args, **kwargs):
            controller = VLMController(*args, **kwargs)
            original = controller.control

            def control(obs):
                observations.append(obs)
                return original(obs)

            controller.control = control
            controllers.append(controller)
            return controller

        def setup(env, obs, **kwargs):
            registry = setup_manipulation(env, obs, client=client, **kwargs)
            spec = client.register.call_args.kwargs
            with patch("controller.tools.manipulation.preparation.export_robot") as export:
                cached_directory, cached_spec = cached_setup(env, obs, kwargs["directory"])
                export.assert_not_called()
            changed_obs = {**obs, "joint_position": np.asarray(obs["joint_position"]) + 0.01}
            changed_directory, _ = cached_setup(env, changed_obs, kwargs["directory"])
            self.assertEqual(changed_directory, cached_directory)
            self.assertEqual(cached_spec, spec)
            self.assertEqual(str(cached_directory), spec["asset_root"])
            # Independently load the exported URDF and compare its FK to the
            # mounted simulator robot. This catches joint/frame/export mismatch.
            root = ET.parse(Path(spec["asset_root"]) / "robot.urdf").getroot()
            compiler = ET.SubElement(ET.SubElement(root, "mujoco"), "compiler")
            compiler.set("fusestatic", "false")
            fk_path = Path(spec["asset_root"]) / "fk.urdf"
            ET.ElementTree(root).write(fk_path)
            model = mujoco.MjModel.from_xml_path(str(fk_path))
            data = mujoco.MjData(model)
            for name, value in (spec["default_joints"] | spec["locked_joints"]).items():
                data.qpos[model.joint(name).qposadr[0]] = value
            mujoco.mj_forward(model, data)
            body = model.body(spec["tool_link"]).id
            base = sensor_observation(env, obs)["manipulation_obs"]["world_from_base"]
            actual = compose(base, pose(data.xpos[body], data.xmat[body].reshape(3, 3)))
            expected = env.runtime.robot_link_pose(spec["tool_link"])
            np.testing.assert_allclose(actual["position"], expected.position, atol=1e-6)
            self.assertAlmostEqual(abs(np.dot(actual["quaternion_wxyz"], expected.quaternion)), 1)
            self.assertEqual(len(spec["active_joints"]), 6)
            self.assertEqual(set(spec["locked_joints"]), {"gripper__left_jaw", "gripper__right_jaw"})
            return registry

        with tempfile.TemporaryDirectory() as directory, \
                patch("examples.experiments.cube_stack_setup.GLORIA_REGISTRATION",
                      Path(__file__).resolve().parents[1] /
                      "manipulation_tools/assets/grippers/gloria_m/registration.reference.json"), \
                patch("examples.experiments.cube_stack_setup.setup_manipulation", side_effect=setup), \
                patch("examples.experiments.cube_stack_vlm.OpenAIAgentClient"), \
                patch("examples.experiments.cube_stack_vlm.PlannerAgent", return_value=SmokeAgents()), \
                patch("examples.experiments.cube_stack_vlm.ActorAgent", return_value=SmokeAgents()), \
                patch("examples.experiments.cube_stack_vlm.VLMController", side_effect=create_controller):
            result = main(["--model", "test", "--no-viewer", "--steps", "2",
                           "--manipulation-output", directory])
            artifacts = list(Path(directory).glob("robots/*/registration.json"))
            self.assertEqual(len(artifacts), 1)
            self.assertEqual(json.loads(artifacts[0].read_text())["asset_root"], ".")
            self.assertFalse(list(Path(directory).rglob("manipulation-config.json")))

        self.assertEqual(result["steps"], 2)
        self.assertEqual({tool["name"] for tool in controllers[0].tools.descriptions()}, {
            "sam3", "multiview", "grasp", "ik", "trajectory", "inspect_joints", "command_joints",
        })
        client.wait_ready.assert_called_once_with("test-robot")
        client.scene.assert_called_once()
        self.assertTrue(any(item["name"].startswith("table_top_")
                            for item in client.scene.call_args.kwargs["obstacles"]))
        client.delete_scene.assert_not_called()
        self.assertEqual(len(observations), 2)
        for obs in observations:
            self.assertNotIn("privileged_obs", obs)
            camera = "table_overview"
            rgb = obs["camera_rgb"][camera]
            mask = (rgb[:, :, 0] > 100) & (rgb[:, :, 0] > 1.8 * rgb[:, :, 1])
            points, frame = masked_points(obs["camera_depth"][camera], mask, obs["camera_calibration"][camera])
            self.assertGreaterEqual(len(points), 32)
            self.assertTrue(np.isfinite(points).all())
            self.assertIn("position", frame)
        self.assertIsNot(observations[0]["camera_calibration"], observations[1]["camera_calibration"])

    def test_unavailable_service_reports_url_and_startup_guidance(self):
        client = Mock()
        client.ready.side_effect = ManipulationError("transport_error", "connection refused")
        with self.assertRaisesRegex(RuntimeError, "http://localhost:9999.*Start manipulation-server"):
            setup_manipulation(None, None, server_url="http://localhost:9999", directory="unused",
                               client=client)
        client.register.assert_not_called()


if __name__ == "__main__":
    unittest.main()
