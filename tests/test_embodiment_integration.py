"""Imported embodiments must share the same control contract as modular robots."""

from dataclasses import replace
from pathlib import Path
import tempfile
import unittest

import numpy as np

from controller.simulation import robot_proprioception
from controller.tools.manipulation import prepare_robot
from controller.tools.manipulation.grippers import gripper_tool_link
from evaluation.workers.byorobotsim import environment_context


ROOT = Path(__file__).resolve().parents[1]
IDENTITY = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}


class EmbodimentIntegrationTests(unittest.TestCase):
    """Exercise real imported geometry, action semantics and gripper feedback."""

    @classmethod
    def setUpClass(cls):
        """Load the installed Piper articulation once for geometry checks."""
        from byorobotsim.sim.core import load_embodiment

        cls.source = ROOT / "evaluation/configs/robot_config/workstation_desk/L01_robot_piper.yaml"
        cls.embodiment = load_embodiment(cls.source)

    def test_imported_actions_and_feedback_close_both_fingers(self):
        """A logical grip ID may also be a physical joint name."""
        from byorobotsim.envs.task.workstation_assistant.throw_cyan_cube_to_trash import ThrowCyanCubeToTrashTask
        from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
        from controller.tools.motion.joints import add_joint_tools
        from controller.tools.registry import ToolRegistry

        with ThrowCyanCubeToTrashTask(
            robot_path=self.source, mount_path=self.source.with_name("L01_mount_piper.yaml"),
            workspace_layout="layout01", workspace_style="style01", engine="mujoco",
            sim_config=SimulationConfig(headless=True, timestep=0.00025),
            gym_config=RobotGymnasiumConfig(control_timestep=0.05, joint_action_space="absolute_joint"),
        ) as env:
            obs, info = env.reset(seed=0)
            context = environment_context(env, info, task_suite="workstation_assistant",
                                          task="throw_cyan_cube_to_trash", steps=100,
                                          control_timestep=0.05, camera_ids=[])
            actions = context["actions"]["assistant"]
            self.assertEqual(actions["gripper_ids"], ["joint7"])
            self.assertEqual(set(actions["joint_target_ranges"]), {f"joint{i}" for i in range(1, 7)})
            initial = robot_proprioception(env)
            self.assertIn("world_tool_pose", initial)
            self.assertEqual(set(initial["gripper_state"]["joint7"]["joint_positions"]), {"joint7", "joint8"})
            registry = add_joint_tools(ToolRegistry(), context, {"joint7": -1.0})
            command = registry.start("command_joints", {
                "joint_deltas": {}, "grippers": {"joint7": 1.0}, "steps": 10,
            }, context)
            for _ in range(10):
                tick = command.advance(obs)
                self.assertTrue(env.action_space.contains(tick.action))
                obs, *_ = env.step(tick.action)
            final = robot_proprioception(env)
            for joint in ("joint7", "joint8"):
                self.assertLess(final["gripper_state"]["joint7"]["joint_positions"][joint],
                                initial["gripper_state"]["joint7"]["joint_positions"][joint] - 0.005)
            self.assertTrue(np.isfinite(obs["joint_position"]).all())

    def test_arbitrary_gripper_id_and_topology_without_named_frames(self):
        """Preparation must not depend on a robot or gripper name allowlist."""
        robot = replace(self.embodiment.robot, name="custom_arm", frames={})
        self.assertEqual(gripper_tool_link(robot, "joint7"), "link6")
        with tempfile.TemporaryDirectory() as directory:
            prepared = prepare_robot(
                robot=robot, mount=IDENTITY, cache_dir=directory,
                initial_joints=self.embodiment.initial_pose_rad,
                manipulation={"gripper_id": "custom_three_finger_v2", "tool_from_grasp": IDENTITY},
            )
            spec = prepared.registration
            self.assertEqual(spec["gripper_id"], "custom_three_finger_v2")
            self.assertEqual(spec["tool_link"], "link6")
            self.assertEqual(set(spec["active_joints"]), {f"joint{i}" for i in range(1, 7)})
            self.assertEqual(set(spec["locked_joints"]), {"joint7", "joint8"})
            self.assertIsNone(prepared.metadata["grasp_max_width"])

    def test_unconfigured_hand_retains_kinematics_without_inventing_grasp_calibration(self):
        """Unknown hands can move, but cannot claim calibrated learned grasps."""
        with tempfile.TemporaryDirectory() as directory:
            prepared = prepare_robot(robot=self.embodiment.robot, mount=IDENTITY, cache_dir=directory)
            self.assertFalse(prepared.metadata["grasp_enabled"])
            with self.assertRaisesRegex(ValueError, "explicit.*calibration"):
                prepare_robot(robot=self.embodiment.robot, mount=IDENTITY, cache_dir=directory,
                              manipulation={"gripper_id": "custom_hand"})

    def test_imported_yaml_preserves_calibration_and_excludes_logical_joint(self):
        """A complete imported robot YAML can directly prepare cached assets."""
        with tempfile.TemporaryDirectory() as directory:
            prepared = prepare_robot(robot=self.source, mount=IDENTITY, cache_dir=directory)
            self.assertEqual(prepared.registration["gripper_id"], "piper_hand")
            self.assertNotIn("joint7", prepared.registration["active_joints"])
            self.assertAlmostEqual(prepared.metadata["tool_from_grasp"]["position"][2], 0.0042)
            self.assertTrue(prepared.metadata["grasp_enabled"])

    def test_three_finger_module_exports_all_finger_joints_without_jaw_heuristics(self):
        """A real multi-joint hand is not reduced to a two-finger assumption."""
        from byorobotsim.sim.core import CompositeRobot, RobotSpec
        import yaml

        source = ROOT / "benchmark/byorobotsim/byorobotsim/envs/setup/robosuite/robot.yaml"
        document = yaml.safe_load(source.read_text())
        for module in document["modules"]:
            if module["type"] == "gripper":
                module["profile"] = "robotiq_3f"
        robot = CompositeRobot.from_spec(RobotSpec.from_spec("three_finger_arm", document))
        with tempfile.TemporaryDirectory() as directory:
            prepared = prepare_robot(robot=robot, mount=IDENTITY, cache_dir=directory)
            fingers = set(next(iter(robot.gripper_controls.values())).open_targets)
            self.assertGreater(len(fingers), 2)
            self.assertEqual(set(prepared.registration["locked_joints"]), fingers)
            self.assertFalse(fingers.intersection(prepared.registration["active_joints"]))
            self.assertEqual(prepared.registration["gripper_id"], "robotiq_3f")
            self.assertIsNone(prepared.metadata["grasp_max_width"])
            self.assertTrue(prepared.metadata["grasp_enabled"])


if __name__ == "__main__":
    unittest.main()
