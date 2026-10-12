"""Check controller lifecycle hooks in the actual worker with a fake simulator."""

from copy import deepcopy
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import json

import numpy as np

from controller.vlm import VLMController
from controller.tools import ToolRegistry
from codesign.evaluation.worker import run_episode
from tests.test_vlm_controller import FakeActor, FakePlanner, finish, observation, plan


class RunnerLifecycleTests(unittest.TestCase):
    def episode(self, complete=False, max_steps=2, success=False):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        task_path = root / "envs/task/test_task.yaml"
        task_path.parent.mkdir(parents=True)
        task_path.touch()
        output = root / "output"
        output.mkdir()
        env = MagicMock()
        env.module_cost = 1
        env.joint_ids = ["joint"]
        env.joint_ids_by_robot = {"robot": ["joint"]}
        env.action_ids_by_robot = {"robot": ["joint"]}
        env.target_range.return_value = [-2, 2]
        env.action_space.spaces = {"robot": SimpleNamespace(
            low=np.array([-1.0], dtype=np.float32), high=np.array([1.0], dtype=np.float32),
            dtype=np.dtype("float32"),
        )}
        env.action_space.__getitem__.side_effect = env.action_space.spaces.__getitem__
        env.action_space.contains.return_value = True
        obs = observation()
        obs.update(joint_velocity=np.zeros(1), joint_effort=np.zeros(1))
        info = {"time_sec": 0, "success": False, "effort_efficiency": 0}
        env.reset.return_value = deepcopy(obs), deepcopy(info)
        env.step.side_effect = [
            (deepcopy(obs), 0, False, False,
             dict(info, time_sec=step, success=success)) for step in range(1, max_steps + 1)
        ]
        robot = MagicMock()
        robot.cameras = []
        robot.joint_pose_zero.return_value.positions_rad = {}
        spec = SimpleNamespace(initial_pose_rad={})
        workspace = SimpleNamespace(rendering=SimpleNamespace(cameras=[SimpleNamespace(id="front")]))
        modules = {}
        exports = {
            "byorobotsim": {"__file__": str(root / "__init__.py")},
            "byorobotsim.envs.task.registry": {"task_class": lambda task: lambda **kwargs: env},
            "byorobotsim.sim": {
                "RobotGymnasiumConfig": lambda **kwargs: kwargs,
                "SimulationConfig": lambda **kwargs: kwargs, "JointPose": lambda positions: positions,
            },
            "byorobotsim.sim.core": {
                "CompositeRobot": SimpleNamespace(from_spec=lambda spec: robot),
                "RobotSpec": SimpleNamespace(from_yaml=lambda path: spec),
                "load_robot_mounts": lambda *args: {}, "resolve_workspace": lambda *args, **kwargs: (workspace, None),
            },
            "byorobotsim.sim.core.document_validation": {
                "load_validated_document": lambda path, schema_name: {
                    "robot.embodiment.schema.yaml": {},
                    "robot.mount.schema.yaml": {"robots": {"robot": {"robot": "robot", "mounts": {}}}},
                    "task.schema.yaml": {"workspace_type": "test", "language": {"canonical": "Move object"}},
                }[schema_name],
            },
            "byorobotsim.sim.gym.task": {"compose_task_workspace": lambda *args: workspace},
        }
        for name, attributes in exports.items():
            module = ModuleType(name)
            vars(module).update(attributes)
            modules[name] = module
        controllers = []

        def create_controller(context):
            controller = VLMController(
                context, planner=FakePlanner(plan("work")),
                actor=FakeActor(finish()) if complete else FakeActor(*[
                    {"action": "replan", "reason": "Try again"}
                ] * max_steps), tools=ToolRegistry(), max_reasoning_steps=2 if complete else 1,
            )
            if not complete:
                controller.planner = FakePlanner(*[plan("work")] * max_steps)
            controllers.append(controller)
            return controller

        loaded_module = SimpleNamespace(Controller=create_controller)
        module_spec = SimpleNamespace(loader=SimpleNamespace(exec_module=lambda module: None))
        videos = MagicMock(metadata={})
        videos.append.side_effect = lambda obs: obs
        request = {
            "task": {"id": "test_task", "task_id": "test_task", "workspace": "test"}, "seed": 0,
            "files": {"robot": str(root / "robot.yaml"), "mount": str(root / "mount.yaml"),
                      "controller": str(root / "controller.py")},
            "suite": {"max_steps": max_steps, "control_timestep": 1, "physics_timestep": 0.01,
                      "allow_privileged_obs": False,
                      "workspaces": {"test": {"type": "test", "layout": "test", "style": "test"}}},
        }
        with patch.dict(sys.modules, modules), \
                patch("codesign.evaluation.worker.validate_modules", return_value={}), \
                patch("codesign.evaluation.worker.ObservationVideos", return_value=videos), \
                patch("codesign.evaluation.worker.importlib.util.spec_from_file_location", return_value=module_spec), \
                patch("codesign.evaluation.worker.importlib.util.module_from_spec", return_value=loaded_module):
            run_episode(request, output)
        return json.loads((output / "episode.json").read_text()), controllers[0], env

    def test_final_finish_does_not_apply_placeholder_or_claim_evaluator_success(self):
        report, controller, env = self.episode(complete=True)
        self.assertEqual(report["status"], "completed", report)
        self.assertEqual(report["stop_reason"], "controller_done")
        self.assertEqual(report["steps"], 0)
        self.assertFalse(report["success"])
        env.step.assert_not_called()
        self.assertEqual(controller.state.status, "completed")

    def test_runner_enforces_exact_budget_and_notifies_controller(self):
        report, controller, env = self.episode(max_steps=2)
        self.assertEqual(report["status"], "completed", report)
        self.assertEqual(report["steps"], 2)
        self.assertEqual(env.step.call_count, 2)
        self.assertEqual(controller.state.steps, 2)
        self.assertEqual(controller.state.status, "budget_exhausted")
        self.assertEqual(controller.state.external_stop_reason, "step_limit")

    def test_environment_success_is_an_external_stop(self):
        report, controller, env = self.episode(max_steps=3, success=True)
        self.assertEqual(report["status"], "completed", report)
        self.assertEqual(report["steps"], 1)
        self.assertTrue(report["success"])
        self.assertEqual(controller.state.status, "stopped")
        self.assertEqual(controller.state.external_stop_reason, "success")


if __name__ == "__main__":
    unittest.main()
