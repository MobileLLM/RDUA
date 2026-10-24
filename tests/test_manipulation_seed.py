"""Controller seed forwarding without requiring simulator fixtures."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from controller.tools.manipulation.registry import ManipulationTools


class ManipulationSeedTests(unittest.TestCase):
    def setUp(self):
        tools = object.__new__(ManipulationTools)
        tools.config = SimpleNamespace(seed=42)
        tools.client = Mock()
        tools.client.grasps.return_value = SimpleNamespace(data={})
        self.tools = tools

    def test_only_inference_and_planning_receive_configured_seed(self):
        tools = self.tools
        for method in (
            "grasps",
            "reachable_grasps",
            "ik",
            "trajectory",
            "trajectory_batch",
            "sam3",
            "sam3_batch",
            "scene",
        ):
            with self.subTest(method=method):
                call = getattr(tools.client, method)
                call.return_value = SimpleNamespace(data={})
                tools.call(method)
                self.assertEqual(
                    call.call_args.kwargs, {} if method == "scene" else {"seed": 42}
                )

    def test_explicit_seed_overrides_configured_seed(self):
        tools = self.tools
        tools.call("grasps", seed=7)
        tools.client.grasps.assert_called_with(seed=7)
        tools.call("grasps", seed=None)
        tools.client.grasps.assert_called_with(seed=None)

    def test_unconfigured_seed_is_omitted(self):
        tools = self.tools
        tools.config.seed = None
        tools.call("grasps")
        tools.client.grasps.assert_called_with()
