"""Coverage for the opt-in BaseController-only coding experiment."""

from pathlib import Path
import tempfile
import unittest

import numpy as np

from codesign.coding.base_runtime import copy_controller_sdk
from codesign.coding.config import RunConfig
from codesign.coding.evaluation.base_worker import load_controller, validate_action


class BaseControllerCodingTests(unittest.TestCase):
    """Keep the base-only SDK and action contract separate from MotionController."""

    def test_sdk_exports_only_base_controller(self):
        """The opt-in SDK contains no high-level controller modules."""
        with tempfile.TemporaryDirectory() as root:
            sdk = Path(root) / "sdk"
            copy_controller_sdk(Path("benchmark/byorobotsim/byorobotsim"), sdk)
            self.assertEqual({path.name for path in (sdk / "controller").iterdir()}, {"__init__.py", "base.py"})
            self.assertIn("BaseController", (sdk / "controller/__init__.py").read_text())

    def test_worker_accepts_direct_base_controller(self):
        """A standalone direct BaseController receives context and returns actions."""
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "controller.py"
            path.write_text(
                "from byorobotsim.controller import BaseController\n"
                "import numpy as np\n"
                "class Controller(BaseController):\n"
                "    def control(self, obs):\n"
                "        return {'robot': np.zeros(1)}\n",
                encoding="utf-8",
            )
            self.assertIsInstance(load_controller(path, {"input_type": "ground_truth"}), object)
            self.assertEqual(validate_action({"robot": np.zeros(1)}, {
                "actions": {"robot": {"ids": ["joint"], "low": [-1.0], "high": [1.0], "dtype": "float64"}},
            })["robot"].tolist(), [0.0])

    def test_controller_api_defaults_to_motion(self):
        """Existing configurations preserve the original controller interface."""
        with tempfile.TemporaryDirectory() as root:
            config = RunConfig(suite="suite01-easy-1", layout="layout01", style="style01",
                               model="unused", output=Path(root) / "run")
            self.assertEqual(config.controller_api, "motion")


if __name__ == "__main__":
    unittest.main()
