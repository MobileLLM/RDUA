"""Check credential removal and artifact retention at the sandbox lifetime boundary."""

from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from codesign.coding.sandbox import Sandbox


class SandboxCleanupTests(unittest.TestCase):
    def test_teardown_removes_state_and_retains_artifacts_on_all_exit_paths(self):
        for failure in (None, RuntimeError("agent failed"),
                        subprocess.TimeoutExpired("agent", 1), KeyboardInterrupt()):
            with self.subTest(failure=type(failure).__name__), tempfile.TemporaryDirectory() as temporary:
                sandbox = Sandbox(Path(temporary) / "sandbox")

                def execute():
                    with sandbox:
                        sandbox.prepare()
                        (sandbox.agent_state / "auth.json").write_text("copied credential")
                        (sandbox.agent_state / "nested").mkdir()
                        (sandbox.agent_state / "nested/refreshed.json").write_text("refreshed credential")
                        (sandbox.work / "design.yaml").write_text("design")
                        (sandbox.private / "session.json").write_text("{}")
                        if failure is not None:
                            raise failure

                if failure is None:
                    execute()
                else:
                    with self.assertRaises(type(failure)) as raised:
                        execute()
                    self.assertIs(raised.exception, failure)
                self.assertFalse(sandbox.agent_state.exists())
                self.assertEqual((sandbox.work / "design.yaml").read_text(), "design")
                self.assertEqual((sandbox.private / "session.json").read_text(), "{}")
                sandbox.close()  # Repeated cleanup must tolerate the removed state.

    def test_stops_processes_before_removing_state(self):
        with tempfile.TemporaryDirectory() as temporary:
            sandbox = Sandbox(Path(temporary) / "sandbox")
            sandbox.prepare()
            process = MagicMock()
            sandbox._processes.add(process)
            with patch.object(sandbox, "_stop") as stop:
                stop.side_effect = lambda owned: self.assertTrue(sandbox.agent_state.is_dir())
                sandbox.close()
            stop.assert_called_once_with(process)
            self.assertFalse(sandbox.agent_state.exists())

    def test_partial_startup_removes_state(self):
        with tempfile.TemporaryDirectory() as temporary:
            sandbox = Sandbox(Path(temporary) / "sandbox")
            with self.assertRaises(OSError), sandbox:
                sandbox.prepare()
                (sandbox.agent_state / "auth.json").write_text("partial credential")
                raise OSError("auth preparation failed")
            self.assertFalse(sandbox.agent_state.exists())

    def test_failed_prepare_does_not_delete_another_sandbox_state(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "sandbox"
            with Sandbox(root) as owner:
                owner.prepare()
                credential = owner.agent_state / "auth.json"
                credential.write_text("active credential")
                with self.assertRaises(FileExistsError), Sandbox(root) as duplicate:
                    duplicate.prepare()
                self.assertEqual(credential.read_text(), "active credential")
            self.assertFalse(owner.agent_state.exists())

    def test_cleanup_failure_is_reported_and_can_be_retried(self):
        with tempfile.TemporaryDirectory() as temporary:
            sandbox = Sandbox(Path(temporary) / "sandbox")
            sandbox.prepare()
            with patch("codesign.coding.sandbox.runtime.shutil.rmtree", side_effect=PermissionError):
                with self.assertRaises(PermissionError):
                    sandbox.close()
            sandbox.close()
            self.assertFalse(sandbox.agent_state.exists())


if __name__ == "__main__":
    unittest.main()
