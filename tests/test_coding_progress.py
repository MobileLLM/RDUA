"""Check measured progress, credential redaction and optional display isolation."""

import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from rich.console import Console

from codesign.coding.cli import main
from codesign.coding.cli.events import emit
from codesign.coding.cli.progress import RunProgress
from codesign.coding.agent.session import _LogWriter
from codesign.coding.config import RunConfig
from codesign.coding.services.simulation import SimulationEpisode


class CodingProgressTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.config = RunConfig(suite="suite01-easy-1", layout="layout01", style="style01",
                                model="unused", output=self.root / "run", max_trials=2)

    def test_parallel_scoring_numbers_starts_and_keeps_an_active_episode_visible(self):
        progress = RunProgress(self.config, stream=io.StringIO())
        for task in ("open_door", "close_door"):
            progress.observe("score_started", {"task": task, "seed": 100, "total": 2})
        self.assertEqual(progress._state["scoring"], 2)
        self.assertIn("Final score 2/2", progress._logs[-1].message)
        progress.observe("score_finished", {"task": "close_door", "seed": 100,
                                              "reward": 1., "success": True, "stop_reason": "success"})
        self.assertEqual(progress._state["scores"], 1)
        self.assertEqual(progress._state["scoring"], 1)
        self.assertEqual(progress._state["score"]["task"], "open_door")

    def test_trial_and_score_milestones_are_plain_and_retain_unknown_outcomes(self):
        stream = io.StringIO()
        with RunProgress(self.config, stream=stream) as progress:
            progress.observe("design_started", {})
            progress.observe("trial_started", {"trial": 1, "task": "open_door", "seed": 0})
            progress.observe("trial_finished", {"trial": 1, "task": "open_door", "seed": 0,
                                                 "reward": None, "success": None, "stop_reason": "setup_error"})
            progress.observe("design_finished", {"elapsed_seconds": 12.5, "stop_reason": "completed"})
            progress.observe("phase", {"name": "Final scoring"})
            progress.observe("score_started", {"task": "open_door", "seed": 100, "total": 1})
            progress.observe("score_finished", {"task": "open_door", "seed": 100,
                                                 "reward": 0.0, "success": False, "stop_reason": "truncated"})
        output = stream.getvalue()
        self.assertNotIn("\x1b", output)
        self.assertIn("Trial 1/2", output)
        self.assertIn("success=unavailable stop=setup_error", output)
        self.assertIn("Final score 1/1", output)
        self.assertIn("reward=0 success=no", output)
        self.assertIn("design=12/3600s trials=1/2 finished=1 successes=0 scores=1", output)
        self.assertFalse(progress._thread.is_alive())

    def test_only_redacted_agent_events_reach_display(self):
        stream = io.StringIO()
        auth = SimpleNamespace(secrets=("secret-value",), environment={})
        event = {"type": "item.completed", "item": {"type": "agent_message",
                 "text": "secret-value\nhello\u001b\u0007", "access_token": "refreshed-value"}}
        with RunProgress(self.config, stream=stream) as progress:
            writer = _LogWriter(self.root / "events.jsonl", auth, progress.observe)
            writer.drain(io.BytesIO((json.dumps(event) + "\n").encode()))
        output = stream.getvalue()
        saved = (self.root / "events.jsonl").read_text()
        for secret in ("secret-value", "refreshed-value"):
            self.assertNotIn(secret, output)
            self.assertNotIn(secret, saved)
        self.assertIn("Agent: [REDACTED] hello", output)
        self.assertNotIn("\x1b", output)
        self.assertNotIn("\a", output)
        self.assertFalse(writer.failed)

    def test_observer_errors_do_not_break_capture_or_trial_finalization(self):
        def broken(*args):
            raise RuntimeError("display failed")

        writer = _LogWriter(self.root / "events.jsonl", SimpleNamespace(secrets=(), environment={}), broken)
        writer.drain(io.BytesIO(b'{"type":"turn.started"}\n'))
        self.assertFalse(writer.failed)
        self.assertEqual(json.loads((self.root / "events.jsonl").read_text())["type"], "turn.started")
        owner = SimpleNamespace(on_progress=broken, config=SimpleNamespace(input_type="ground_truth"))
        episode = SimulationEpisode(owner)
        episode.directory = self.root
        self.assertEqual(episode.finish("setup_error")["stop_reason"], "setup_error")
        self.assertTrue((self.root / "result.json").is_file())

    def test_invalid_trial_is_counted_and_terminal_event_is_emitted_once(self):
        events = []
        owner = SimpleNamespace(config=self.config, trials=0, tasks=("open_door",),
                                sandbox=SimpleNamespace(private=self.root),
                                on_progress=lambda event, data: events.append((event, data)))
        episode = SimulationEpisode(owner)
        with self.assertRaisesRegex(ValueError, "invalid_task"):
            episode.reset({"task": "not_selected"})
        episode.finish("disconnected")
        self.assertEqual(owner.trials, 1)
        self.assertEqual([name for name, _ in events], ["trial_started", "trial_finished"])
        self.assertIsNone(events[-1][1]["reward"])
        self.assertEqual(events[-1][1]["stop_reason"], "invalid_task")

    def test_closed_display_stream_does_not_escape_context(self):
        stream = io.StringIO()
        with RunProgress(self.config, stream=stream) as progress:
            stream.close()
            emit(progress.observe, "notice", message="not readable")
        self.assertFalse(progress._thread.is_alive())

    def test_tty_restores_cursor_and_stops_display_on_interruption(self):
        class Terminal(io.StringIO):
            def isatty(self):
                return True

        stream = Terminal()
        with patch.dict("os.environ", {"TERM": "xterm"}):
            with self.assertRaises(KeyboardInterrupt):
                with RunProgress(self.config, stream=stream) as progress:
                    progress.observe("design_started", {})
                    progress.observe("trial_started", {"trial": 1, "task": "open_door", "seed": 0})
                    progress.observe("trial_step", {"trial": 1, "task": "open_door", "seed": 0,
                                                     "steps": 5, "simulated_seconds": .1})
                    raise KeyboardInterrupt
        output = stream.getvalue()
        self.assertIn("MobilizeAnything", output)
        self.assertIn("Trial resets", output)
        self.assertIn("Simulation", output)
        self.assertIn("Activity log", output)
        self.assertIn("\x1b[?25l", output)
        self.assertIn("\x1b[?25h", output)
        self.assertIsNone(progress._display)
        self.assertFalse(progress._thread.is_alive())

    def test_dashboard_fits_terminal_and_renders_literal_colored_logs(self):
        for width, height in ((120, 36), (100, 24), (80, 24), (60, 20)):
            with self.subTest(width=width, height=height):
                stream = io.StringIO()
                progress = RunProgress(self.config, stream=stream)
                progress.console = Console(file=stream, force_terminal=True, width=width, height=height,
                                           color_system="standard", no_color=False, record=True)
                progress.observe("design_started", {})
                progress.observe("trial_started", {"trial": 1, "task": "open_door", "seed": 0})
                progress.observe("agent", {"event": {"type": "item.completed", "item": {
                    "type": "command_execution", "status": "failed", "exit_code": 1,
                    "command": "python validate.py", "aggregated_output": "[red]literal output[/red]",
                }}})
                renderable = progress.render()
                lines = progress.console.render_lines(renderable, progress.console.options.update(height=None))
                self.assertLessEqual(len(lines), height)
                progress.console.print(renderable)
                output = progress.console.export_text()
                self.assertIn("python validate.py", output)
                self.assertIn("[red]literal output[/red]", output)
                self.assertIn("\x1b[31m", stream.getvalue())

    def test_cli_owns_progress_and_preserves_runner_exit_status(self):
        args = ["--suite", "suite01-easy-1", "--layout", "layout01", "--style", "style01",
                "--model", "unused", "--output", str(self.config.output)]
        with (
            patch("codesign.coding.cli.progress.RunProgress") as view,
            patch("codesign.coding.run.run") as runner,
        ):
            self.assertEqual(main(args), 0)
            self.assertIs(runner.call_args.kwargs["on_progress"], view.return_value.__enter__.return_value.observe)
            view.return_value.__exit__.assert_called_once()
        with (
            patch("codesign.coding.cli.progress.RunProgress") as view,
            patch("codesign.coding.run.run", side_effect=KeyboardInterrupt),
            patch("sys.stderr", io.StringIO()),
        ):
            self.assertEqual(main(args), 130)
            view.return_value.__exit__.assert_called_once()


if __name__ == "__main__":
    unittest.main()
