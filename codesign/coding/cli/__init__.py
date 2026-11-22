"""Lightweight argument parsing for the single coding entry point."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path
import sys
import signal
from threading import current_thread, main_thread

from ..config import CONTROLLER_APIS, INPUT_TYPES, REASONING_EFFORTS, ROBOT_KINDS, VIDEO_FRAME_RATES, RunConfig, default_output


class _StoreOnce(argparse.Action):
    """Reject repeated options instead of silently replacing an earlier value."""

    def __call__(
        self,
        parser: argparse.ArgumentParser,
        namespace: argparse.Namespace,
        values: object,
        option_string: str | None = None,
    ) -> None:
        if hasattr(namespace, self.dest):
            raise argparse.ArgumentError(self, "may only be supplied once")
        setattr(namespace, self.dest, values)


def build_parser() -> argparse.ArgumentParser:
    """Describe the public interface without importing any runtime components."""
    parser = argparse.ArgumentParser(
        prog="python -m codesign.coding",
        description=(
            "Run one independent Codex design session for one suite and one layout/style pair. "
            "Sandbox setup, submission freezing, final scoring, videos and reports run automatically."
        ),
        epilog=(
            "Uses inherited host authentication/provider for one design session. Final controllers run "
            "offline with read-only artifacts and separate scoring seeds. A Rich dashboard appears on stderr; "
            "redirected output uses plain milestones and heartbeats. Share the result/ directory."
        ),
        allow_abbrev=False,
        argument_default=argparse.SUPPRESS,
    )
    selection = parser.add_argument_group("required run selection")
    for flag, help_text in (
        ("--suite", "one benchmark suite identifier"),
        ("--layout", "one layout identifier"),
        ("--style", "one style identifier"),
        ("--model", "one Codex model identifier"),
    ):
        selection.add_argument(flag, required=True, action=_StoreOnce, help=help_text)
    selection.add_argument(
        "--input-type", choices=INPUT_TYPES, action=_StoreOnce,
        help="agent scene information: ground-truth DSL/planner or calibrated RGB-D only (default: ground_truth)",
    )
    selection.add_argument(
        "--controller-api", choices=CONTROLLER_APIS, action=_StoreOnce,
        help="controller SDK: motion retains existing behavior; base exports only BaseController (default: motion)",
    )
    selection.add_argument(
        "--robot-kind", choices=ROBOT_KINDS, action=_StoreOnce,
        help="hardware policy: modular, fixed Franka, adaptive Franka, or installed UR5 (default: modular)",
    )
    output = parser.add_argument_group("output")
    output.add_argument(
        "--output", type=Path, action=_StoreOnce,
        help="fresh run directory (default: repository .log/codesign/coding/{suite}/{LxxSxx}/"
             "{timestamp}, Asia/Shanghai time; relative overrides use the current directory)",
    )

    agent = parser.add_argument_group("agent settings")
    agent.add_argument(
        "--reasoning-effort", choices=REASONING_EFFORTS, action=_StoreOnce,
        help=f"model reasoning effort (default: {RunConfig.reasoning_effort})",
    )
    agent.add_argument(
        "--auth-file", type=Path, action=_StoreOnce,
        help="file credential override (default: inherit host Codex authentication/provider)",
    )
    agent.add_argument(
        "--token-prices", type=float, nargs=3, action=_StoreOnce,
        metavar=("INPUT", "CACHED_INPUT", "OUTPUT"),
        help="USD per million tokens for cost estimates; overrides published standard reference rates",
    )

    budgets = parser.add_argument_group("seeds and budgets")
    for flag, default, description in (
        ("--trial-seeds", RunConfig.trial_seeds, "trial seeds"),
        ("--score-seeds", RunConfig.score_seeds, "final scoring seeds"),
    ):
        budgets.add_argument(
            flag, type=int, nargs="+", action=_StoreOnce, metavar="SEED",
            help=f"unique nonnegative {description}; lists must be disjoint "
                 f"(default: {' '.join(map(str, default))})",
        )
    budgets.add_argument(
        "--max-trials", type=int, action=_StoreOnce, metavar="N",
        help="trial reset budget for the entire run; positive integer "
             "(default by suite difficulty: easy 100, medium 200, hard 500)",
    )
    budgets.add_argument(
        "--episode-seconds", type=float, action=_StoreOnce, metavar="SECONDS",
        help="simulated horizon, a positive multiple of 0.02; default and maximum by "
             "suite difficulty: easy 30, medium 60, hard 90 seconds",
    )
    for flag, default, description in (
        ("--wall-seconds", RunConfig.wall_seconds, "design session wall-time budget in seconds"),
        ("--controller-timeout", RunConfig.controller_timeout,
         "final worker wall-time limit per control request in seconds"),
        ("--score-workers", RunConfig.score_workers, "maximum concurrent final scoring episodes"),
    ):
        budgets.add_argument(
            flag, type=int, action=_StoreOnce, metavar="N",
            help=f"{description}; positive integer (default: {default})",
        )
    budgets.add_argument(
        "--video-fps", type=int, choices=VIDEO_FRAME_RATES, action=_StoreOnce,
        help=f"final video frames per simulated second; control stays at 50 Hz "
             f"(default: {RunConfig.video_fps})",
    )
    return parser


def parse_args(argv: Sequence[str] | None = None) -> RunConfig:
    """Parse and validate one run; return settings without creating any artifacts."""
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        settings = vars(args)
        if "output" not in settings:
            settings["output"] = default_output(args.suite, args.layout, args.style)
        return RunConfig(**settings)
    except ValueError as exc:
        parser.error(str(exc))


def main(argv: Sequence[str] | None = None) -> int:
    """Dispatch one complete experiment and return its execution status."""
    config = parse_args(argv)
    from ..run import run
    from .progress import RunProgress

    def interrupt(signum: int, frame: object) -> None:
        """Run ordinary teardown when a supervisor terminates the launcher."""
        raise KeyboardInterrupt

    previous = None
    if current_thread() is main_thread():
        previous = signal.signal(signal.SIGTERM, interrupt)
    try:
        with RunProgress(config) as progress:
            run(config, on_progress=progress.observe)
    except KeyboardInterrupt:
        print("codesign.coding: Interrupted; sandbox processes and services stopped. "
              "Available results are retained in result/.",
              file=sys.stderr)
        return 130
    except (ValueError, OSError, RuntimeError) as exc:
        print(f"codesign.coding: {exc}", file=sys.stderr)
        return 1
    finally:
        if previous is not None:
            signal.signal(signal.SIGTERM, previous)
    return 0
