"""Rich runner dashboard, driven by measured trials and redacted agent events."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import os
import sys
from threading import Event, Lock, Thread
import time
from typing import Any, TextIO

from rich import box
from rich.console import Console, Group, RenderableType
from rich.live import Live
from rich.panel import Panel
from rich.progress import BarColumn, Progress, TextColumn
from rich.table import Column, Table
from rich.text import Text

from ..config import RunConfig


def _text(value: Any, limit: int = 300) -> str:
    """Bound output and remove terminal controls; render content as literal Text."""
    clean = " ".join("".join(c if c.isprintable() else " " for c in str(value)[:limit * 8]).split())
    return clean if len(clean) <= limit else clean[:limit - 3] + "..."


def _clock(seconds: float) -> str:
    minutes, seconds = divmod(max(0, int(seconds)), 60)
    hours, minutes = divmod(minutes, 60)
    return f"{hours:d}:{minutes:02d}:{seconds:02d}" if hours else f"{minutes:02d}:{seconds:02d}"


def _result_style(data: dict[str, Any]) -> str:
    if data.get("success") is True:
        return "green"
    reason = data.get("stop_reason", "")
    if data.get("failure") is True or "error" in reason or reason.startswith("invalid"):
        return "red"
    return "yellow"


def _outcome(data: dict[str, Any]) -> str:
    reward = data.get("reward")
    reward = "unavailable" if reward is None else f"{reward:.4g}"
    success = {True: "yes", False: "no", None: "unavailable"}[data.get("success")]
    return f"reward={reward} success={success} stop={_text(data.get('stop_reason'))}"


@dataclass(frozen=True)
class _Entry:
    elapsed: float
    category: str
    message: str
    style: str

    def line(self) -> Text:
        line = Text(f"{_clock(self.elapsed)}  ", style="dim")
        line.append(f"{self.category:<7} ", style=self.style)
        line.append(self.message)
        return line


class RunProgress:
    """Own CLI display lifecycle without doing terminal I/O in event producers.

    A renderer thread reads small snapshots under a lock. Rich is only loaded
    for CLI execution, keeping runner callbacks and argument parsing lightweight.
    """

    def __init__(self, config: RunConfig, *, stream: TextIO | None = None) -> None:
        self.config = config
        self.stream = stream if stream is not None else sys.stderr
        self.live = self.stream.isatty() and os.environ.get("TERM") != "dumb"
        self.console = Console(file=self.stream, force_terminal=self.live,
                               color_system="auto" if self.live else None,
                               markup=False, highlight=False)
        self._lock = Lock()
        self._stop = Event()
        self._thread = Thread(target=self._loop, name="coding-progress", daemon=True)
        self._started = time.monotonic()
        self._state: dict[str, Any] = {
            "phase": "Preparing", "stage": 0, "agent": "Waiting for the design session",
            "agent_status": "Waiting", "trials": 0, "finished": 0, "successes": 0, "scores": 0,
            "scores_started": 0, "scoring": 0,
        }
        self._active: dict[int, dict[str, Any]] = {}
        self._scoring: dict[tuple[str, int], dict[str, Any]] = {}
        self._history: deque[dict[str, Any]] = deque(maxlen=6)
        self._logs: deque[_Entry] = deque(maxlen=200)
        self._pending: deque[_Entry] = deque(maxlen=200)
        self._display: Live | None = None
        self._meters = Progress(
            TextColumn("{task.description}", style="bold", table_column=Column(width=12)),
            BarColumn(bar_width=None, style="grey23", complete_style="cyan", finished_style="green"),
            TextColumn("{task.fields[amount]}", justify="right", table_column=Column(min_width=16)),
            expand=True, auto_refresh=False, console=self.console,
        )
        self._tasks = {key: self._meters.add_task(label, total=total, amount="waiting")
                       for key, label, total in (
                           ("time", "Design time", config.wall_seconds),
                           ("trials", "Trial resets", config.max_trials),
                           ("episode", "Simulation", config.episode_seconds),
                           ("scores", "Final scores", 1),
                       )}

    def __enter__(self) -> RunProgress:
        self._thread.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        if exc is not None:
            name = "Interrupted" if isinstance(exc, KeyboardInterrupt) else "Error"
            self.observe("phase", {"name": name})
        self._stop.set()
        self._thread.join()

    def _log(self, category: str, message: str, style: str = "dim") -> None:
        entry = _Entry(time.monotonic() - self._started, category, _text(message, 600), style)
        self._logs.append(entry)
        self._pending.append(entry)

    def observe(self, event: str, data: dict[str, Any]) -> None:
        """Record actual lifecycle events; candidate contents and secrets stay out."""
        with self._lock:
            state = self._state
            if event == "phase":
                name = data["name"]
                state["phase"] = name
                if name == "Freezing submission":
                    state["stage"] = 2
                elif name == "Final scoring":
                    state["stage"] = 3
                elif name.startswith("Run "):
                    state["stage"] = 4
                style = "green" if name == "Run completed" else "red" if name in {"Error", "Interrupted"} or name.startswith("Run ") else "cyan"
                self._log("PHASE", name, style)
            elif event == "notice":
                self._log("INFO", data["message"])
            elif event == "design_started":
                state.update(phase="Designing", stage=1, design_started=time.monotonic())
                self._log("SESSION", f"Design started · {self.config.model} · {self.config.robot_kind}", "cyan")
            elif event == "design_finished":
                state.update(design_elapsed=data["elapsed_seconds"], session_stop=data["stop_reason"],
                             agent_status="Design session stopped", agent=f"Stop reason: {data['stop_reason']}")
                self._log("SESSION", f"Design ended: {data['stop_reason']}",
                          "cyan" if data["stop_reason"] == "completed" else "yellow")
            elif event == "trial_started":
                state["trials"] = data["trial"]
                self._active[data["trial"]] = dict(data, steps=0, simulated_seconds=0, status="setup")
                self._log("TRIAL", f"Trial {data['trial']}/{self.config.max_trials} · {data['task']} seed={data['seed']} · setup", "cyan")
            elif event in {"trial_ready", "trial_step"}:
                self._active[data["trial"]] = dict(data, status="running")
            elif event == "trial_finished":
                self._active.pop(data["trial"], None)
                state["finished"] += 1
                state["successes"] += int(data.get("success") is True)
                state["last_trial"] = dict(data)
                self._history.append(dict(data))
                self._log("TRIAL", f"Trial {data['trial']} · {data['task']} seed={data['seed']} · {_outcome(data)}", _result_style(data))
            elif event == "score_started":
                self._scoring[data["task"], data["seed"]] = dict(data, status="scoring")
                state["scores_started"] += 1
                state["scoring"] = len(self._scoring)
                state.update(score=dict(data, status="scoring"), score_total=data["total"])
                self._log("SCORE", f"Final score {state['scores_started']}/{data['total']} · {data['task']} seed={data['seed']}", "blue")
            elif event == "score_step":
                self._scoring[data["task"], data["seed"]] = dict(data, status="scoring")
                state["score"] = dict(data, status="scoring")
            elif event == "score_finished":
                self._scoring.pop((data["task"], data["seed"]), None)
                state["scoring"] = len(self._scoring)
                state["scores"] += 1
                state["score"] = next(reversed(self._scoring.values())) if self._scoring else dict(data)
                self._log("SCORE", f"Scored {data['task']} seed={data['seed']} · {_outcome(data)}", _result_style(data))
            elif event == "agent":
                self._agent(data["event"])

    def _agent(self, event: dict[str, Any]) -> None:
        """Extract readable activity and output from already-redacted CLI events."""
        kind = event.get("type", "")
        item = event.get("item")
        state = self._state
        state["agent_seen"] = time.monotonic()
        if isinstance(item, dict):
            item_kind = item.get("type", "activity")
            status = item.get("status") or kind.removeprefix("item.")
            detail = item.get("command") or item.get("text") or item.get("tool") or ""
            if item_kind == "file_change":
                detail = ", ".join(str(change.get("path", "")) for change in item.get("changes", [])
                                   if isinstance(change, dict))
            if item_kind == "reasoning":
                detail = "Agent working"
            label = f"{item_kind.replace('_', ' ')} · {status.replace('_', ' ')}"
            if item_kind == "command_execution":
                label = "Command running" if kind == "item.started" else "Command failed" if item.get("exit_code") not in (None, 0) else "Command completed"
            state.update(agent=_text(detail), agent_status=_text(label))
            if item_kind == "agent_message" and kind == "item.completed":
                state["agent_message"] = _text(detail)
                self._log("AGENT", f"Agent: {_text(detail, 500)}", "magenta")
            elif item_kind == "command_execution" and kind in {"item.started", "item.completed"}:
                code = item.get("exit_code")
                style = "red" if code not in (None, 0) or status == "failed" else "blue"
                label = f"exit={code}" if kind == "item.completed" else "running"
                self._log("TOOL", f"Command {label} · {_text(detail)}", style)
                output = item.get("aggregated_output")
                if kind == "item.completed" and isinstance(output, str) and output.strip():
                    self._log("OUTPUT", _text(output[-1800:], 500), "dim blue")
            elif item_kind in {"file_change", "mcp_tool_call", "web_search", "plan", "error"} and kind == "item.completed":
                self._log("ERROR" if item_kind == "error" else "FILES" if item_kind == "file_change" else "TOOL",
                          f"{item_kind.replace('_', ' ')} · {status} · {_text(detail)}",
                          "red" if status == "failed" or item_kind == "error" else "blue")
        elif kind in {"turn.started", "turn.completed", "turn.failed", "error"}:
            state.update(agent_status=kind.replace(".", " "), agent="Waiting for next event")
            if kind in {"turn.failed", "error"}:
                state["agent"] = _text(event.get("message") or event.get("error") or "See codex.jsonl")
                self._log("ERROR", f"Agent {kind} · {state['agent']}", "red")

    def _snapshot(self) -> tuple[dict[str, Any], list[dict[str, Any]], list[dict[str, Any]], list[_Entry]]:
        with self._lock:
            return dict(self._state), list(self._active.values()), list(self._history), list(self._logs)

    def render(self) -> RenderableType:
        """Build a responsive frame; also usable for a static preview without a run."""
        state, active, history, logs = self._snapshot()
        width, height = self.console.size
        narrow = width < 100
        now = time.monotonic()
        started = state.get("design_started")
        elapsed = state.get("design_elapsed", now - started if started is not None else 0)
        episode = active[-1] if active else state.get("score") or state.get("last_trial")
        phase_style = "red" if state["phase"] in {"Error", "Interrupted"} or state["phase"].startswith("Run ") and state["phase"] != "Run completed" else "green" if state["phase"] == "Run completed" else "cyan"

        header = Table.grid(expand=True)
        header.add_column(ratio=1)
        header.add_column(justify="right")
        header.add_row(Text("MobilizeAnything / Coding", style="bold cyan"),
                       Text(f" {state['phase']}  ·  {_clock(now - self._started)} ", style=f"bold {phase_style}"))
        header.add_row(Text(f"{self.config.suite}  ·  {self.config.layout}/{self.config.style}", style="dim"),
                       Text(f"{self.config.model}  ·  {self.config.robot_kind}", style="dim"))
        rail = Text()
        for index, name in enumerate(("Prepare", "Design", "Freeze", "Score", "Done")):
            if index:
                rail.append("  ›  ", style="dim")
            rail.append(name, style=f"bold {phase_style}" if index == state["stage"] else "green" if index < state["stage"] else "dim")

        for key, total, completed, amount in (
            ("time", self.config.wall_seconds, elapsed, f"{_clock(elapsed)} / {_clock(self.config.wall_seconds)}"),
            ("trials", self.config.max_trials, state["trials"], f"{state['trials']} / {self.config.max_trials}"),
            ("episode", self.config.episode_seconds, episode.get("simulated_seconds", 0) if episode else 0,
             f"{episode.get('simulated_seconds', 0):.2f} / {self.config.episode_seconds:g} s" if episode else "no episode yet"),
            ("scores", state.get("score_total", 1), state["scores"],
             f"{state['scores']} / {state['score_total']}" if "score_total" in state else "after design"),
        ):
            self._meters.update(self._tasks[key], total=total, completed=completed, amount=amount)
        counters = Text(f"{len(active)} active  ·  {state['finished']} finished  ·  {state['successes']} successful trials", style="dim")
        if state["scoring"]:
            counters.append(f"  ·  {state['scoring']} scoring")
        episode_detail = (f"{episode['task']} · seed {episode['seed']} · {episode.get('steps', 0)} steps · "
                          f"reward {episode.get('reward', '—')} · "
                          f"{episode.get('status') or episode.get('stop_reason', 'scoring')}" if episode else "Waiting for a simulator trial")
        episode_line = Text(episode_detail, style="dim", overflow="ellipsis", no_wrap=True)
        age = f"{int(now - state['agent_seen'])}s since event" if "agent_seen" in state else "no events yet"
        agent = Group(
            Text(state["agent_status"], style="bold magenta", overflow="ellipsis", no_wrap=True),
            Text(state["agent"], overflow="ellipsis", no_wrap=True),
            Text(age, style="dim"),
            Text("Latest message", style="dim"),
            Text(state.get("agent_message", "No agent message yet"), overflow="ellipsis", no_wrap=True),
        )
        if narrow:
            agent = Text(f"Agent · {state['agent_status']} · {state['agent']}", style="magenta", overflow="ellipsis", no_wrap=True)
            body: RenderableType = Panel(Group(self._meters, counters, episode_line, agent), title="Progress", border_style="cyan", box=box.ROUNDED)
        else:
            body = Table.grid(expand=True, padding=(0, 1))
            body.add_column(ratio=3)
            body.add_column(ratio=2)
            body.add_row(Panel(Group(self._meters, counters, episode_line), title="Progress", border_style="cyan", box=box.ROUNDED, height=8),
                         Panel(agent, title="Agent activity", border_style="magenta", box=box.ROUNDED, height=8))

        parts: list[RenderableType] = [header, rail, body]
        if height >= 22 and width >= 60:
            count = 1 if height < 24 else 2 if height < 30 else 3
            rows = list(reversed(active)) + list(reversed(history))
            table = Table(expand=True, box=box.SIMPLE, padding=(0, 1), show_edge=False)
            for name in ("Trial", "Task", "Seed", "Sim / steps", "Reward", "Result"):
                table.add_column(name, no_wrap=True, overflow="ellipsis", ratio=1 if name == "Task" else None)
            for row in rows[:count]:
                status = row.get("status") or row.get("stop_reason", "unknown")
                reward = "—" if row.get("reward") is None else f"{row['reward']:.4g}"
                table.add_row(str(row["trial"]), _text(row.get("task") or "unknown"), str(row["seed"]),
                              f"{row.get('simulated_seconds', 0):.2f}s / {row.get('steps', 0)}", reward,
                              Text("success" if row.get("success") is True else status,
                                   style="cyan" if row.get("status") else _result_style(row)))
            if not rows:
                table.add_row("—", "Waiting for the first trial", "—", "—", "—", "waiting")
            parts.append(Panel(table, title="Recent trials", border_style="bright_black", box=box.ROUNDED))

        # Leave enough rows for the footer and borders, even on short terminals.
        used = sum(len(self.console.render_lines(part, self.console.options)) for part in parts)
        log_rows = max(1, height - used - 3)
        log_table = Table.grid(expand=True, padding=(0, 1))
        log_table.add_column(width=8, style="dim", no_wrap=True)
        log_table.add_column(width=7, no_wrap=True)
        log_table.add_column(ratio=1, no_wrap=True, overflow="ellipsis")
        for entry in logs[-log_rows:]:
            log_table.add_row(_clock(entry.elapsed), Text(entry.category, style=entry.style), Text(entry.message))
        if not logs:
            log_table.add_row("00:00", "INFO", "Waiting for runner events")
        parts.append(Panel(log_table, title="Activity log", border_style="bright_black", box=box.ROUNDED))
        parts.append(Text(f"Logs: {self.config.sandbox_dir / 'private/codex.jsonl'}", style="dim", overflow="ellipsis", no_wrap=True))
        return Group(*parts)

    def _render(self, *, heartbeat: bool = False) -> None:
        if self._display is not None:
            self._display.update(self.render(), refresh=True)
            return
        with self._lock:
            pending = list(self._pending)
            self._pending.clear()
        for entry in pending:
            print(f"[{_clock(entry.elapsed)}] {entry.category:<7} {entry.message}", file=self.stream, flush=True)
        if heartbeat:
            state, active, _, _ = self._snapshot()
            started = state.get("design_started")
            elapsed = state.get("design_elapsed", time.monotonic() - started if started is not None else 0)
            episode = active[-1] if active else state.get("score") or state.get("last_trial")
            detail = (f" | {episode['task']} seed={episode['seed']} sim={episode.get('simulated_seconds', 0):g}s" if episode else "")
            print(f"[{state['phase']}] design={elapsed:.0f}/{self.config.wall_seconds}s "
                  f"trials={state['trials']}/{self.config.max_trials} finished={state['finished']} "
                  f"successes={state['successes']} scores={state['scores']} | {_text(state['agent'])}{detail}",
                  file=self.stream, flush=True)

    def _refresh_loop(self) -> None:
        heartbeat = time.monotonic()
        while not self._stop.wait(.25):
            due = time.monotonic() - heartbeat >= 30
            self._render(heartbeat=due)
            if due:
                heartbeat = time.monotonic()
        self._render(heartbeat=True)

    def _loop(self) -> None:
        """Restore cursor/streams on exit; a closed display cannot stop a run."""
        try:
            if self.live:
                with Live(self.render(), console=self.console, auto_refresh=False,
                          vertical_overflow="crop") as display:
                    self._display = display
                    self._refresh_loop()
            else:
                self._refresh_loop()
        except (OSError, ValueError):
            pass
        finally:
            self._display = None
