"""Orchestration of a single coding experiment."""

from .config import RunConfig
from .cli.events import ProgressCallback, emit


def run(config: RunConfig, *, on_progress: ProgressCallback | None = None) -> None:
    """Run one design session, revoke its access, then freeze, evaluate, and report."""
    import json
    import os

    from .agent.auth import prepare_auth
    from .agent.session import launch_session
    from .sandbox import Sandbox
    from .evaluation import Evaluator
    from .task_suite import REPOSITORY_ROOT, TaskSuite
    from .services.simulation import SimulationService
    from .services.inference import InferenceGateway

    suite = None
    failure = None

    def session_outcome(reason: str) -> dict:
        """Read sanitized process metadata without loading private authentication state."""
        path = config.sandbox_dir / "private/session.json"
        return json.loads(path.read_text()) if path.exists() else {"exit_code": None, "stop_reason": reason}

    try:
        emit(on_progress, "phase", name="Preparing inputs and sandbox")
        emit(on_progress, "notice", message=f"Output: {config.output}")
        with Sandbox(config.sandbox_dir) as sandbox:
            suite = TaskSuite(config, sandbox)
            emit(on_progress, "phase", name="Checking sandbox isolation")
            sandbox.verify(
                imports=("byorobotsim.controller", "byorobotsim.sim.core.document_validation", "simulator")
                + (() if config.controller_api == "base" else ("byorobotsim.controller.backends.mujoco",)),
                forbidden_imports=("evaluation", "byorobotsim.envs", "byorobotsim.sim.engines")
                + (("byorobotsim.controller.motion", "byorobotsim.controller.planner",
                    "byorobotsim.controller.commands", "byorobotsim.controller.backends")
                   if config.controller_api == "base" else ()),
                hidden_paths=(REPOSITORY_ROOT,),
            )
            auth = prepare_auth(config, sandbox.agent_state)
            proxy = os.environ.get("HTTPS_PROXY") or os.environ.get("https_proxy")
            emit(on_progress, "phase", name="Starting simulator and inference services")
            with SimulationService(config, sandbox, suite, on_progress=on_progress), InferenceGateway(
                sandbox.sockets / "inference.sock", auth.destinations, upstream_proxy=proxy,
            ):
                emit(on_progress, "notice", message=f"Starting Codex ({auth.provider})")
                launch_session(config, sandbox, auth, on_progress=on_progress)
    except (Exception, KeyboardInterrupt) as exc:
        failure = exc
        raise
    finally:
        emit(on_progress, "phase", name="Design stopped; services closed")
        # Design processes and both service contexts have exited before finalization.
        if suite is not None:
            try:
                interrupted = isinstance(failure, KeyboardInterrupt)
                reason = "interrupted" if interrupted else "setup_error" if failure else "unknown"
                session = session_outcome(reason)
                if failure is not None and not interrupted:
                    session["launcher_error"] = type(failure).__name__
                report = Evaluator(config, suite, on_progress=on_progress).finalize(session, interrupted=interrupted)
                emit(on_progress, "phase", name=f"Run {report['status']}")
            except Exception as exc:
                if failure is None:
                    raise
                failure.add_note(f"Result finalization also failed: {type(exc).__name__}: {exc}")

    if on_progress is None:
        print(f"Run {report['status']}; results: {config.result_dir}", flush=True)
    emit(on_progress, "notice", message=f"Results: {config.result_dir}")
    if report["status"] != "completed":
        raise RuntimeError(f"Run {report['status']}; inspect {config.result_dir / 'report.json'}")
