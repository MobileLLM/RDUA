"""Run the standard controller through a benchmark-independent remote worker."""

import argparse
from contextlib import ExitStack
import json
import math
import os
import sys
from pathlib import Path
import time

import yaml

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dotenv import load_dotenv

from evaluation.config import ROOT, WORKERS, load_config, normalize_config
from evaluation.remote_env import RemoteEnvironment


def run(eval_config, args):
    """Evaluate an environment using runtime options from build_parser()."""
    config = normalize_config(eval_config)
    if not args.model:
        raise ValueError("Provide --model or OPENAI_MODEL")
    for value in (args.worker_timeout, args.model_timeout):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("Timeouts must be finite and positive")
    if args.scene and (args.joint_tools_only or args.manipulation_config):
        raise ValueError("--scene requires automatic manipulation")
    adapter, python = WORKERS.get(config["benchmark"], (None, None))
    adapter = args.worker_adapter or adapter
    if not adapter or ":" not in adapter:
        raise ValueError("Unknown benchmark; provide --worker-adapter module:factory")
    python = Path(args.worker_python or python or sys.executable).expanduser().absolute()
    if not python.is_file():
        raise ValueError(f"Worker Python not found: {python}")
    from controller.agents import ActorAgent, OpenAIAgentClient, PlannerAgent
    from controller.simulation import run_episode
    from controller.tools import ToolRegistry
    from controller.tools.motion.joints import add_joint_tools
    from controller.vlm import VLMController

    options = {key: value for key, value in config.items() if key != "benchmark"}
    options.update(export_robot=not args.joint_tools_only and not args.manipulation_config,
                   export_scene=args.scene is None, cache_dir=str(args.cache_dir.absolute()))
    log_dir = args.log_dir
    with ExitStack() as stack:
        env = stack.enter_context(RemoteEnvironment(options=options, python=python,
                                                    adapter=adapter, timeout=args.worker_timeout))
        viewer = None
        if not args.no_viewer:
            from controller.viewer.server import ControllerViewer
            viewer = stack.enter_context(ControllerViewer(host=args.host, port=args.port))
            print("Viewer: " + viewer.url, flush=True)
        observer = viewer
        if log_dir:
            from controller.viewer.recording import EpisodeRecorder
            log_dir = Path(log_dir)
            observer = EpisodeRecorder(log_dir, observer=viewer)
            stack.callback(observer.close)
            (log_dir / "eval_config.yaml").write_text(yaml.safe_dump(config, sort_keys=False, indent=4))
            (log_dir / "run_args.json").write_text(json.dumps(vars(args), default=str, indent=4) + "\n")
        registry = ToolRegistry()
        if args.manipulation_config:
            from controller.tools.manipulation import ManipulationConfig, create_manipulation_registry
            registry = create_manipulation_registry(ManipulationConfig(
                **json.loads(args.manipulation_config.read_text())))
        elif not args.joint_tools_only:
            from controller.tools.manipulation import ExecutionConfig, RobotDescription, prepare_robot, setup_manipulation
            if env.robot_description is None:
                raise ValueError("Worker did not supply a robot description for automatic manipulation")
            prepared = prepare_robot(robot=RobotDescription(**env.robot_description),
                                     cache_dir=args.cache_dir)
            obstacles = json.loads(args.scene.read_text()) if args.scene else env.obstacles
            registry = setup_manipulation(prepared=prepared,
                                          server_url=args.manipulation_url, scene=obstacles,
                                          execution=ExecutionConfig(
                                              chunks=args.chunks,
                                              max_joint_angle_target_change=args.max_joint_angle_target_change,
                                              joint_tolerance=args.joint_tolerance,
                                              max_settle_steps=args.max_settle_steps,
                                              tool_position_tolerance=args.tool_position_tolerance,
                                              tool_rotation_tolerance=args.tool_rotation_tolerance,
                                          ))
            if viewer:
                viewer.configure_robot(prepared.directory / "robot.urdf", world_from_base=prepared.world_from_base,
                                       joints=dict(zip(env.context["joint_ids"], env.initial_observation["joint_position"])))
                if obstacles:
                    viewer.configure_obstacles(obstacles)
        initial_logical = {joint: -1.0 for spec in env.context["actions"].values()
                           for joint in spec["ids"] if joint not in spec["joint_target_ranges"]}
        add_joint_tools(registry, env.context, initial_logical)
        effort = args.reasoning_effort
        clients = {}
        for role in ("planner", "actor"):
            clients[role] = OpenAIAgentClient(
                (args.actor_model if role == "actor" else None) or args.model,
                observer=observer, role=role, reasoning_effort=None if effort == "default" else effort,
                timeout=args.model_timeout, max_retries=1,
            )
            stack.callback(clients[role].close)
        controller = VLMController(
            env.context, planner=PlannerAgent(clients["planner"]),
            actor=ActorAgent(clients["actor"], send_subgoal_start_images=args.actor_send_subgoal_start_images),
            tools=registry, observer=observer, initial_logical_actions=initial_logical,
            joint_feedback_gain=args.joint_feedback_gain, joint_feedback_limit=args.joint_feedback_limit,
        )
        start = time.monotonic()
        report = run_episode(env, controller, env.initial_observation, env.initial_info, observer=observer)
        histories = [entry.get("tool_history", ()) for entry in controller.state.episode_history
                     if entry["event"] in {"finish", "replan"}]
        calls = {item["call_id"]: item for history in [*histories, controller.state.tool_history] for item in history}
        report.update(wall_seconds=time.monotonic() - start, task=env.context["task_id"],
                      task_suite=env.context["task_suite"], benchmark=env.context.get("benchmark", {}),
                      model_calls={role: client._request_id for role, client in clients.items()},
                      tool_calls={name: sum(item["tool"] == name for item in calls.values())
                                  for name in sorted({item["tool"] for item in calls.values()})})
        print(json.dumps(report, indent=4), flush=True)
        if log_dir:
            (log_dir / "report.json").write_text(json.dumps(report, indent=4) + "\n")
        if viewer and not args.exit_on_end:
            print("Episode ended; press Ctrl+C to close the viewer.", flush=True)
            try:
                while True:
                    time.sleep(0.25)
            except KeyboardInterrupt:
                pass
        return report


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--eval-config", "--eval_config", type=Path, required=True,
                        help="YAML environment settings only")
    parser.add_argument("--worker-python", type=Path, help="Simulator interpreter; defaults to the benchmark environment")
    parser.add_argument("--worker-adapter", help="Override worker factory (module:factory)")
    parser.add_argument("--worker-timeout", type=float, default=180)
    parser.add_argument("--model", default=os.environ.get("OPENAI_MODEL"))
    parser.add_argument("--actor-model")
    parser.add_argument("--model-timeout", type=float, default=90)
    parser.add_argument("--reasoning-effort", default="medium",
                        choices=("default", "none", "minimal", "low", "medium", "high", "xhigh"))
    parser.add_argument("--actor-send-subgoal-start-images", action="store_true")
    parser.add_argument("--joint-feedback-gain", type=float, default=0.1)
    parser.add_argument("--joint-feedback-limit", type=float, default=0.08)
    manipulation = parser.add_mutually_exclusive_group()
    manipulation.add_argument("--joint-tools-only", action="store_true")
    manipulation.add_argument("--manipulation-config", type=Path)
    parser.add_argument("--manipulation-url", default="http://127.0.0.1:18765")
    parser.add_argument("--cache-dir", type=Path, default=ROOT / ".cache")
    parser.add_argument("--scene", type=Path, help="JSON static obstacle override for automatic manipulation")
    parser.add_argument("--chunks", type=int, default=1024)
    parser.add_argument("--max-joint-angle-target-change", type=float, default=0.8)
    parser.add_argument("--joint-tolerance", type=float, default=0.003)
    parser.add_argument("--max-settle-steps", type=int, default=120)
    parser.add_argument("--tool-position-tolerance", type=float, default=0.003)
    parser.add_argument("--tool-rotation-tolerance", type=float, default=0.03)
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--exit-on-end", action="store_true")
    parser.add_argument("--log-dir", type=Path)
    return parser


def main(argv=None):
    load_dotenv(ROOT / ".env", override=False)
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return run(load_config(args.eval_config), args)
    except (ValueError, RuntimeError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
