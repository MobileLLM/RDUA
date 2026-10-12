"""Run one registered simulation task with the standard VLM controller."""

from contextlib import ExitStack
from functools import partial
import inspect
import argparse
import json
import math
import os
from pathlib import Path
import time

from dotenv import load_dotenv

from controller.agents import ActorAgent, OpenAIAgentClient, PlannerAgent
from controller.simulation import run_episode
from controller.tools import ToolRegistry
from controller.tools.motion.joints import add_joint_tools
from controller.vlm import VLMController


def environment_context(env, info, *, task_suite, task, steps, control_timestep, camera_ids):
    """Expose the task instruction and public sensor/action contract only."""
    instruction = info.get("instruction")
    if not isinstance(instruction, str) or not instruction.strip():
        raise ValueError(f"Task {task!r} did not provide an instruction at reset")
    return {
        "task_suite": task_suite, "task_id": task, "description": instruction,
        "max_steps": steps, "control_timestep": control_timestep,
        "camera_ids": list(camera_ids), "joint_ids": list(env.joint_ids),
        "joint_ids_by_robot": {key: list(value) for key, value in env.joint_ids_by_robot.items()},
        "actions": {
            robot: {
                "ids": list(env.action_ids_by_robot[robot]), "low": space.low.tolist(),
                "high": space.high.tolist(), "dtype": str(space.dtype),
                "joint_target_ranges": {
                    joint: list(env.target_range(joint))
                    for joint in env.action_ids_by_robot[robot] if joint in env.joint_ids
                },
            } for robot, space in env.action_space.spaces.items()
        },
    }


def main(argv=None):
    load_dotenv(Path(__file__).resolve().parent / ".env", override=False)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task-suite", "--task_suite", required=True)
    parser.add_argument("--task", required=True)
    parser.add_argument("--model", default=os.environ.get("OPENAI_MODEL"))
    parser.add_argument("--actor-model", help="Defaults to --model")
    parser.add_argument("--model-timeout", type=float, default=90.0,
                        help="Model request timeout in seconds (default: 90)")
    parser.add_argument("--reasoning-effort", choices=("default", "none", "minimal", "low", "medium", "high", "xhigh"),
                        default="medium", help="Planner/actor reasoning effort (default: low); use default for models without this option")
    parser.add_argument("--actor-send-subgoal-start-images", action="store_true",
                        help="Send fixed subgoal start images to the actor (default: disabled)")
    parser.add_argument("--robot", type=Path, help="Defaults to the simulator's task robot")
    parser.add_argument("--mount", type=Path, help="Defaults to the simulator's task mount")
    parser.add_argument("--layout", default=None)
    parser.add_argument("--style", default=None)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--steps", type=int, default=1000)
    parser.add_argument("--control-timestep", type=float, default=0.05)
    parser.add_argument("--physics-timestep", type=float, default=0.00025)
    parser.add_argument("--camera", action="append", help="Repeat to select cameras; default: all task cameras")
    manipulation = parser.add_mutually_exclusive_group()
    manipulation.add_argument("--manipulation-config", type=Path,
                              help="Use an existing JSON ManipulationConfig instead of automatic setup")
    manipulation.add_argument("--joint-tools-only", action="store_true",
                              help="Skip manipulation service setup; expose only joint tools")
    parser.add_argument("--cache-dir", "--manipulation-output", type=Path, default=Path("./cache"),
                        help="Shared robot artifact cache (default: ./cache)")
    parser.add_argument("--manipulation-url", default="http://127.0.0.1:18765",
                        help="Manipulation service URL for automatic setup")
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--exit-on-end", action="store_true")
    parser.add_argument("--log-dir", type=Path)
    args = parser.parse_args(argv)
    if not args.model:
        parser.error("Provide --model or OPENAI_MODEL")
    if args.steps < 1:
        parser.error("--steps must be positive")
    if any(not math.isfinite(value) or value <= 0
           for value in (args.control_timestep, args.physics_timestep)):
        parser.error("Timesteps must be finite and positive")
    ratio = args.control_timestep / args.physics_timestep
    if ratio < 1 or not math.isclose(ratio, round(ratio), abs_tol=1e-7, rel_tol=0):
        parser.error("--control-timestep must be an integer multiple of --physics-timestep")

    os.environ.setdefault("MUJOCO_GL", "egl")
    from byorobotsim.envs.task.registry import TASK_REGISTRY
    from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

    if args.task_suite not in TASK_REGISTRY:
        parser.error(f"Unknown task suite {args.task_suite!r}; choose from {list(TASK_REGISTRY)}")
    tasks = {cls.TASK_ID: cls for cls in TASK_REGISTRY[args.task_suite]}
    if args.task not in tasks:
        parser.error(f"Task {args.task!r} is not in {args.task_suite!r}; choose from {list(tasks)}")

    parameters = inspect.signature(tasks[args.task]).parameters
    for option in ("robot", "mount"):
        parameter = parameters.get(option + "_path")
        if getattr(args, option) is None and parameter is not None and parameter.default is inspect.Parameter.empty:
            parser.error(f"Task {args.task!r} requires --{option}")

    with ExitStack() as stack:
        env = tasks[args.task](
            robot_path=args.robot, mount_path=args.mount, workspace_seed=args.seed,
            workspace_layout=args.layout, workspace_style=args.style,
            engine="mujoco", sim_config=SimulationConfig(headless=True, timestep=args.physics_timestep),
            gym_config=RobotGymnasiumConfig(
                control_timestep=args.control_timestep,
                max_episode_time_sec=args.steps * args.control_timestep,
                enable_visual=True, visual_observation_camera_ids=tuple(args.camera or ()),
                allow_privileged_obs=False, joint_action_space="absolute_joint",
            ),
        )
        stack.callback(env.close)
        obs, info = env.reset(seed=args.seed)
        camera_ids = tuple(args.camera or env.runtime.camera_ids)
        if not camera_ids:
            raise ValueError("The selected task has no camera observations for the VLM")
        context = environment_context(
            env, info, task_suite=args.task_suite, task=args.task, steps=args.steps,
            control_timestep=args.control_timestep, camera_ids=camera_ids,
        )
        viewer = None
        if not args.no_viewer:
            from controller.viewer.server import ControllerViewer
            viewer = stack.enter_context(ControllerViewer(host=args.host, port=args.port))
            print(f"Viewer: {viewer.url}", flush=True)
        observer = viewer
        if args.log_dir:
            from controller.viewer.recording import EpisodeRecorder
            observer = EpisodeRecorder(args.log_dir, observer=viewer)
            stack.callback(observer.close)
        registry = ToolRegistry()
        prepared = None
        from controller.simulation import camera_observation
        observation_adapter = partial(camera_observation, camera_ids=camera_ids)
        if args.manipulation_config:
            from controller.tools.manipulation import ManipulationConfig, create_manipulation_registry
            registry = create_manipulation_registry(ManipulationConfig(
                **json.loads(args.manipulation_config.read_text()),
            ))
            observation_adapter = partial(camera_observation, camera_ids=camera_ids, calibrated=True)
        elif not args.joint_tools_only:
            from controller.tools.manipulation import ExecutionConfig, setup_manipulation
            from controller.tools.manipulation.simulation import prepare_environment_robot, static_obstacles
            from manipulation_tools.client import ManipulationError
            started = time.monotonic()
            prepared = prepare_environment_robot(env, args.cache_dir)
            exported = time.monotonic()
            obstacles = static_obstacles(env)
            try:
                registry = setup_manipulation(
                    prepared=prepared, server_url=args.manipulation_url, scene=obstacles,
                    execution=ExecutionConfig(
                        chunks=1024, max_joint_angle_target_change=0.8,
                        joint_tolerance=0.003, max_settle_steps=120,
                        tool_position_tolerance=0.003, tool_rotation_tolerance=0.03,
                    ),
                )
            except ManipulationError as exc:
                raise RuntimeError(
                    f"Manipulation setup failed at {args.manipulation_url}: {exc}. "
                    "See docs/manipulation_server.md to start the service; "
                    "use --joint-tools-only to run without it."
                ) from exc
            observation_adapter = partial(camera_observation, camera_ids=camera_ids,
                                          calibrated=True, update_base=True)
            print(f"Manipulation ready; cache {exported - started:.2f}s; "
                  f"registration/scene {time.monotonic() - exported:.2f}s; "
                  f"assets: {prepared.directory}", flush=True)
        if viewer is not None and prepared is not None:
            viewer.configure_obstacles(obstacles)
            viewer.configure_robot(
                prepared.directory / "robot.urdf", world_from_base=prepared.world_from_base,
                joints=dict(zip(env.joint_ids, map(float, obs["joint_position"]), strict=True)),
            )
        initial_logical = {
            joint: -1.0 for spec in context["actions"].values()
            for joint in spec["ids"] if joint not in spec["joint_target_ranges"]
        }
        add_joint_tools(registry, context, initial_logical)
        reasoning_effort = None if args.reasoning_effort == "default" else args.reasoning_effort
        planner_client = OpenAIAgentClient(args.model, observer=observer, role="planner",
                                          reasoning_effort=reasoning_effort, timeout=args.model_timeout, max_retries=1)
        stack.callback(planner_client.close)
        actor_client = OpenAIAgentClient(args.actor_model or args.model, observer=observer, role="actor",
                                        reasoning_effort=reasoning_effort, timeout=args.model_timeout, max_retries=1)
        stack.callback(actor_client.close)
        controller = VLMController(
            context, planner=PlannerAgent(planner_client), actor=ActorAgent(
                actor_client, send_subgoal_start_images=args.actor_send_subgoal_start_images,
            ),
            tools=registry, observer=observer, initial_logical_actions=initial_logical,
            joint_feedback_gain=0.1, joint_feedback_limit=0.08,
        )
        episode_started = time.monotonic()
        report = run_episode(env, controller, obs, info, observer=observer,
                             observation_adapter=observation_adapter)
        histories = [entry.get("tool_history", ()) for entry in controller.state.episode_history
                     if entry["event"] in {"finish", "replan"}]
        calls = {item["call_id"]: item for history in [*histories, controller.state.tool_history]
                 for item in history}
        report.update(
            wall_seconds=time.monotonic() - episode_started,
            model_calls={"planner": planner_client._request_id, "actor": actor_client._request_id},
            tool_calls={name: sum(item["tool"] == name for item in calls.values())
                        for name in sorted({item["tool"] for item in calls.values()})},
        )
        print(json.dumps(report, indent=4), flush=True)
        if args.log_dir:
            (args.log_dir / "report.json").write_text(json.dumps(report, indent=4) + "\n")
        if viewer and not args.exit_on_end:
            print("Episode ended; press Ctrl+C to close the viewer.", flush=True)
            try:
                while True:
                    time.sleep(0.25)
            except KeyboardInterrupt:
                pass
        return report


if __name__ == "__main__":
    main()
