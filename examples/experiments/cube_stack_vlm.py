"""Run cube_stack with manipulation tools and the browser agent-history viewer.

    uv run python -m examples.experiments.cube_stack_vlm --model MODEL
    uv run python -m examples.experiments.cube_stack_vlm --tool-check --exit-on-end
    uv run python -m examples.experiments.cube_stack_vlm --smoke --steps 3 --exit-on-end
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from functools import partial
import json
import os
from pathlib import Path
import time

from dotenv import load_dotenv

from controller.agents import ActorAgent, OpenAIAgentClient, PlannerAgent
from controller.agents.prompts import ACTOR_PROMPT, PLANNER_PROMPT
from controller.viewer.events import publish
from controller.simulation import run_episode
from controller.tools.motion.joints import add_joint_tools
from controller.vlm import VLMController
from controller.tools import ToolRegistry


INSTRUCTION = "Stack the red cube on top of the green cube."

CUBE_PLAN_GUIDANCE = """
Keep perception, grasp selection, pickup, transport, and release in ONE manipulation
subgoal, optionally followed by visual verification. Use concise subgoals with
observable success criteria. The actor already has detailed tool instructions;
do not repeat the tool recipe in the plan. Never finish while still holding the cube.
"""

CUBE_TOOL_GUIDANCE = """
Use the registered manipulation tools for this cube-stacking task:
Keep picking and placing in ONE manipulation subgoal, followed optionally by verification.
Plan to act, inspect the outcome, and correct failures; do not finish while still holding the cube.
1. Use one perceive call with cameras=[a listed camera] and texts=["red cube", "green cube"].
   Read each prompt's objects in the ordered results array. Batch prompts whenever
   multiple objects are needed from the same observation to share image encoding.
   Use returned points_ref values; missing depth or ambiguous detections require
   another observation, not invented coordinates.
2. For these upright, axis-aligned cubes, call grasp with the red cube points_ref
   and strategy="axis_aligned_box", then ik with the returned grasp_ref.
   Choose a reachable candidate using the returned grasp_indices mapping. Inspect
   the labeled segmentation and grasp previews alongside current camera images.
   Batch candidate checks in one ik call using grasp_ref and optional indices.
   To compare candidate paths, use trajectory with grasp_ref, indices, execute=false.
   Check the reachable candidates again with ik using support_points_ref=green
   points_ref and offset_world=[0,0,0.05]; also check release with offset_world=[0,0,0.02].
   Also check the source overhead pose with offset_world=[0,0,0.04].
   Choose a candidate feasible at contact, overhead, and destination before moving.
   Start with the earliest feasible candidate; proposals prioritize reachable radial approaches.
   Prefer a downward tilted approach with horizontal jaw closing axis, checking IK.
   Use modest clearances: excessive height can be unreachable for this compact arm.
   The compact arm may self-collide in a straight-down pose; try the tilted candidates
   first. Confidence alone does not establish feasibility.
3. Use trajectory for arm motion; it executes and continues truncated chunks
   automatically. Reach a pregrasp before approaching the chosen grasp pose.
   Use command_joints with empty joint_deltas to open/close the gripper, then lift
   and verify that the red cube follows the hand. Do not use joint nudges as a
   substitute for available trajectory planning.
   Use grasp_ref/grasp_index with offset_world=[0,0,0.04] for an overhead pregrasp,
   then the same references without offset for contact. Use speed_scale=0.35
   on the initial overhead move, contact approach, and lift. Close with
   command_joints grippers={"gripper":1}, steps=10, ramp_steps=6.
   Axial pregrasp_distance=0.08 is another option when reachable.
   Use cartesian=true on contact approach and every subsequent motion while holding
   the cube, including lift, transport and descent, and on the release retreat.
   This keeps the carried cube orientation stable along the path. The first move
   from the reset pose to overhead pregrasp may use cartesian=false.
   Lift with the same grasp references and offset_world=[0,0,0.04], keeping the
   gripper closed. If the red cube stays on the table, the grasp failed.
4. Refresh the green cube observation, transport above it, descend, release,
   retreat, and verify the stack. Use observed geometry and the grasp/object
   relation to choose placement targets; never invent a world-frame target.
   If the available outputs do not establish a placement pose, request replanning
   rather than claiming the task is solved.
   After verifying the lift, segment the green cube again. To transport, use
   trajectory with the ORIGINAL successful red grasp_ref/grasp_index,
   support_points_ref set to the new green points_ref, and offset_world=[0,0,0.05].
   For carrying and release use speed_scale=1. To descend, repeat with
   support_points_ref and offset_world=[0,0,0.02]. This leaves a small release
   gap and tolerates the object settling between the pads. This computes placement
   from measured clouds, preserving the grasp/object relationship. Open for 8 steps,
   retreat upward using the same placement target plus offset_world=[0,0,0.05],
   then allow at least 10 hold steps for settling before finishing. Do not re-grasp
   or re-segment the held red cube to replace the original grasp reference.
5. Keep perception and motion calls in the same pick/place subgoal when their
   artifact references are needed; previous subgoal history is also retained.
A grasp preview shows native pose axes, not gripper geometry or collision proof.
The default trajectory mode plans endpoint motion. cartesian=true instead requires
a continuous Cartesian path. Respect the reported collision scope. Tool success
is not task success.
"""


class ToolCheckAgents:
    """Exercise real segmentation, grasp, IK, and planning without executing motion."""

    def __init__(self, camera):
        self.camera = camera

    def plan(self, context):
        return {"subgoals": [{
            "id": "tool_check", "detail": "Check cube perception, grasping, IK, and trajectory planning.",
            "success_criteria": "All four service tools return usable results; no stacking claim.",
        }]}

    def decide(self, context):
        history = context.tool_history
        if history and history[-1]["status"] != "success":
            raise RuntimeError(f"Tool check failed: {history[-1]['tool']}: {history[-1]['error']}")
        if not history:
            name, args = "perceive", {"cameras": [self.camera], "texts": ["red cube", "green cube"], "max_objects": 4}
        elif len(history) == 1:
            objects = history[0]["output"]["results"][0]["objects"]
            if len(objects) != 1 or "points_ref" not in objects[0]:
                raise RuntimeError("Tool check requires exactly one red cube with calibrated depth")
            name, args = "grasp", {"points_ref": objects[0]["points_ref"], "top_k": 8}
        elif len(history) == 2:
            name, args = "ik", {"grasp_ref": history[1]["output"]["grasp_ref"]}
        elif len(history) == 3:
            output = history[2]["output"]
            indices = [output["grasp_indices"][item["index"]] for item in output["solutions"] if item["success"]]
            name, args = "trajectory", {"grasp_ref": output["grasp_ref"], "indices": indices, "execute": False}
        else:
            return {"action": "finish", "reason": "Segmentation, grasp, IK, and planning checked; no motion executed."}
        return {"action": "tool", "tool": name, "args": args}


def environment_context(env, *, camera_ids, steps, control_timestep):
    """Public action/observation metadata only; no simulator references."""
    return {
        "task_id": "cube_stack", "description": INSTRUCTION,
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


class SmokeAgents:
    """Deterministic hold commands test plumbing only, never claim stacking success."""

    def plan(self, context):
        return {"subgoals": [{"id": "smoke", "detail": "Exercise simulator and viewer updates.",
                              "success_criteria": "Smoke test stops at the step budget; no stacking claim."}]}

    def decide(self, context):
        return {"action": "tool", "tool": "command_joints",
                "args": {"joint_deltas": {}, "grippers": {}, "steps": 1}}


def keep_viewer_open(viewer, exit_on_end):
    if viewer and not exit_on_end:
        print("Episode ended; viewer stays open for inspection. Press Ctrl+C to close.", flush=True)
        try:
            while True:
                time.sleep(0.25)
        except KeyboardInterrupt:
            pass


def main(argv=None, *, task_id="cube_stack", default_cameras=("table_overview",),
         default_robot=None, default_mount=None, setup_function=None,
         plan_guidance=CUBE_PLAN_GUIDANCE, tool_guidance=CUBE_TOOL_GUIDANCE,
         workspace_options=None, environment_setup=None, tool_check_factory=ToolCheckAgents,
         default_steps=1000, controller_options=None):
    load_dotenv(Path(__file__).resolve().parents[2] / ".env", override=False)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default=os.environ.get("OPENAI_MODEL"))
    parser.add_argument("--actor-model", help="Defaults to --model")
    parser.add_argument("--actor-send-subgoal-start-images", action="store_true",
                        help="Send fixed subgoal start images to the actor (default: disabled)")
    parser.add_argument("--steps", type=int, default=default_steps)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--physics-timestep", type=float, default=0.00025,
                        help="MuJoCo integration step in seconds; small steps stabilize the lightweight wrist and grasp contacts")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--camera", action="append", help="Repeat to use multiple cameras; default table_overview")
    parser.add_argument("--robot", type=Path, default=default_robot)
    parser.add_argument("--mount", type=Path, default=default_mount)
    checks = parser.add_mutually_exclusive_group()
    checks.add_argument("--smoke", action="store_true", help="Real simulator, hold-only agents, no API calls")
    checks.add_argument("--tool-check", action="store_true",
                        help="Real SAM3/grasp/IK/trajectory planning calls, no model or motion execution")
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--log-dir", type=Path, help="Save model/tool events and camera snapshots for reproducible debugging")
    parser.add_argument("--exit-on-end", action="store_true", help="Close the viewer when the episode ends")
    parser.add_argument("--manipulation-config", type=Path, help="JSON kwargs for an already configured ManipulationConfig")
    parser.add_argument("--manipulation-url", default="http://127.0.0.1:18765",
                        help="Manipulation service for automatic setup (default: %(default)s)")
    parser.add_argument("--manipulation-output", type=Path,
                        default=Path("./.cache"),
                        help="Shared robot artifact cache (default: ./.cache), readable by the manipulation service")
    args = parser.parse_args(argv)
    if args.steps < 1:
        parser.error("--steps must be positive")
    if not args.smoke and not args.tool_check and not args.model:
        parser.error("Provide --model or OPENAI_MODEL (or use --smoke / --tool-check)")
    # Set before MuJoCo imports for offscreen rendering on Linux GPU machines.
    os.environ.setdefault("MUJOCO_GL", "egl")
    from byorobotsim.envs.task.registry import task_class
    from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

    camera_ids = tuple(args.camera or default_cameras)
    control_timestep = 0.05
    with ExitStack() as stack:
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
        env = task_class(task_id)(
            robot_path=args.robot, mount_path=args.mount, workspace_seed=args.seed,
            **(workspace_options or {}),
            engine="mujoco", sim_config=SimulationConfig(headless=True, timestep=args.physics_timestep),
            gym_config=RobotGymnasiumConfig(
                control_timestep=control_timestep, max_episode_time_sec=args.steps * control_timestep,
                enable_visual=True, visual_observation_camera_ids=camera_ids,
                allow_privileged_obs=False, joint_action_space="absolute_joint",
            ),
        )
        stack.callback(env.close)
        if environment_setup is not None:
            environment_setup(env)
        obs, info = env.reset(seed=args.seed)
        context = environment_context(env, camera_ids=camera_ids, steps=args.steps,
                                      control_timestep=control_timestep)
        context.update(task_id=task_id, description=info.get("instruction", INSTRUCTION))
        initial_logical = {
            joint: -1.0 for spec in context["actions"].values()
            for joint in spec["ids"] if joint not in spec["joint_target_ranges"]
        }
        registry = ToolRegistry()
        observation_adapter = None
        if viewer is not None:
            from examples.experiments.cube_stack_setup import sensor_observation
            observation_adapter = sensor_observation
        if args.manipulation_config:
            from controller.tools.manipulation import ManipulationConfig, create_manipulation_registry
            from examples.experiments.cube_stack_setup import sensor_observation
            registry = create_manipulation_registry(ManipulationConfig(
                **json.loads(args.manipulation_config.read_text()),
            ))
            observation_adapter = partial(sensor_observation, update_base=False)
        elif not args.smoke:
            from examples.experiments.cube_stack_setup import sensor_observation, setup_manipulation
            registry = (setup_function or setup_manipulation)(
                env, obs, server_url=args.manipulation_url,
                directory=args.manipulation_output,
            )
            observation_adapter = sensor_observation
        if viewer is not None:
            from tempfile import TemporaryDirectory
            from examples.experiments.cube_stack_setup import export_robot, sensor_observation
            if not args.smoke and not args.manipulation_config:
                from examples.experiments.cube_stack_setup import cached_setup
                scene_directory, _ = cached_setup(env, obs, args.manipulation_output)
            else:
                scene_directory = Path(stack.enter_context(TemporaryDirectory(prefix="controller-scene-")))
                export_robot(env.robot, scene_directory)
            viewer.configure_robot(
                scene_directory / "robot.urdf",
                world_from_base=sensor_observation(env, obs)["manipulation_obs"]["world_from_base"],
                joints=dict(zip(context["joint_ids"], map(float, obs["joint_position"]), strict=True)),
            )
        add_joint_tools(registry, context, initial_logical)
        if args.smoke:
            planner = actor = SmokeAgents()
        elif args.tool_check:
            planner = actor = tool_check_factory(camera_ids[0])
        else:
            planner_client = OpenAIAgentClient(args.model, observer=observer, role="planner")
            stack.callback(planner_client.close)
            actor_client = OpenAIAgentClient(args.actor_model or args.model, observer=observer, role="actor")
            stack.callback(actor_client.close)
            planner = PlannerAgent(planner_client, instructions=PLANNER_PROMPT + plan_guidance)
            actor = ActorAgent(
                actor_client, instructions=ACTOR_PROMPT + tool_guidance,
                send_subgoal_start_images=args.actor_send_subgoal_start_images,
            )
        controller = VLMController(context, planner=planner, actor=actor, tools=registry,
                                   initial_logical_actions=initial_logical, observer=observer,
                                   **({"joint_feedback_gain": 0.1, "joint_feedback_limit": 0.08}
                                      | (controller_options or {})))
        try:
            report = run_episode(env, controller, obs, info, observer=observer,
                                 observation_adapter=observation_adapter)
        except BaseException as exc:
            if args.log_dir:
                (args.log_dir / "report.json").write_text(json.dumps({
                    "reason": "interrupted" if isinstance(exc, KeyboardInterrupt) else "error",
                    "steps": controller.state.steps, "success": False,
                    "controller_status": controller.state.status,
                    "error_type": type(exc).__name__, "error": str(exc),
                }, indent=4) + "\n")
            print(f"Episode failed: {type(exc).__name__}: {exc}", flush=True)
            keep_viewer_open(viewer, args.exit_on_end)
            raise
        print(json.dumps(report, indent=4), flush=True)
        if args.log_dir:
            (args.log_dir / "report.json").write_text(json.dumps(report, indent=4) + "\n")
        keep_viewer_open(viewer, args.exit_on_end)
        return report


if __name__ == "__main__":
    main()
