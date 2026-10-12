"""Run one bounded episode, recording the stage before potentially failing work."""

from __future__ import annotations

import copy
from collections.abc import Mapping
import importlib.util
import json
import math
from pathlib import Path
from random import Random
import sys
import time

import numpy as np
from .catalog import validate_modules
from .video import ObservationVideos


def jsonable(value):
    """Convert simulator arrays to strict JSON, representing nonfinite values as null."""
    if isinstance(value, dict):
        return {str(key): jsonable(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [jsonable(item) for item in value]
    if isinstance(value, np.ndarray):
        return jsonable(value.tolist())
    if isinstance(value, np.generic):
        return jsonable(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    return str(value)


def write_json(path, value):
    """Atomically publish a report so a timeout does not leave partial JSON."""
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(jsonable(value), indent=4, allow_nan=False) + "\n")
    temporary.replace(path)


def run_episode(request, output):
    """Validate inputs, construct a fresh environment/controller, and execute one episode."""
    from byorobotsim.envs.task.registry import task_class
    from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
    from byorobotsim.sim.core import CompositeRobot, RobotSpec, load_robot_mounts, resolve_workspace
    from byorobotsim.sim.core.document_validation import load_validated_document
    from byorobotsim.sim.gym.task import compose_task_workspace
    import byorobotsim

    started = time.monotonic()
    output = Path(output)
    report = {
        "task_id": request["task"]["id"], "seed": request["seed"],
        "status": "running", "stage": "input", "success": False,
        "steps": 0, "return": 0.0, "estimated_work_j": 0.0,
        "effort_efficiency": None, "module_cost": None, "errors": [],
    }
    env = None
    trace = None
    videos = None

    stage_started = time.monotonic()
    report["timings_sec"] = {}

    def stage(name):
        """Persist current progress for timeout and native-crash diagnostics."""
        nonlocal stage_started
        now = time.monotonic()
        previous = report["stage"]
        report["timings_sec"][previous] = report["timings_sec"].get(previous, 0.0) + now - stage_started
        stage_started = now
        report["stage"] = name
        write_json(output / "episode.json", report)

    try:
        files = {key: Path(value) for key, value in request["files"].items()}
        suite, task = request["suite"], request["task"]
        stage("robot_dsl")
        robot_document = load_validated_document(files["robot"], schema_name="robot.embodiment.schema.yaml")
        stage("mount_dsl")
        mount_document = load_validated_document(files["mount"], schema_name="robot.mount.schema.yaml")
        if any(instance["robot"] != "robot" for instance in mount_document["robots"].values()):
            raise ValueError("This baseline accepts one hardware file, referenced as robot")
        stage("inventory")
        counts = validate_modules(robot_document)
        report["module_counts"] = {key: value * len(mount_document["robots"]) for key, value in counts.items()}
        stage("robot_semantics")
        spec = RobotSpec.from_yaml(files["robot"])
        robot = CompositeRobot.from_spec(spec)
        stage("workspace")
        cls = task_class(task["task_id"])
        env_root = Path(byorobotsim.__file__).parent / "envs"
        task_paths = list((env_root / "task").rglob(task["task_id"] + ".yaml"))
        if len(task_paths) != 1:
            raise ValueError("Expected exactly one installed public task manifest")
        task_document = load_validated_document(task_paths[0], schema_name="task.schema.yaml")
        workspace_config = suite["workspaces"][task["workspace"]]
        if task_document["workspace_type"] != workspace_config["type"]:
            raise ValueError("Suite workspace type differs from the task's workspace type")
        workspace, _ = resolve_workspace(
            env_root / "workspace", workspace_config["type"],
            workspace_layout=workspace_config["layout"], workspace_style=workspace_config["style"],
            rng=Random(request["seed"]),
        )
        workspace = compose_task_workspace(workspace, task_document, task_paths[0])
        stage("mount_semantics")
        mounts_by_robot, initial_poses = {}, {}
        for robot_id, instance in mount_document["robots"].items():
            mounts_by_robot[robot_id] = load_robot_mounts(robot, workspace, instance["mounts"])
            positions = dict(robot.joint_pose_zero().positions_rad)
            positions.update(spec.initial_pose_rad)
            positions.update(instance.get("initial_pose_rad", {}))
            from byorobotsim.sim import JointPose
            initial_poses[robot_id] = JointPose(positions)
            robot.forward_kinematics(initial_poses[robot_id])
        camera_robot = robot
        if robot.cameras and len(mounts_by_robot) > 1:
            from byorobotsim.sim.gym.composition import compose_robots
            camera_robot, _, _, _ = compose_robots(
                {key: robot for key in mounts_by_robot}, workspace, mounts_by_robot, initial_poses,
            )
        camera_ids = tuple(camera.id for camera in (*camera_robot.cameras, *workspace.rendering.cameras))
        stage("environment_build")
        kwargs = {
            "robot_path": files["robot"], "mount_path": files["mount"],
            "workspace_layout": workspace_config["layout"], "workspace_style": workspace_config["style"],
            "workspace_seed": request["seed"], "engine": "mujoco",
            "sim_config": SimulationConfig(headless=True, timestep=suite["physics_timestep"]),
            "gym_config": RobotGymnasiumConfig(
                simulation_device=suite.get("simulation_device", "cpu"),
                enable_visual=bool(camera_ids), visual_observation_camera_ids=camera_ids,
                control_timestep=suite["control_timestep"],
                max_episode_time_sec=suite["max_steps"] * suite["control_timestep"],
                allow_privileged_obs=suite["allow_privileged_obs"], joint_action_space="absolute_joint",
            ),
        }
        if task["task_id"] == "point_reach":
            kwargs["target_seed"] = request["seed"]
        env = cls(**kwargs)
        report["module_cost"] = float(env.module_cost)
        stage("reset")
        obs, info = env.reset(seed=request["seed"])
        stage("video_encode")
        videos = ObservationVideos(output, suite["control_timestep"], camera_ids)
        report["videos"] = videos.metadata
        logged_obs = videos.append(obs)
        trace = (output / "trace.jsonl").open("w")
        trace.write(json.dumps(jsonable({"step": 0, "observation": logged_obs, "info": info})) + "\n")
        trace.flush()
        context = {
            "task_id": task["task_id"], "seed": request["seed"],
            "description": task_document["language"]["canonical"],
            "control_timestep": suite["control_timestep"],
            "max_steps": suite["max_steps"],
            "camera_ids": list(camera_ids),
            "joint_ids": list(env.joint_ids),
            "joint_ids_by_robot": {key: list(value) for key, value in env.joint_ids_by_robot.items()},
            "actions": {
                key: {"ids": list(env.action_ids_by_robot[key]), "low": space.low.tolist(),
                      "high": space.high.tolist(), "dtype": str(space.dtype),
                      "joint_target_ranges": {
                          joint_id: list(env.target_range(joint_id))
                          for joint_id in env.action_ids_by_robot[key] if joint_id in env.joint_ids
                      }}
                for key, space in env.action_space.spaces.items()
            },
        }
        write_json(output / "context.json", context)
        stage("controller_load")
        module_spec = importlib.util.spec_from_file_location("candidate_controller", files["controller"])
        module = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(module)
        stage("controller_init")
        controller = module.Controller(copy.deepcopy(context))
        if not callable(getattr(controller, "control", None)):
            raise TypeError("Controller must implement control(obs)")
        report["success"] = bool(info.get("success", False))
        previous_time = float(info["time_sec"])
        for step in range(1, suite["max_steps"] + 1):
            if report["success"] or bool(info.get("failure", False)):
                break
            stage("controller_control")
            action = controller.control(copy.deepcopy(obs))
            if getattr(controller, "done", False):
                report["controller_stop_reason"] = getattr(controller, "stop_reason", None)
                report["controller_done"] = True
                break
            stage("action_validation")
            if not isinstance(action, Mapping) or set(action) != set(env.action_space.spaces):
                raise ValueError("Action must contain exactly the declared robot instance IDs")
            action = {key: np.asarray(value, dtype=env.action_space[key].dtype) for key, value in action.items()}
            if any(not np.all(np.isfinite(value)) for value in action.values()) or not env.action_space.contains(action):
                raise ValueError("Action has wrong shape, nonfinite values, or values outside action bounds")
            stage("simulation_step")
            obs, reward, terminated, truncated, info = env.step(action)
            report["steps"] = step
            on_step = getattr(controller, "on_step", None)
            if callable(on_step):
                on_step(copy.deepcopy(obs))
            report["return"] += float(reward)
            stage("video_encode")
            logged_obs = videos.append(obs)
            stage("telemetry")
            now = float(info["time_sec"])
            dt = now - previous_time
            if not math.isfinite(dt) or dt <= 0:
                raise ValueError("Simulation time must advance by a finite positive interval")
            previous_time = now
            effort, velocity = np.asarray(obs["joint_effort"]), np.asarray(obs["joint_velocity"])
            if effort.shape != velocity.shape or not np.all(np.isfinite(effort)) or not np.all(np.isfinite(velocity)):
                raise ValueError("Invalid joint effort/velocity telemetry")
            work = float(np.sum(np.abs(effort * velocity))) * dt
            if not math.isfinite(work):
                raise ValueError("Nonfinite sampled mechanical work")
            report["estimated_work_j"] += work
            report["success"] = bool(info.get("success", False))
            report["terminated"], report["truncated"] = bool(terminated), bool(truncated)
            report["final_info"] = info
            report["effort_efficiency"] = float(info["effort_efficiency"])
            trace.write(json.dumps(jsonable({
                "step": step, "action": action, "observation": logged_obs, "reward": reward,
                "terminated": terminated, "truncated": truncated, "info": info,
                "estimated_work_j": report["estimated_work_j"],
            })) + "\n")
            trace.flush()
            if terminated or truncated or report["success"]:
                break
        report["final_info"] = info
        report["status"] = "completed"
        report["stop_reason"] = (
            "success" if report["success"] else "task_failure" if info.get("failure") else
            "terminated" if report.get("terminated") else "time_limit" if report.get("truncated") else
            "controller_done" if report.get("controller_done") else "step_limit"
        )
        on_episode_end = getattr(controller, "on_episode_end", None)
        if callable(on_episode_end):
            stage("controller_end")
            on_episode_end(report["stop_reason"], copy.deepcopy(obs))
        report["effort_efficiency"] = float(info["effort_efficiency"])
        stage("completed")
    except BaseException as exc:
        report["status"] = "error"
        report["success"] = False
        report["errors"].append({"stage": report["stage"], "type": type(exc).__name__, "message": str(exc)})
    finally:
        # Retain the failure stage while accounting for finalization separately.
        final_stage = report["stage"]
        stage("video_finalize")
        if trace is not None:
            trace.close()
        if videos is not None:
            try:
                videos.close()
            except Exception as exc:
                report["errors"].append({"stage": "video_finalize", "type": type(exc).__name__, "message": str(exc)})
                report["status"], report["success"] = "error", False
        stage("cleanup")
        if env is not None:
            try:
                env.close()
            except Exception as exc:
                report["errors"].append({"stage": "cleanup", "type": type(exc).__name__, "message": str(exc)})
                report["status"], report["success"] = "error", False
        stage(final_stage)
        report["simulated_time_sec"] = report["steps"] * request["suite"]["control_timestep"]
        report["wall_time_sec"] = time.monotonic() - started
        write_json(output / "episode.json", report)


if __name__ == "__main__":
    run_episode(json.loads(Path(sys.argv[1]).read_text()), sys.argv[2])
