"""BYORobotSim adapter. All simulator access stays in this worker."""

import math
from pathlib import Path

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
                    for joint in env.action_ids_by_robot[robot]
                    if joint in env.joint_ids and joint not in env.robot.gripper_controls
                },
                "gripper_ids": [name for name in env.action_ids_by_robot[robot]
                                if name in env.robot.gripper_controls],
            } for robot, space in env.action_space.spaces.items()
        },
    }


class BYORobotSimEnvironment:
    def __init__(self, options, asset_directory):
        from byorobotsim.envs.task.registry import TASK_REGISTRY
        from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

        self.env = None
        self.description = None
        self.obstacles = None
        suite, task = options["task_suite"], options["task"]
        tasks = {cls.TASK_ID: cls for cls in TASK_REGISTRY.get(suite, ())}
        if task not in tasks:
            raise ValueError(f"Unknown task {suite}/{task}; available tasks: {list(tasks)}")
        control = options.get("control_timestep", 0.05)
        physics = options.get("physics_timestep", 0.00025)
        steps = options.get("steps", 1000 if suite == "door_manipulation" else 600)
        if any(not math.isfinite(v) or v <= 0 for v in (control, physics, steps)):
            raise ValueError("Timesteps and steps must be finite and positive")
        if control < physics or not math.isclose(control / physics, round(control / physics), abs_tol=1e-7, rel_tol=0):
            raise ValueError("control_timestep must be an integer multiple of physics_timestep")
        if type(steps) is not int:
            raise ValueError("steps must be an integer")
        seed = options.get("seed", 0)
        cameras = options.get("cameras", [])
        try:
            self.env = tasks[task](
                robot_path=Path(options["robot"]) if options.get("robot") else None,
                mount_path=Path(options["mount"]) if options.get("mount") else None,
                workspace_seed=seed, workspace_layout=options.get("layout"), workspace_style=options.get("style"),
                engine="mujoco", sim_config=SimulationConfig(headless=True, timestep=physics),
                gym_config=RobotGymnasiumConfig(
                    control_timestep=control, max_episode_time_sec=steps * control,
                    enable_visual=True, visual_observation_camera_ids=tuple(cameras),
                    image_size=options.get("image_size", 512),
                    allow_privileged_obs=False, joint_action_space="absolute_joint",
                ),
            )
            obs, info = self.env.reset(seed=seed)
            self.cameras = cameras or list(self.env.runtime.camera_ids)
            if not self.cameras:
                raise ValueError("The selected task has no cameras")
            self.context = environment_context(self.env, info, task_suite=suite, task=task, steps=steps,
                                               control_timestep=control, camera_ids=self.cameras)
            self.context["benchmark"] = {"name": "byorobotsim", "seed": seed}
            import yaml
            hardware = Path(options["robot"]) if options.get("robot") else None
            document = yaml.safe_load(hardware.read_text()) if hardware and hardware.suffix in {".yaml", ".yml"} else {}
            self.manipulation = (document or {}).get("manipulation") or {}
            if not isinstance(self.manipulation, dict):
                raise ValueError("Robot manipulation metadata must be a mapping")
            self.tool_link = self.manipulation.get("tool_link")
            if self.tool_link is None and self.manipulation.get("gripper") is not None:
                from controller.tools.manipulation.grippers import gripper_tool_link
                self.tool_link = gripper_tool_link(self.env.robot, self.manipulation["gripper"])
            if options.get("export_robot", True):
                from controller.tools.manipulation.simulation import prepare_environment_robot, static_obstacles
                prepared = prepare_environment_robot(self.env, options.get("cache_dir", asset_directory),
                                                     manipulation=self.manipulation)
                self.description = {"registration": prepared.registration, "metadata": prepared.metadata,
                                    "world_from_base": prepared.world_from_base}
                self.tool_link = prepared.registration["tool_link"]
                if options.get("export_scene", True):
                    self.obstacles = static_obstacles(self.env)
            from evaluation.logger.config import configuration_value
            self.resolved_config = configuration_value({
                "robots": self.env.robots, "mounts": self.env.mounts_by_robot,
                "initial_pose": self.env.initial_pose, "workspace_selection": self.env.workspace_selection,
                "task": self.env.task_document,
                "control_timestep": control, "physics_timestep": physics, "steps": steps,
                "seed": seed, "cameras": self.cameras, "image_size": self.env.gym_config.image_size,
            })
            self.initial = self.observation(obs)
            self.initial_info = self.info(info)
        except BaseException:
            self.close()
            raise

    @staticmethod
    def info(info):
        # Task metrics and hidden object state never enter the controller process.
        return {key: bool(info[key]) for key in ("success", "failure") if key in info}

    def observation(self, obs):
        from controller.simulation import camera_observation
        public = {key: obs[key] for key in ("joint_position", "joint_velocity") if key in obs}
        return camera_observation(self.env, public, camera_ids=self.cameras, calibrated=True, update_base=True,
                                  tool_link=self.tool_link)

    def step(self, action):
        if not self.env.action_space.contains(action):
            raise ValueError("Action is outside the benchmark action space")
        obs, reward, terminated, truncated, info = self.env.step(action)
        return {"observation": self.observation(obs), "reward": float(reward),
                "terminated": bool(terminated), "truncated": bool(truncated), "info": self.info(info)}

    def close(self):
        if self.env is not None:
            self.env.close()
            self.env = None
