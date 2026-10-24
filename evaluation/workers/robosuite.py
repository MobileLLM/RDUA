"""Standalone robosuite worker with absolute joint actions and calibrated RGB-D."""

import os
from pathlib import Path
import random

import numpy as np

from controller.tools.manipulation.preparation import mujoco_static_obstacles
from evaluation.workers.libero_pro import LiberoEnvironment


ROBOTS = {"panda": "Panda", "ur5": "UR5e", "ur5e": "UR5e", "iiwa": "IIWA"}
SUITE_TASKS = ("Lift", "Stack", "NutAssembly", "PickPlace", "Door")
TASK_INSTRUCTIONS = {
    "Lift": "Grasp the cube and lift it off the table.",
    "Stack": "Stack the red cube on top of the green cube and release it.",
    "NutAssembly": "Place the square nut on the square peg and the round nut on the round peg.",
    "NutAssemblySingle": "Place the nut on its matching peg.",
    "NutAssemblySquare": "Place the square nut on the square peg.",
    "NutAssemblyRound": "Place the round nut on the round peg.",
    "PickPlace": "Place all four objects in their matching compartments in the target bin.",
    "PickPlaceSingle": "Place the object in its matching compartment in the target bin.",
    "PickPlaceMilk": "Place the milk carton in its matching compartment in the target bin.",
    "PickPlaceBread": "Place the bread in its matching compartment in the target bin.",
    "PickPlaceCereal": "Place the cereal box in its matching compartment in the target bin.",
    "PickPlaceCan": "Place the can in its matching compartment in the target bin.",
    "Door": "Turn the door handle to release the latch, then open the door.",
}


def robot_name(value):
    if not isinstance(value, str) or value.lower() not in ROBOTS:
        raise ValueError("Unknown robosuite robot {!r}; choose panda, ur5 (UR5e), or iiwa".format(value))
    return ROBOTS[value.lower()]


def task_name(value):
    if isinstance(value, str):
        for name in TASK_INSTRUCTIONS:
            if name.lower() == value.lower():
                return name
    raise ValueError("Unknown robosuite task {!r}; choose from {}".format(value, list(TASK_INSTRUCTIONS)))


class RobosuiteEnvironment(LiberoEnvironment):
    """Reuse the robosuite 1.4 camera, Panda export, and absolute-control adapter.

    No LIBERO package or dataset is imported. All supported arms use the same
    PandaGripper, including UR5e and IIWA, to share the calibrated grasp profile.
    """

    def __init__(self, options, asset_directory):
        self.env = None
        defaults = {"task_suite": "robosuite", "task": "Lift", "robot": "panda", "seed": 0,
                    "steps": 300, "settle_steps": 10, "control_frequency": 20,
                    "image_size": 256, "cameras": ["agentview", "robot0_eye_in_hand"]}
        unknown = set(options) - set(defaults) - {"export_robot", "export_scene", "cache_dir"}
        if unknown:
            raise ValueError("Unknown robosuite options: {}".format(sorted(unknown)))
        options = dict(defaults, **options)
        if options["task_suite"] != "robosuite":
            raise ValueError("task_suite must be robosuite")
        options["task"] = task_name(options["task"])
        options["robot"] = robot_name(options["robot"])
        for key in ("steps", "control_frequency", "image_size", "seed", "settle_steps"):
            minimum = 0 if key in ("seed", "settle_steps") else 1
            if type(options[key]) is not int or options[key] < minimum:
                raise ValueError(key + " must be an integer >= " + str(minimum))
        cameras = options["cameras"]
        if (not isinstance(cameras, list) or not cameras
                or any(not isinstance(name, str) or not name for name in cameras)
                or len(set(cameras)) != len(cameras)):
            raise ValueError("cameras must be a nonempty list of unique camera names")
        self.options = options
        self.directory = Path(asset_directory)
        os.environ.setdefault("MUJOCO_GL", "egl")
        import robosuite
        import robosuite.macros as macros
        from robosuite.controllers import load_controller_config

        if robosuite.__version__ != "1.4.0":
            raise ValueError("Install the pinned benchmark/robosuite-requirements.txt in the worker environment")
        macros.IMAGE_CONVENTION = "opencv"
        seed = options["seed"]
        random.seed(seed)
        np.random.seed(seed)
        self.cameras = cameras
        self.steps = 0
        self.max_steps = options["steps"]
        try:
            self.env = robosuite.make(
                env_name=options["task"], robots=options["robot"], gripper_types="PandaGripper",
                controller_configs=load_controller_config(default_controller="JOINT_POSITION"),
                has_renderer=False, has_offscreen_renderer=True, use_camera_obs=True,
                use_object_obs=False, camera_names=cameras, camera_depths=True,
                camera_heights=options["image_size"], camera_widths=options["image_size"],
                control_freq=options["control_frequency"],
                horizon=self.max_steps + options["settle_steps"], reward_shaping=False,
            )
            self.env.reset()
            self.robot = self.env.robots[0]
            self.model = self.env.sim.model
            self.joints = list(self.robot.robot_model.joints)
            ids = [self.model.joint_name2id(name) for name in self.joints]
            self.limits = np.asarray([self.model.jnt_range[j] for j in ids])
            if not np.all(self.model.jnt_limited[ids]) or np.any(self.limits[:, 1] <= self.limits[:, 0]):
                raise ValueError("The joint adapter requires finite physical joint limits")
            self.qpos_indices = np.asarray([self.model.jnt_qposadr[j] for j in ids])
            self.qvel_indices = np.asarray([self.model.jnt_dofadr[j] for j in ids])
            self.gripper_qpos_indices = {
                name: int(self.model.jnt_qposadr[self.model.joint_name2id(name)])
                for name in self.robot.gripper.joints
            }
            self.gripper_qvel_indices = {
                name: int(self.model.jnt_dofadr[self.model.joint_name2id(name)])
                for name in self.robot.gripper.joints
            }
            self.gripper_joint_ranges = {
                name: self.model.jnt_range[self.model.joint_name2id(name)].tolist()
                for name in self.robot.gripper.joints
            }
            self._configure_control()
            for _ in range(options["settle_steps"]):
                self.env.step(np.r_[self.env.sim.data.qpos[self.qpos_indices], -1.0])
            self.env.timestep = 0
            self.env.done = False
            self.env.sim.forward()
            raw = self.env._get_observations(force_update=True)
            self.root_body = self.robot.robot_model.root_body
            self.tool_site = self.robot.gripper.important_sites["grip_site"]
            self.context = {
                "task_suite": "robosuite", "task_id": options["task"],
                "description": TASK_INSTRUCTIONS[options["task"]],
                "max_steps": self.max_steps, "control_timestep": 1 / options["control_frequency"],
                "camera_ids": cameras, "joint_ids": self.joints,
                "joint_ids_by_robot": {"robot": self.joints},
                "actions": {"robot": {
                    "ids": self.joints + ["gripper"], "low": [-1.0] * (len(ids) + 1),
                    "high": [1.0] * (len(ids) + 1), "dtype": "float32",
                    "joint_target_ranges": dict(zip(self.joints, self.limits.tolist())),
                }},
                "benchmark": {"name": "robosuite", "version": robosuite.__version__, "seed": seed,
                              "robot": options["robot"], "gripper": "PandaGripper",
                              "native_controller": "JOINT_POSITION"},
            }
            self.description = self._description() if options.get("export_robot", True) else None
            self.obstacles = (mujoco_static_obstacles(self.model, self.env.sim.data, self.root_body, self.directory)
                              if options.get("export_scene", True) and self.description is not None else None)
            self.resolved_config = {"options": options, "gripper": "PandaGripper",
                                    "model_xml": self.model.get_xml(),
                                    "initial_state": self.env.sim.get_state().flatten().tolist()}
            self.initial = self.observation(raw)
            self.initial_info = {"success": bool(self.env._check_success())}
        except BaseException:
            self.close()
            raise

    def step(self, action):
        if self.steps >= self.max_steps:
            raise ValueError("Episode step budget exhausted")
        if set(action) != {"robot"}:
            raise ValueError("Expected exactly one robot action")
        values = np.asarray(action["robot"], dtype=float)
        if values.shape != (len(self.joints) + 1,) or not np.isfinite(values).all() or np.any(np.abs(values) > 1):
            raise ValueError("Invalid normalized absolute-joint action")
        physical = self.limits[:, 0] + (values[:-1] + 1) * 0.5 * (self.limits[:, 1] - self.limits[:, 0])
        raw, reward, done, _ = self.env.step(np.r_[physical, values[-1]])
        # MuJoCo's last integration updates qpos after site/camera transforms.
        # Refresh kinematics and images together so robot poses, RGB-D, and
        # joint positions all describe the same final simulation state.
        self.env.sim.forward()
        raw = self.env._get_observations(force_update=True)
        self.steps += 1
        success = bool(self.env._check_success())
        truncated = self.steps >= self.max_steps and not success
        return {"observation": self.observation(raw), "reward": float(reward),
                "terminated": success or (bool(done) and not truncated), "truncated": truncated,
                "info": {"success": success}}
