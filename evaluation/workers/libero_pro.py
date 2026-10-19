"""LIBERO-Pro simulation worker; run only with its isolated Python environment."""

from dataclasses import asdict
import json
import os
from pathlib import Path
import random
import sys

import numpy as np

from controller.tools.manipulation.preparation import (
    MujocoRobot, describe_mujoco_robot, mujoco_static_obstacles, mujoco_tool_from_gripper, pose,
)
from controller.tools.geometry import compose, inverse, rotation


def panda_tool_from_grasp(model, gripper, tool_site):
    """Align the learned Panda's contact center with the simulator's pads.

    Robosuite's collision pads are shorter than the canonical GraspGenX
    fingers. Matching hand roots alone leaves the physical grasp 10mm shallow.
    Use authored geometry at zero finger displacement so calibration is
    independent of the live joint state and robot preparation stays cacheable.
    """
    root = model.body_name2id(gripper.root_body)
    centers = []
    for side in ("left_fingerpad", "right_fingerpad"):
        for name in gripper.important_geoms[side]:
            geom = model.geom_name2id(name)
            center = np.asarray(model.geom_pos[geom], dtype=float).copy()
            body = int(model.geom_bodyid[geom])
            while body != root:
                if body == 0:
                    raise ValueError("Panda finger pad is outside the gripper root")
                center = rotation(model.body_quat[body]) @ center + model.body_pos[body]
                body = int(model.body_parentid[body])
            centers.append(center)
    root_from_grasp = {
        "position": (np.mean(centers, axis=0) - [0, 0, 0.1034]).tolist(),
        "quaternion_wxyz": [1, 0, 0, 0],
    }
    return compose(mujoco_tool_from_gripper(model, gripper.root_body, tool_site), root_from_grasp)


def gripper_collision_boxes(model, gripper, tool_site, tool_from_grasp):
    """Known robot geometry at its registered open aperture, not scene geometry."""
    from scipy.spatial import ConvexHull

    root = model.body_name2id(gripper.root_body)
    root_from_grasp = compose(inverse(mujoco_tool_from_gripper(model, gripper.root_body, tool_site)),
                              tool_from_grasp)
    boxes = []
    for geom in range(model.ngeom):
        if not (model.geom_contype[geom] or model.geom_conaffinity[geom]):
            continue
        body = int(model.geom_bodyid[geom])
        chain = []
        while body not in (0, root):
            chain.append(body)
            body = int(model.body_parentid[body])
        if body != root:
            continue
        kind = int(model.geom_type[geom])
        if kind == 6:
            lower, upper = -model.geom_size[geom], model.geom_size[geom]
        elif kind == 7:
            mesh = int(model.geom_dataid[geom])
            start, count = int(model.mesh_vertadr[mesh]), int(model.mesh_vertnum[mesh])
            vertices = model.mesh_vert[start:start + count]
            lower, upper = vertices.min(axis=0), vertices.max(axis=0)
        else:
            continue
        corners = np.array([[x, y, z] for x in (lower[0], upper[0])
                            for y in (lower[1], upper[1]) for z in (lower[2], upper[2])])
        if kind == 7:
            corners = np.asarray(vertices, dtype=float).copy()
        corners = corners @ rotation(model.geom_quat[geom]).T + model.geom_pos[geom]
        for body in chain:
            for joint in range(int(model.body_jntadr[body]), int(model.body_jntadr[body] + model.body_jntnum[body])):
                if int(model.jnt_type[joint]) != 2:
                    raise ValueError("Gripper envelope requires fixed or sliding finger joints")
                limits = model.jnt_range[joint]
                corners += model.jnt_axis[joint] * limits[np.argmax(np.abs(limits))]
            corners = corners @ rotation(model.body_quat[body]).T + model.body_pos[body]
        corners = (corners - root_from_grasp["position"]) @ rotation(root_from_grasp["quaternion_wxyz"])
        box = {"min": corners.min(axis=0).tolist(), "max": corners.max(axis=0).tolist()}
        # A rotated mesh bounding box includes empty corners. Keep its actual
        # convex collision hull for the narrow phase instead of rejecting them.
        box["planes"] = np.unique(np.round(ConvexHull(corners).equations, 8), axis=0).tolist()
        boxes.append(box)
    return boxes


class LiberoEnvironment:
    def __init__(self, options, asset_directory):
        self.env = None
        defaults = {"task_suite": "libero_spatial", "task": "0", "seed": 0, "steps": 300,
                    "settle_steps": 10, "control_frequency": 20, "image_size": 256,
                    "init_state_index": 0, "cameras": ["agentview", "robot0_eye_in_hand"]}
        options = dict(defaults, **options)
        for key in ("steps", "control_frequency", "image_size", "seed", "settle_steps", "init_state_index"):
            minimum = 1 if key in ("steps", "control_frequency", "image_size") else 0
            if type(options[key]) is not int or options[key] < minimum:
                raise ValueError(key + " must be an integer >= " + str(minimum))
        if bool(options.get("bddl_file")) != bool(options.get("init_state_file")):
            raise ValueError("Provide bddl_file and init_state_file together")
        if not options["cameras"]:
            raise ValueError("At least one camera is required")
        self.options = options
        self.directory = Path(asset_directory)
        repository = Path(__file__).resolve().parents[2] / "benchmark/libero-pro"
        if not (repository / "libero/libero").is_dir():
            raise FileNotFoundError("Initialize LIBERO-Pro with: git submodule update --init benchmark/libero-pro")
        sys.path.insert(0, str(repository))
        # Avoid LIBERO's interactive, global ~/.libero initialization. This
        # config belongs only to this worker and disappears when it exits.
        config = self.directory / "libero_config"
        config.mkdir()
        root = repository / "libero/libero"
        data = Path(options.get("data_root") or root)
        paths = {"benchmark_root": str(root), "bddl_files": str(data / "bddl_files"),
                 "init_states": str(data / "init_files"), "assets": str(root / "assets"),
                 "datasets": str(root.parent / "datasets")}
        (config / "config.yaml").write_text(json.dumps(paths))
        os.environ["LIBERO_CONFIG_PATH"] = str(config)
        os.environ.setdefault("MUJOCO_GL", "egl")
        from libero.libero import benchmark
        from libero.libero.envs import OffScreenRenderEnv
        import robosuite.macros as macros

        # Camera utility extrinsics use the optical (+Z forward, +Y down)
        # convention; request the matching vertically flipped RGB/depth.
        macros.IMAGE_CONVENTION = "opencv"
        suite_name = options["task_suite"]
        suites = benchmark.get_benchmark_dict()
        if suite_name not in suites:
            raise ValueError("Unknown suite {}; choose from {}".format(suite_name, sorted(suites)))
        suite = suites[suite_name]()
        task_id = options["task"]
        names = suite.get_task_names()
        if str(task_id).isdigit():
            index = int(task_id)
            if not 0 <= index < len(names):
                raise ValueError("Task index out of range")
        else:
            index = names.index(task_id)
        task = suite.get_task(index)
        bddl = Path(options.get("bddl_file") or suite.get_task_bddl_file_path(index))
        initial_file = Path(options.get("init_state_file") or (
            data / "init_files" / task.problem_folder / task.init_states_file))
        for path in (bddl, initial_file):
            if not path.is_file():
                raise FileNotFoundError("Missing LIBERO-Pro asset: {}. See benchmark/README.md.".format(path))
        import torch
        states = torch.load(str(initial_file), map_location="cpu")
        initial_index = options["init_state_index"]
        if not 0 <= initial_index < len(states):
            raise ValueError("--init-state-index is outside the task's initial-state bank")
        seed = options["seed"]
        random.seed(seed)
        np.random.seed(seed)
        self.cameras = options["cameras"]
        self.steps = 0
        self.max_steps = options["steps"]
        self.env = OffScreenRenderEnv(
            bddl_file_name=str(bddl), controller="JOINT_POSITION",
            camera_names=self.cameras, camera_heights=options["image_size"],
            camera_widths=options["image_size"], camera_depths=True,
            control_freq=options["control_frequency"], horizon=self.max_steps + options["settle_steps"],
        )
        try:
            self.env.seed(seed)
            self.env.reset()
            self.env.set_init_state(states[initial_index])
            if len(self.env.robots) != 1:
                raise ValueError("LIBERO adapter currently supports one single-arm robot")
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
            # Settle physics before evaluating, holding current arm positions.
            for _ in range(options["settle_steps"]):
                self.env.step(np.r_[self.env.sim.data.qpos[self.qpos_indices], -1.0])
            self.env.env.timestep = 0
            self.env.env.done = False
            self.env._update_observables(force=True)
            raw = self.env.env._get_observations()
            self.root_body = self.robot.robot_model.root_body
            self.tool_site = self.robot.gripper.important_sites["grip_site"]
            self.context = {
                "task_suite": suite_name, "task_id": task.name,
                "description": self.env.language_instruction,
                "max_steps": self.max_steps, "control_timestep": 1 / options["control_frequency"],
                "camera_ids": self.cameras, "joint_ids": self.joints,
                "joint_ids_by_robot": {"robot": self.joints},
                "actions": {"robot": {
                    "ids": self.joints + ["gripper"], "low": [-1.0] * (len(ids) + 1),
                    "high": [1.0] * (len(ids) + 1), "dtype": "float32",
                    "joint_target_ranges": dict(zip(self.joints, self.limits.tolist())),
                }},
                "benchmark": {"name": "libero-pro", "native_controller": "JOINT_POSITION",
                              "seed": seed, "init_state_index": initial_index},
            }
            self.description = self._description() if options.get("export_robot", True) else None
            self.obstacles = (mujoco_static_obstacles(self.model, self.env.sim.data, self.root_body, self.directory)
                              if options.get("export_scene", True) and self.description is not None else None)
            self.resolved_config = {
                "options": options, "bddl": bddl.read_text(),
                "initial_state": states[initial_index].tolist(),
                "model_xml": self.model.get_xml(),
            }
            self.initial = self.observation(raw)
            self.initial_info = {"success": bool(self.env.check_success())}
        except BaseException:
            self.close()
            raise

    def _configure_control(self):
        controller = self.robot.controller
        if controller.name != "JOINT_POSITION" or len(self.robot.gripper.joints) != 2:
            raise ValueError("Expected a single arm joint-position controller and parallel gripper")
        # Robosuite 1.4 has no control_delta switch for this controller.
        # Its public set_qpos argument bypasses delta integration explicitly.
        original_set_goal = controller.set_goal

        def absolute_goal(action):
            original_set_goal(np.zeros_like(action), set_qpos=np.asarray(action))

        controller.set_goal = absolute_goal
        controller.position_limits = self.limits.T.copy()

    def _description(self):
        # Match both the canonical axes and pad contact location, accounting
        # for the nested tool site and Robosuite's shorter collision pads.
        if type(self.robot.gripper).__name__ != "PandaGripper":
            raise ValueError("Supply a gripper adapter for this benchmark embodiment")
        tool_from_grasp = panda_tool_from_grasp(self.model, self.robot.gripper, self.tool_site)
        # Cache the open hand collision envelope, independent of episode state.
        locked = {}
        for name in self.robot.gripper.joints:
            limits = self.model.jnt_range[self.model.joint_name2id(name)]
            locked[name] = float(limits[np.argmax(np.abs(limits))])
        robot = MujocoRobot(
            model=self.model, root_body=self.root_body, tool_site=self.tool_site,
            active_joints=self.joints,
            default_joints=dict(zip(self.joints, map(float, self.robot.init_qpos))),
            locked_joints=locked,
            metadata={"gripper_id": "franka_panda", "joint_map": {name: name for name in self.joints},
                      "tool_from_grasp": tool_from_grasp,
                      "grasp_contact_center": [0, 0, 0.1034], "grasp_max_width": 0.08,
                      "grasp_collision_boxes": gripper_collision_boxes(
                          self.model, self.robot.gripper, self.tool_site, tool_from_grasp)},
            world_from_base=self._body_pose(self.root_body),
            # Match robosuite's renderer: group 0 collision proxies are hidden.
            visual_groups={1, 2, 3, 4, 5},
        )
        return asdict(describe_mujoco_robot(robot, self.directory))

    def _body_pose(self, name):
        data = self.env.sim.data
        return pose(data.get_body_xpos(name), data.get_body_xmat(name))

    def observation(self, raw):
        from robosuite.utils.camera_utils import get_camera_intrinsic_matrix, get_camera_extrinsic_matrix, get_real_depth_map
        sim = self.env.sim
        data = sim.data
        site = self.model.site_name2id(self.tool_site)
        obs = {
            "joint_position": data.qpos[self.qpos_indices].copy(),
            "joint_velocity": data.qvel[self.qvel_indices].copy(),
            "viewer_joints": {name: float(data.qpos[index])
                              for name, index in self.gripper_qpos_indices.items()},
            "camera_rgb": {}, "camera_depth": {}, "camera_calibration": {},
            "manipulation_obs": {"world_from_base": self._body_pose(self.root_body),
                                 "world_tool_pose": pose(data.site_xpos[site], data.site_xmat[site]),
                                 "gripper_state": {"gripper": {
                                     "joint_positions": {name: float(data.qpos[index])
                                                         for name, index in self.gripper_qpos_indices.items()},
                                     "joint_velocities": {name: float(data.qvel[index])
                                                          for name, index in self.gripper_qvel_indices.items()},
                                     "joint_ranges": self.gripper_joint_ranges,
                                     "units": "metres; velocities in metres/second",
                                 }}},
        }
        for name in self.cameras:
            rgb = raw[name + "_image"]
            height, width = rgb.shape[:2]
            extrinsic = get_camera_extrinsic_matrix(sim, name)
            obs["camera_rgb"][name] = rgb.copy()
            obs["camera_depth"][name] = get_real_depth_map(sim, raw[name + "_depth"]).squeeze(-1).astype(np.float32)
            obs["camera_calibration"][name] = {
                "resolution": [width, height],
                "intrinsics": get_camera_intrinsic_matrix(sim, name, height, width).tolist(),
                "world_from_camera": pose(extrinsic[:3, 3], extrinsic[:3, :3]),
                "near_m": float(self.model.vis.map.znear * self.model.stat.extent),
                "far_m": float(self.model.vis.map.zfar * self.model.stat.extent),
            }
        return obs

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
        self.steps += 1
        success = bool(self.env.check_success())
        truncated = self.steps >= self.max_steps and not success
        return {"observation": self.observation(raw), "reward": float(reward),
                "terminated": success or (bool(done) and not truncated), "truncated": truncated,
                "info": {"success": success}}

    def close(self):
        if self.env is not None:
            self.env.close()
            self.env = None
