"""Task-independent simulation lifecycle for VLM episodes."""

import numpy as np
from scipy.spatial.transform import Rotation

from controller.viewer.events import publish
from controller.tools.manipulation.grippers import gripper_tool_link


def run_episode(env, controller, obs, info, *, observer=None, observation_adapter=None):
    """Respect controller completion and Gymnasium outcomes independently."""
    total_reward = 0.0
    reason = "step_limit"
    terminated = truncated = False
    try:
        if observation_adapter:
            obs = observation_adapter(env, obs)
        for _ in range(controller.max_steps):
            if info.get("success") or info.get("failure"):
                reason = "success" if info.get("success") else "task_failure"
                break
            action = controller.control(obs)
            if controller.done:
                reason = "controller_done"
                break
            if not env.action_space.contains(action):
                raise ValueError("Controller action is outside the Gymnasium action space")
            obs, reward, terminated, truncated, info = env.step(action)
            if observation_adapter:
                obs = observation_adapter(env, obs)
            controller.on_step(obs)
            total_reward += float(reward)
            publish(observer, "environment", steps=controller.state.steps,
                    reward=float(reward), total_reward=total_reward,
                    success=bool(info.get("success", False)),
                    terminated=bool(terminated), truncated=bool(truncated))
            if info.get("success") or info.get("failure") or terminated or truncated:
                reason = (
                    "success" if info.get("success") else "task_failure" if info.get("failure") else
                    "time_limit" if truncated else "terminated"
                )
                break
    except BaseException as exc:
        reason = "interrupted" if isinstance(exc, KeyboardInterrupt) else "error"
        publish(observer, "runner_error", error=str(exc), error_type=type(exc).__name__)
        raise
    finally:
        controller.on_episode_end(reason, obs)
        publish(observer, "environment", reason=reason, steps=controller.state.steps,
                total_reward=total_reward, success=bool(info.get("success", False)),
                terminated=bool(terminated), truncated=bool(truncated))
    return {"reason": reason, "steps": controller.state.steps, "return": total_reward,
            "success": bool(info.get("success", False)), "controller_status": controller.state.status}



def pose(position, rotation):
    x, y, z, w = Rotation.from_matrix(rotation).as_quat()
    return {"position": np.asarray(position).tolist(), "quaternion_wxyz": [float(w), float(x), float(y), float(z)]}


def sensor_observation(env, obs, *, update_base=True):
    """Attach calibration from the same cached frames as the RGB/depth images."""
    calibrations = {}
    for camera, frame in env._capture_visual_frames().items():
        height, width = frame.rgb.shape[:2]
        calibrations[camera] = {
            "resolution": [width, height], "intrinsics": frame.intrinsics.tolist(),
            "world_from_camera": pose(frame.camera_to_world[:3, 3], frame.camera_to_world[:3, :3]),
            "near_m": frame.near_m, "far_m": frame.far_m,
        }
    result = {**obs, "camera_calibration": calibrations}
    if update_base:
        base = env.runtime.robot_link_pose(env.robot.root_link)
        result["manipulation_obs"] = {"world_from_base": {
            "position": list(base.position), "quaternion_wxyz": list(base.quaternion),
        }}
    if len(env.robot.gripper_controls) == 1:
        gripper = next(iter(env.robot.gripper_controls))
        tool_link = gripper_tool_link(env.robot, gripper)
        if tool_link:
            # Robot proprioception only: no object poses or task metrics.
            tool = env.runtime.robot_link_pose(tool_link)
            result.setdefault("manipulation_obs", {})["world_tool_pose"] = {
                "position": list(tool.position), "quaternion_wxyz": list(tool.quaternion),
            }
    return result



def camera_observation(env, obs, *, camera_ids, calibrated=False, update_base=False):
    """Capture selected task cameras without changing the task's sensor layout."""
    result = {**obs, "camera_rgb": {}, "camera_depth": {}}
    calibrations = {}
    for camera in camera_ids:
        # camera_frame shares the simulator's cached frame when already rendered.
        result["camera_rgb"][camera] = env.camera_frame(camera)
        frame = env._camera_frames[camera]
        if frame.depth_m is not None:
            result["camera_depth"][camera] = frame.depth_m
        if calibrated:
            height, width = frame.rgb.shape[:2]
            calibrations[camera] = {
                "resolution": [width, height], "intrinsics": frame.intrinsics.tolist(),
                "world_from_camera": pose(frame.camera_to_world[:3, 3], frame.camera_to_world[:3, :3]),
                "near_m": frame.near_m, "far_m": frame.far_m,
            }
    if calibrated:
        result["camera_calibration"] = calibrations
        if update_base:
            base = env.runtime.robot_link_pose(env.robot.root_link)
            result["manipulation_obs"] = {"world_from_base": {
                "position": list(base.position), "quaternion_wxyz": list(base.quaternion),
            }}
        if len(env.robot.gripper_controls) == 1:
            gripper = next(iter(env.robot.gripper_controls))
            tool_link = gripper_tool_link(env.robot, gripper)
            if tool_link:
                tool = env.runtime.robot_link_pose(tool_link)
                result.setdefault("manipulation_obs", {})["world_tool_pose"] = {
                    "position": list(tool.position), "quaternion_wxyz": list(tool.quaternion),
                }
    return result
