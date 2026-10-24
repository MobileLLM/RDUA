"""Task-independent simulation lifecycle for VLM episodes."""

from contextlib import contextmanager
import math
import signal
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from controller.viewer.events import publish
from controller.tools.manipulation.grippers import gripper_tool_link


class _WallTimeLimit(BaseException):
    """Bypass model/tool exception handlers when the episode budget expires."""


@contextmanager
def _episode_deadline(seconds):
    if seconds is None:
        yield
        return
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("Wall time limit must be finite and positive")
    if threading.current_thread() is not threading.main_thread() or not hasattr(signal, "setitimer"):
        raise ValueError("Wall time limits require a POSIX main thread")

    def expire(signum, frame):
        raise _WallTimeLimit()

    previous_handler = signal.signal(signal.SIGALRM, expire)
    started = time.monotonic()
    previous_timer = signal.setitimer(signal.ITIMER_REAL, seconds)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_handler)
        if previous_timer[0]:
            remaining = max(1e-6, previous_timer[0] - (time.monotonic() - started))
            signal.setitimer(signal.ITIMER_REAL, remaining, previous_timer[1])


def run_episode(env, controller, obs, info, *, observer=None, observation_adapter=None, wall_time_limit=None):
    """Respect controller completion and Gymnasium outcomes independently."""
    started = time.monotonic()
    execution_seconds = 0.0
    executed_steps = 0
    timestep = controller.context.get("control_timestep")

    def timing():
        simulated = executed_steps * timestep if timestep is not None else None
        return {
            "session_wall_seconds": time.monotonic() - started,
            "execution_wall_seconds": execution_seconds,
            "simulated_seconds": simulated,
            "control_timestep": timestep,
            "executed_steps": executed_steps,
            "max_steps": controller.max_steps,
            "mean_step_wall_seconds": execution_seconds / executed_steps if executed_steps else None,
            "wall_seconds_per_simulated_second": execution_seconds / simulated if simulated else None,
            "realtime_factor": simulated / execution_seconds if simulated is not None and execution_seconds else None,
        }

    publish(observer, "episode_start", timing=timing())
    total_reward = 0.0
    reason = "step_limit"
    terminated = truncated = False
    try:
        with _episode_deadline(wall_time_limit):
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
                step_started = time.monotonic()
                obs, reward, terminated, truncated, info = env.step(action)
                execution_seconds += time.monotonic() - step_started
                executed_steps += 1
                if observation_adapter:
                    obs = observation_adapter(env, obs)
                controller.on_step(obs)
                total_reward += float(reward)
                publish(observer, "environment", steps=controller.state.steps,
                        reward=float(reward), total_reward=total_reward, timing=timing(),
                        success=bool(info.get("success", False)),
                        terminated=bool(terminated), truncated=bool(truncated))
                if info.get("success") or info.get("failure") or terminated or truncated:
                    reason = (
                        "success" if info.get("success") else "task_failure" if info.get("failure") else
                        "time_limit" if truncated else "terminated"
                    )
                    break
    except _WallTimeLimit:
        reason = "wall_time_limit"
        truncated = True
        info = dict(info, success=False)
    except BaseException as exc:
        reason = "interrupted" if isinstance(exc, KeyboardInterrupt) else "error"
        publish(observer, "runner_error", error=str(exc), error_type=type(exc).__name__)
        raise
    finally:
        controller.on_episode_end(reason, obs)
        final_timing = timing()
        publish(observer, "environment", reason=reason, steps=controller.state.steps,
                total_reward=total_reward, timing=final_timing, failure=bool(info.get("failure", False)), success=bool(info.get("success", False)),
                terminated=bool(terminated), truncated=bool(truncated))
    return {"reason": reason, "steps": controller.state.steps, "return": total_reward,
            "success": bool(info.get("success", False)), "controller_status": controller.state.status,
            "timing": final_timing}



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
    result["manipulation_obs"] = robot_proprioception(env, update_base=update_base)
    return result



def camera_observation(env, obs, *, camera_ids, calibrated=False, update_base=False, tool_link=None):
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
        result["manipulation_obs"] = robot_proprioception(env, update_base=update_base, tool_link=tool_link)
    return result


def robot_proprioception(env, *, update_base=True, tool_link=None):
    """Read physical tool links and all gripper joints without task/object state."""
    result = {}
    if not env.robot.gripper_controls and tool_link is None:
        frame = env.robot.frames.get("tool")
        tool_link = frame.parent_link_id if frame is not None else None
    if update_base:
        base = env.runtime.robot_link_pose(env.robot.root_link)
        result["world_from_base"] = {
            "position": list(base.position), "quaternion_wxyz": list(base.quaternion),
        }
    joints = {joint.id: joint for joint in env.robot.joints}
    states, tools = {}, {}
    for name, control in env.robot.gripper_controls.items():
        measured = {joint: env.runtime.get_joint_state(joint) for joint in control.open_targets}
        states[name] = {
            "joint_positions": {joint: float(state.position) for joint, state in measured.items()},
            "joint_velocities": {joint: float(state.velocity) for joint, state in measured.items()},
            "joint_ranges": {joint: list(joints[joint].control.position_limits)
                             for joint in measured if joints[joint].control.position_limits is not None},
            "joint_types": {joint: joints[joint].type for joint in measured},
            "open_targets": dict(control.open_targets), "closed_targets": dict(control.closed_targets),
        }
        link = tool_link if len(env.robot.gripper_controls) == 1 and tool_link else gripper_tool_link(env.robot, name)
        tool = env.runtime.robot_link_pose(link)
        tools[name] = {"position": list(tool.position), "quaternion_wxyz": list(tool.quaternion)}
    result.update(gripper_state=states, world_tool_poses=tools)
    if len(tools) == 1:
        result["world_tool_pose"] = next(iter(tools.values()))
    elif tool_link:
        tool = env.runtime.robot_link_pose(tool_link)
        result["world_tool_pose"] = {"position": list(tool.position), "quaternion_wxyz": list(tool.quaternion)}
    return result
