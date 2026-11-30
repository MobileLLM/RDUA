"""Run a prepared controller against an existing simulation for one episode."""

from __future__ import annotations

from collections.abc import Callable, Mapping
import math
from typing import Any

import numpy as np

from byorobotsim.controller import BaseController


MAX_EPISODE_TIME_SEC = 60.0


def run_episode(
    env: Any,
    controller: BaseController,
    *,
    seed: int = 0,
    reset_options: Mapping[str, Any] | None = None,
    max_steps: int | None = None,
    max_episode_time_sec: float = MAX_EPISODE_TIME_SEC,
    on_step: Callable[[Any, Mapping[str, Any], Mapping[str, Any]], None] | None = None,
) -> dict[str, Any]:
    """Run control(obs), then env.step(action), within a simulated time limit.

    The caller owns env and supplies a fresh controller instance for each episode.
    Environment construction and controller preparation happen outside this loop.
    Evaluator info and callbacks remain outside the policy.
    Policy errors are included in the result so batch validation retains failures.
    The evaluation cap defaults to 60 seconds; callers may supply a task-specific cap.
    """
    if not isinstance(controller, BaseController):
        raise TypeError("controller must be a prepared BaseController instance")
    if max_steps is not None and (type(max_steps) is not int or max_steps < 1):
        raise ValueError("max_steps must be a positive integer")
    if not math.isfinite(max_episode_time_sec) or max_episode_time_sec <= 0:
        raise ValueError("max_episode_time_sec must be finite and positive")
    # Only execute complete control intervals that fit within the evaluation cap.
    time_limit_steps = math.floor(max_episode_time_sec / env.control_timestep)
    seconds = env.gym_config.max_episode_time_sec
    if seconds is not None and math.isfinite(seconds):
        time_limit_steps = min(time_limit_steps, math.ceil(seconds / env.control_timestep))
    max_steps = time_limit_steps if max_steps is None else min(max_steps, time_limit_steps)
    obs, info = env.reset(seed=seed, options=reset_options)
    initial_time_sec = float(info.get("time_sec", 0.0))
    reward_sum, steps, peak_effort = 0.0, 0, 0.0
    terminated = truncated = False
    error = None
    reason = "reset_success" if info.get("success", False) else "max_steps"
    if on_step is not None:
        on_step(env, obs, info)
    if not info.get("success", False) and not info.get("failure", False):
        for _ in range(max_steps):
            try:
                action = controller.control(obs)
                if not env.action_space.contains(action):
                    raise ValueError("Controller returned an action outside env.action_space")
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
                reason = "controller_error"
                break
            obs, reward, terminated, truncated, info = env.step(action)
            steps += 1
            reward_sum += float(reward)
            peak_effort = max(peak_effort, float(np.max(np.abs(obs["joint_effort"]), initial=0.0)))
            if on_step is not None:
                on_step(env, obs, info)
            if info.get("success", False) or info.get("failure", False) or terminated or truncated:
                reason = (
                    "success"
                    if info.get("success", False)
                    else "failure"
                    if info.get("failure", False)
                    else "terminated"
                    if terminated
                    else "truncated"
                )
                break
    elif info.get("failure", False):
        reason = "failure"
    if reason == "max_steps" and steps == time_limit_steps:
        truncated = True
        reason = "truncated"
    # A task can stop physics within its final control interval after a failure.
    elapsed_seconds = (float(info["time_sec"]) - initial_time_sec
                       if "time_sec" in info else steps * env.control_timestep)
    result = {
        "task": getattr(env, "TASK_ID", None),
        "controller": type(controller).__name__,
        "seed": seed,
        "success": bool(info.get("success", False)),
        "failure": bool(info.get("failure", False)),
        "reward": reward_sum,
        "steps": steps,
        "simulated_seconds": elapsed_seconds,
        "terminated": bool(terminated),
        "truncated": bool(truncated),
        "stop_reason": reason,
        "peak_joint_effort": peak_effort,
        "final_info": dict(info),
    }
    if error is not None:
        result["error"] = error
    return result
