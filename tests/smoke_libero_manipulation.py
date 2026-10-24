"""Opt-in real LIBERO + GPU tools smoke; no model or service doubles.

Run with uv run python -m tests.smoke_libero_manipulation. The companion
standard evaluation runner tests live planner/actor decisions. This diagnostic
checks each GPU tool explicitly and verifies executed motion using proprioception.
"""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image

from controller.tools.manipulation import ExecutionConfig, RobotDescription, prepare_robot, setup_manipulation
from controller.tools.geometry import rotation
from evaluation.bridge.remote_env import RemoteEnvironment


ROOT = Path(__file__).resolve().parents[1]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--libero-python", type=Path, default=ROOT / "benchmark/.venv-libero-pro/bin/python")
    parser.add_argument("--url", default="http://127.0.0.1:18765")
    parser.add_argument("--output", type=Path, default=ROOT / "runs/libero_manipulation_smoke")
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    options = {"task_suite": "libero_spatial",
               "task": "0", "seed": 0, "steps": 500, "settle_steps": 10, "control_frequency": 20,
               "image_size": 256, "init_state_index": 0, "cameras": ["agentview", "robot0_eye_in_hand"]}
    transcript = []
    started = time.monotonic()
    with RemoteEnvironment(python=args.libero_python.absolute(), options=options) as env:
        prepared = prepare_robot(robot=RobotDescription(**env.robot_description))
        registry = setup_manipulation(
            prepared=prepared, server_url=args.url, scene=env.obstacles,
            execution=ExecutionConfig(chunks=128, max_settle_steps=120,
                                      tool_position_tolerance=0.005, tool_rotation_tolerance=0.05),
        )
        obs = env.initial_observation
        step = 0

        def call(name, arguments):
            nonlocal obs, step
            begin = time.monotonic()
            execution = registry.start(name, arguments, env.context)
            for _ in range(500):
                tick = execution.advance(obs)
                if tick.result is not None:
                    result = tick.result
                    record = {"tool": name, "arguments": arguments, "status": result.status,
                              "error": result.error, "output": result.output,
                              "seconds": time.monotonic() - begin, "simulation_step": step}
                    transcript.append(record)
                    (args.output / "tools.json").write_text(json.dumps(transcript, indent=4) + "\n")
                    for index, image in enumerate(result.images):
                        Image.fromarray(image.pixels).save(args.output / f"{len(transcript):02d}-{name}-{index}.png")
                    print(json.dumps({key: record[key] for key in ("tool", "status", "error", "seconds", "simulation_step")}), flush=True)
                    if result.status != "success":
                        raise RuntimeError(f"{name} failed: {result.error}")
                    return result.output
                action = tick.action
                if tick.joint_targets is not None:
                    measured = dict(zip(env.context["joint_ids"], obs["joint_position"]))
                    measured.update(tick.joint_targets)
                    action = {}
                    for robot, spec in env.context["actions"].items():
                        values = []
                        for joint in spec["ids"]:
                            if joint in spec["joint_target_ranges"]:
                                low, high = spec["joint_target_ranges"][joint]
                                values.append(2 * (np.clip(measured[joint], low, high) - low) / (high - low) - 1)
                            else:
                                values.append(-1)
                        action[robot] = np.asarray(values, dtype=spec["dtype"])
                obs, _, terminated, truncated, _ = env.step(action)
                step += 1
                if terminated or truncated:
                    raise RuntimeError("Benchmark ended before tool verification completed")
            raise RuntimeError("Tool execution exceeded diagnostic budget")

        detected = call("perceive", {"cameras": ["agentview"], "texts": ["bowl"], "max_objects": 8})
        objects = [item for item in detected["results"][0]["objects"] if item.get("points_ref")]
        if not objects:
            raise RuntimeError("No depth-backed bowl detection")
        grasps = call("grasp", {"points_ref": objects[0]["points_ref"],
                                "scene_points_ref": objects[0]["scene_points_ref"], "num_grasps": 32, "top_k": 8})
        if not grasps["grasps"]:
            raise RuntimeError("Learned grasp sampler returned no candidates")
        initial = deepcopy(obs["manipulation_obs"]["world_tool_pose"])
        target = deepcopy(initial)
        target["position"][2] += 0.02
        motion = call("move_to", {"final_pose": target, "cartesian": True})
        measured = obs["manipulation_obs"]["world_tool_pose"]
        position_error = float(np.linalg.norm(np.asarray(measured["position"]) - target["position"]))
        delta_rotation = rotation(measured["quaternion_wxyz"]).T @ rotation(target["quaternion_wxyz"])
        rotation_error = float(np.arccos(np.clip((np.trace(delta_rotation) - 1) / 2, -1, 1)))
        if position_error > 0.005 or rotation_error > 0.05 or not motion.get("executed"):
            raise RuntimeError("Executed trajectory did not reach the measured tool target")
        for camera, pixels in obs["camera_rgb"].items():
            Image.fromarray(pixels).save(args.output / (camera + "-final.png"))
        report = {"passed": True, "seconds": time.monotonic() - started, "steps": step,
                  "position_error_m": position_error, "rotation_error_rad": rotation_error,
                  "learned_grasps": len(grasps["grasps"]), "initial_tool_pose": initial,
                  "target_tool_pose": target, "measured_tool_pose": measured,
                  "robot_cache": str(prepared.directory), "tools": [item["tool"] for item in transcript]}
        (args.output / "report.json").write_text(json.dumps(report, indent=4) + "\n")
        print(json.dumps(report, indent=4), flush=True)
        return report


if __name__ == "__main__":
    main()
