"""Load trained GraspGenX weights and verify a cuRobo IK result with FK."""

import argparse
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from manipulation_tools.server.config import load_paths
from fetch_backend_assets import check_local_changes


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not (3, 10) <= sys.version_info[:2] < (3, 13):
        raise RuntimeError("GPU backends require Python 3.10–3.12; use this project's Python 3.12")
    paths = load_paths(args.config)
    project = Path(__file__).resolve().parents[1]
    manifest = json.loads((project / "backends.json").read_text())
    for name, root in (("curobo", paths.curobo), ("graspgenx", paths.graspgenx)):
        revision = subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()
        if revision != manifest[name]["revision"]:
            raise RuntimeError(f"Unexpected {name} revision: {revision}")
    for backend_name, root in (("curobo", paths.curobo), ("graspgenx", paths.graspgenx)):
        for name, hashes in manifest[backend_name].get("files", {}).items():
            if hashlib.sha256((root / name).read_bytes()).hexdigest() != hashes["after"]:
                raise RuntimeError(f"Expected preserved {backend_name} patch in {name}")
    for entry in manifest["assets"].values():
        root = paths.data_dir / entry["directory"]
        revision = subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()
        if revision != entry["revision"]:
            raise RuntimeError(f"Unexpected asset revision at {root}: {revision}")
        check_local_changes(root)
    checkpoints = paths.data_dir / "checkpoints/graspgenx"
    grippers = paths.data_dir / "grippers/gripper_descriptions"
    for path in (checkpoints / "release/gen/config.yaml", checkpoints / "release/dis/config.yaml",
                 grippers / "gripper_descriptions/__init__.py"):
        if not path.is_file():
            raise FileNotFoundError(f"Run fetch_backend_assets.py first: missing {path}")
    # Set these before import: native imports can otherwise clone into the submodule.
    os.environ["GRASPGENX_CHECKPOINT_DIR"] = str(checkpoints)
    os.environ["GRASPGENX_GRIPPER_CFG_DIR"] = str(grippers)
    os.environ.setdefault("XDG_CACHE_HOME", str(paths.data_dir / ".cache"))

    import torch
    import curobo
    import graspgenx
    from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
    from curobo.kinematics import Kinematics, KinematicsCfg
    from curobo.types import GoalToolPose, Pose
    from graspgenx.grasp_server import GraspGenXSampler, load_grasp_gen_model
    from graspgenx.utils.checkpoint_io import load_model_cfg

    for module, root in ((curobo, paths.curobo), (graspgenx, paths.graspgenx)):
        if not Path(module.__file__).resolve().is_relative_to(root):
            raise RuntimeError(f"Wrong editable source for {module.__name__}: {module.__file__}")
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is required for backend validation")
    started = time.monotonic()
    cfg = load_model_cfg(str(checkpoints / "release/gen"), str(checkpoints / "release/dis"))
    model = load_grasp_gen_model(cfg)
    torch.cuda.synchronize()
    load_seconds = time.monotonic() - started
    sampler = GraspGenXSampler(cfg, gripper_name="franka_panda", model=model)
    torch.manual_seed(42)
    point_cloud = torch.randn(2048, 3, device="cuda", dtype=torch.float32) * 0.03
    grasps, scores = sampler.run_inference(
        point_cloud, sampler, num_grasps=16, topk_num_grasps=16,
        min_grasps=1, max_tries=1, remove_outliers=False,
    )
    if len(grasps) == 0 or not torch.isfinite(grasps).all() or not torch.isfinite(scores).all():
        raise RuntimeError("Grasp inference did not return finite poses and scores")

    ik = InverseKinematics(InverseKinematicsCfg.create(robot="franka.yml", num_seeds=32))
    target_link = ik.tool_frames[0]
    goal = Pose(
        position=torch.tensor([[0.4, 0.0, 0.4]], device="cuda", dtype=torch.float32),
        quaternion=torch.tensor([[1.0, 0.0, 0.0, 0.0]], device="cuda", dtype=torch.float32),
    )
    result = ik.solve_pose(GoalToolPose.from_poses({target_link: goal}, num_goalset=1))
    if not result.success.all().item():
        raise RuntimeError("IK found no solution within the smoke-test solve budget")
    robot = Kinematics(KinematicsCfg.from_robot_yaml_file("franka.yml"))
    # The IK solution includes locked finger joints; FK expects its active joint order.
    joints = result.js_solution.reorder(robot.joint_names)
    actual = robot.compute_kinematics(joints).tool_poses.get_link_pose(target_link)
    position_error = torch.linalg.vector_norm(actual.position - goal.position, dim=-1).max().item()
    dot = (actual.quaternion * goal.quaternion).sum(dim=-1).abs().clamp(max=1.0)
    rotation_error = (2 * torch.acos(dot)).max().item()
    if not (position_error <= 0.005 and rotation_error <= 0.05):
        raise RuntimeError(f"FK verification failed: {position_error} m, {rotation_error} rad")
    report = {
        "status": "passed",
        "backends": manifest,
        "packages": {name: importlib.metadata.version(name) for name in
                     ("torch", "graspgenx", "nvidia-curobo", "cuda-core", "warp-lang")},
        "gpu": torch.cuda.get_device_name(),
        "cuda": torch.version.cuda,
        "graspgenx": {"trained_weights_loaded": True, "load_seconds": load_seconds,
                      "parameters": sum(p.numel() for p in model.parameters()),
                      "gripper": "franka_panda", "generated_grasps": len(grasps),
                      "input": "synthetic point cloud, seed 42", "collision_status": "unchecked"},
        "ik": {"robot": "franka.yml", "position_error_m": position_error,
               "rotation_error_rad": rotation_error, "collision_status": "unchecked"},
        "limitations": ["No grasp quality validation", "No Gloria registration", "No HTTP service"],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=4) + "\n")
    print(json.dumps(report, indent=4))


if __name__ == "__main__":
    main()
