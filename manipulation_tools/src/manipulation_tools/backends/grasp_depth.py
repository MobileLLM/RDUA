"""Bounded depth calibration of learned poses against measured target geometry."""
import numpy as np
import trimesh
from scipy.spatial import QhullError

MIN_DEPTH_CORRECTION_M = .003
TARGET_CLEARANCE_M = .010


class GraspDepthCalibrator:
    """Keep the learned orientation and jaw center; adjust only approach depth.

    A convex hull of the observed target conservatively screens target/open-jaw
    collisions. This is not an environment collision or force-closure check.
    """

    def __init__(self, gripper, collision_parts=None):
        self.extent = np.asarray(gripper.sweep_volume[:3], dtype=float)
        self.center = np.asarray(gripper.sweep_volume[3:], dtype=float)
        self.manager = trimesh.collision.CollisionManager()
        parts = [gripper.collision_mesh] if collision_parts is None else collision_parts
        for i, part in enumerate(parts):
            self.manager.add_object(str(i), part)

    @classmethod
    def gloria(cls, gripper, bundle):
        """Use separate link hulls, matching the simulator's mesh collisions."""
        import json
        from manipulation_tools.preprocessing.gloria import state_meshes

        manifest = json.loads((bundle / "manifest.json").read_text())
        links = state_meshes(bundle, manifest, manifest["grip"]["open"])
        return cls(gripper, [mesh.convex_hull for mesh in links.values()])

    def refine(self, points, grasps):
        points = np.asarray(points, dtype=float)
        if np.linalg.matrix_rank(points - points.mean(axis=0)) < 3:
            return [(g.copy(), 0., "insufficient_target_geometry") for g in grasps]
        try:
            hull = trimesh.convex.convex_hull(points)
        except (QhullError, ValueError):
            return [(g.copy(), 0., "insufficient_target_geometry") for g in grasps]
        results = []
        for grasp in grasps:
            local = (points - grasp[:3, 3]) @ grasp[:3, :3]
            # Use the measured surfaces inside the jaw aperture and pad width,
            # rather than the object's global centroid (wrong for long handles).
            mask = ((np.abs(local[:, 0] - self.center[0]) < self.extent[0] / 2)
                    & (np.abs(local[:, 1] - self.center[1]) < self.extent[1] / 2))
            observed = local[mask]
            if len(observed) < 16 or not (observed[:, 0].min() < self.center[0] < observed[:, 0].max()):
                results.append((grasp.copy(), 0., "insufficient_pad_support"))
                continue
            # One pad length bounds correction. Never move backward or apply a
            # universal offset to already centered predictions.
            desired = float(np.clip(np.median(observed[:, 2]) - self.center[2], 0., self.extent[2]))
            selected = 0.
            status = "already_centered"
            if desired > MIN_DEPTH_CORRECTION_M:
                status = "target_collision_limited"
                # Sample insertion at at most 1 mm intervals. Robot trajectory
                # checks still own approach and environment clearance.
                for offset in np.linspace(0., desired, int(np.ceil(desired / .001)) + 1):
                    candidate = grasp.copy()
                    candidate[:3, 3] += candidate[:3, 2] * offset
                    inverse = np.linalg.inv(candidate)
                    # Leave tracking/settling room; a merely collision-free
                    # endpoint can still strike the palm when gravity loads it.
                    if (self.manager.in_collision_single(hull, transform=inverse)
                            or self.manager.min_distance_single(hull, transform=inverse) < TARGET_CLEARANCE_M):
                        break
                    selected = float(offset)
                if selected > MIN_DEPTH_CORRECTION_M:
                    status = "pad_depth_centered" if np.isclose(selected, desired) else "target_collision_limited"
                else:
                    selected = 0.
            corrected = grasp.copy()
            corrected[:3, 3] += corrected[:3, 2] * selected
            results.append((corrected, selected, status))
        return results


def score_poses(sampler, points, grasps):
    """Re-evaluate corrected poses with the existing learned discriminator."""
    import torch
    from graspgenx.dataset.dataset import collate

    device = next(sampler.model.parameters()).device
    points = torch.as_tensor(np.asarray(points), dtype=torch.float32, device=device)
    center = points.mean(dim=0)
    points = points - center
    poses = torch.as_tensor(np.asarray(grasps), dtype=torch.float32, device=device).clone()
    poses[:, :3, 3] -= center
    inputs = sampler.load_gripper_input({
        "task": "pick", "points": points,
        "inputs": torch.cat((points, torch.zeros_like(points)), dim=-1),
    })
    inputs.update(grasps=poses, grasp_key="grasps")
    batch = collate([inputs])
    batch["grasp_key"] = "grasps"
    with torch.inference_mode():
        output, _, _ = sampler.model.grasp_discriminator.infer(batch)
    return output["grasp_confidence"][0, :, 0].detach().cpu().numpy()
