"""Persistent pinned GraspGenX/cuRobo adapters. Imported only by the GPU worker."""
from collections import OrderedDict
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

from .randomness import seed_randomness
from manipulation_tools.server.storage import relative
from manipulation_tools.server.worker import ServiceError


# Leave tracking headroom beneath the simulator's 3mm / 0.03rad settling
# thresholds. Accepting a 5mm IK endpoint can never be corrected by holding
# that endpoint's joint targets, even with perfect joint tracking.
PLANNING_POSITION_TOLERANCE = 0.001
PLANNING_ROTATION_TOLERANCE = 0.01
# Inscribed sphere fits need clearance for mesh corners and tracking error.
# A 5mm margin per link rejected the observed wrist/elbow stall while retaining
# every action target of the independently contact-free cube-stack diagnostic.
SELF_COLLISION_LINK_MARGIN = 0.005
IK_NUM_SEEDS = 32


def matrix(pose):
    import numpy as np
    from scipy.spatial.transform import Rotation
    if hasattr(pose, 'model_dump'):
        pose = pose.model_dump()
    result = np.eye(4)
    w, x, y, z = pose['quaternion_wxyz']
    result[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    result[:3, 3] = pose['position']
    return result


def pose_dict(transform):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(transform[:3, :3]).as_quat()
    return {'position': transform[:3, 3].tolist(), 'quaternion_wxyz': [float(w), float(x), float(y), float(z)]}


def installed_grippers():
    """Fingerprint all configured learned grippers installed in the asset package."""
    from graspgenx.x_grippers import resolve_gripper_asset_dir
    import gripper_descriptions
    from manipulation_tools.contracts import GripperID
    from pydantic import TypeAdapter

    result = []
    for name in sorted(gripper_descriptions.list_grippers()):
        TypeAdapter(GripperID).validate_python(name)
        root = Path(resolve_gripper_asset_dir(name))
        if not (root / 'config.json').is_file():
            continue
        hashes = {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
                  for path in sorted(root.rglob('*')) if path.is_file() and '__pycache__' not in str(path)}
        version = hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest()
        result.append({'gripper_id': name, 'version': version, 'frame_id': 'grasp',
                       'contact_policy': 'forbid_all', 'assets': hashes})
    return result


class NativeBackend:
    def __init__(self, paths, runtime, storage):
        self.paths, self.runtime, self.storage = paths, runtime, storage
        self.samplers, self.solvers, self.planners = OrderedDict(), OrderedDict(), OrderedDict()
        self.ready = False
        self.versions = {'robot_preparation': 'collision-links-v2'}

    def initialize(self):
        started = time.monotonic()
        project = Path(__file__).resolve().parents[3]
        manifest = json.loads((project/'backends.json').read_text())
        for name, root in [('curobo', self.paths.curobo), ('graspgenx', self.paths.graspgenx)]:
            revision = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
            if revision != manifest[name]['revision']:
                raise RuntimeError(f'unexpected {name} revision')
            self.versions[name] = revision
        for backend_name, root in [('curobo', self.paths.curobo), ('graspgenx', self.paths.graspgenx)]:
            for name, hashes in manifest[backend_name].get('files', {}).items():
                if hashlib.sha256((root/name).read_bytes()).hexdigest() != hashes['after']:
                    raise RuntimeError(f'backend patch mismatch: {backend_name}/{name}')
        for name, entry in manifest['assets'].items():
            root = self.paths.data_dir/entry['directory']
            revision = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
            if revision != entry['revision']:
                raise RuntimeError(f'asset revision mismatch: {name}')
            self.versions[name] = revision
        checkpoints = self.paths.data_dir/'checkpoints/graspgenx'
        os.environ['GRASPGENX_CHECKPOINT_DIR'] = str(checkpoints)
        os.environ['GRASPGENX_GRIPPER_CFG_DIR'] = str(self.paths.data_dir/'grippers/gripper_descriptions')
        os.environ.setdefault('XDG_CACHE_HOME', str(self.paths.data_dir/'.cache'))
        import torch
        import curobo
        import graspgenx
        for module, root in [(curobo, self.paths.curobo), (graspgenx, self.paths.graspgenx)]:
            if not Path(module.__file__).resolve().is_relative_to(root):
                raise RuntimeError(f'wrong backend source: {module.__name__}')
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA is required')
        torch.cuda.set_device(self.runtime.device)
        if self.runtime.device != 0:
            raise RuntimeError('select one GPU using CUDA_VISIBLE_DEVICES; runtime.device must be zero')
        from graspgenx.grasp_server import load_grasp_gen_model
        from graspgenx.utils.checkpoint_io import load_model_cfg
        self.cfg = load_model_cfg(str(checkpoints/'release/gen'), str(checkpoints/'release/dis'))
        self.model = load_grasp_gen_model(self.cfg)
        self.grippers = installed_grippers()
        torch.cuda.synchronize()
        self.load_seconds = time.monotonic() - started
        self.ready = True

    def prepare(self, record):
        from curobo.robot_builder import RobotBuilder
        import yaml
        spec = record['spec']
        root = Path(spec['asset_root'])
        urdf = relative(root, spec['urdf'])
        builder = RobotBuilder(str(urdf), str(urdf.parent), tool_frames=[spec['tool_link']])
        from curobo.sphere_fit import SphereFitType
        spheres = builder.fit_collision_spheres(use_collision_mesh=True, fit_type=SphereFitType.VOXEL, sphere_density=2.)
        # The pinned builder discovers bulk-fit links from visual geometry.
        # Collision-only pads/mounts still require spheres, independently of
        # whether they are visible in the URDF viewer.
        import xml.etree.ElementTree as ET
        collision_links = {link.get('name') for link in ET.parse(urdf).findall('link')
                           if link.find('collision') is not None}
        for link in sorted(collision_links - spheres.keys()):
            spheres[link] = builder.refit_link_spheres(
                link, use_collision_mesh=True, fit_type=SphereFitType.VOXEL,
                sphere_density=2.)
        # Neighbour exclusions are structural. Never infer exclusions from a colliding pose.
        config = builder.build()
        import xml.etree.ElementTree as ET
        xml = ET.parse(urdf)
        # Collapse welded links before finding neighbours, matching rigid-body adjacency.
        parents = {link.get('name'): link.get('name') for link in xml.findall('link')}
        def group(name):
            while parents[name] != name:
                name = parents[name]
            return name
        for joint in xml.findall('joint'):
            if joint.get('type') == 'fixed':
                a, b = joint.find('parent').get('link'), joint.find('child').get('link')
                parents[group(b)] = group(a)
        adjacent = {frozenset((group(j.find('parent').get('link')), group(j.find('child').get('link'))))
                    for j in xml.findall('joint')}
        for a in spheres:
            for b in spheres:
                if a != b and (group(a) == group(b) or frozenset((group(a), group(b))) in adjacent):
                    config.self_collision_ignore.setdefault(a, []).append(b)
        for a, b in spec['collision_exclusions']:
            config.self_collision_ignore.setdefault(a, []).append(b)
        config.lock_joints = spec['locked_joints']
        output = self.storage.root/'robots'/record['kinematics_id']/'robot.yml'
        builder.save(config, str(output))
        document = yaml.safe_load(output.read_text())
        kin = document['kinematics']
        kin['lock_joints'] = spec['locked_joints']
        cspace = kin.get('cspace')
        if cspace:
            defaults = spec['default_joints'] | spec['locked_joints']
            cspace['default_joint_position'] = [defaults[name] for name in cspace['joint_names']]
        output.write_text(yaml.safe_dump({'robot_cfg': document}, sort_keys=False))
        import xml.etree.ElementTree as ET
        collision_links = {x.get('name') for x in ET.parse(urdf).findall('link') if x.find('collision') is not None}
        missing = sorted(link for link in collision_links if not spheres.get(link))
        # Coverage means every declared collision link is represented, not exact mesh coverage.
        record['collision_ready'] = bool(collision_links) and not missing
        record['collision_geometry'] = {'method': 'cuRobo inscribed voxel spheres (density 2)' , 'links': sorted(spheres), 'missing_links': missing, 'sphere_count': sum(map(len, spheres.values())), 'exact_mesh_coverage': False, 'self_collision_exclusions': config.self_collision_ignore}
        self._solver(record)
        return record

    def _planning_robot(self, record):
        """Apply the same native self-clearance to new and cached registrations."""
        import yaml
        path = self.storage.root/'robots'/record['kinematics_id']/'robot.yml'
        document = yaml.safe_load(path.read_text())
        kin = document.get('robot_cfg', document)['kinematics']
        padding = kin.get('self_collision_buffer') or {}
        kin['self_collision_buffer'] = {name: max(padding.get(name, 0.), SELF_COLLISION_LINK_MARGIN)
            for name in kin['collision_link_names']}
        return document

    @staticmethod
    def _collision_geometry(record):
        return (record.get('collision_geometry') or {}) | {
            'self_collision_margin_per_link_m': SELF_COLLISION_LINK_MARGIN}

    def _solver(self, record, batch_size=1, seed=None):
        identity = record['kinematics_id']
        capacity = 1 << (batch_size - 1).bit_length()
        key = (identity, capacity, seed)
        if key in self.solvers:
            self.solvers.move_to_end(key)
            if seed is not None:
                self.solvers[key].reset_seed()
                seed_randomness(seed)
            return self.solvers[key]
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        # A far-away placeholder allocates world collision storage even before a scene is supplied.
        # Keep native self-collision costs and feasibility checks active.
        config = InverseKinematicsCfg.create(robot=self._planning_robot(record), num_seeds=IK_NUM_SEEDS, use_cuda_graph=True,
            random_seed=123 if seed is None else seed,
            self_collision_check=True,
            position_tolerance=PLANNING_POSITION_TOLERANCE, orientation_tolerance=PLANNING_ROTATION_TOLERANCE,
            scene_model={'cuboid': {'_empty': {'dims': [.001, .001, .001], 'pose': [1000, 1000, 1000, 1, 0, 0, 0]}}},
            collision_cache={'obb': 128, 'mesh': 128}, max_batch_size=capacity)
        solver = InverseKinematics(config)
        self.solvers[key] = solver
        while len(self.solvers) > self.runtime.solver_cache:
            _, evicted = self.solvers.popitem(last=False)
            evicted.destroy()
        if seed is not None:
            solver.reset_seed()
            seed_randomness(seed)
        return solver

    def grasps(self, request):
        import numpy as np
        import torch
        from graspgenx.grasp_server import GraspGenXSampler
        name = request.gripper_id
        if name not in self.samplers:
            self.samplers[name] = GraspGenXSampler(self.cfg, gripper_name=name, model=self.model)
            while len(self.samplers) > self.runtime.sampler_cache:
                self.samplers.popitem(last=False)
        self.samplers.move_to_end(name)
        sampler = self.samplers[name]
        # Reset after lazy construction so cold and warm sampler calls agree.
        seed_randomness(request.seed)
        filtering = bool(request.filter_collisions and request.scene_pc)
        collision_options = {}
        if filtering and request.seed is not None:
            import trimesh
            surface, _ = trimesh.sample.sample_surface(
                sampler.get_gripper_info().collision_mesh, 2000, seed=request.seed)
            collision_options['gripper_surface_points'] = surface
        max_attempts = 4 if filtering else 1
        predicted, predicted_scores, retained_indices = [], [], []
        generated_count = rejected_count = duplicate_count = surplus_count = 0
        for attempt in range(max_attempts):
            # Filter the full model batch before applying the requested output cap.
            grasps, scores = sampler.run_inference(np.array(request.points, dtype=np.float32), sampler,
                num_grasps=request.num_grasps,
                topk_num_grasps=request.num_grasps if filtering else min(request.top_k, request.num_grasps),
                min_grasps=1, max_tries=1, remove_outliers=False)
            if not torch.isfinite(grasps).all() or not torch.isfinite(scores).all():
                raise RuntimeError('nonfinite grasp inference')
            batch = grasps.detach().cpu().numpy()
            batch_scores = scores.detach().cpu().numpy().reshape(-1)
            offset = generated_count
            generated_count += len(batch)
            keep = np.ones(len(batch), dtype=bool)
            if filtering and len(batch):
                from graspgenx.utils.collision_filter import filter_colliding_grasps
                keep = filter_colliding_grasps(
                    scene_pc=np.asarray(request.scene_pc, dtype=np.float32),
                    grasp_poses=batch,
                    gripper_collision_mesh=sampler.get_gripper_info().collision_mesh,
                    collision_threshold=request.collision_threshold,
                    batch_size=4,
                    **collision_options,
                )
                rejected_count += int(np.count_nonzero(~keep))
            for index in np.flatnonzero(keep):
                grasp = batch[index]
                # Repeated predictions must not fill the quota with the same pose.
                if filtering and any(np.allclose(grasp, old, rtol=0, atol=1e-6) for old in predicted):
                    duplicate_count += 1
                    continue
                if len(predicted) >= request.top_k:
                    surplus_count += 1
                    continue
                predicted.append(grasp)
                predicted_scores.append(batch_scores[index])
                retained_indices.append(offset + int(index))
            if len(predicted) >= request.top_k:
                break
        collision_status = 'observed_clear' if filtering else 'unchecked'
        return {'frame_id': request.frame_id, 'grasps': [
            dict(pose=pose_dict(g), confidence=float(s), collision_status=collision_status)
            for g, s in zip(predicted, predicted_scores)],
            'prediction_indices': retained_indices,
            'collision_filter': {'enabled': request.filter_collisions,
                'scene_point_count': len(request.scene_pc or []),
                'generated_count': generated_count, 'returned_count': len(predicted),
                'rejected_count': rejected_count, 'duplicate_count': duplicate_count,
                'surplus_count': surplus_count, 'requested_count': request.top_k,
                'sampling_attempts': attempt + 1, 'max_sampling_attempts': max_attempts,
                'target_met': len(predicted) == request.top_k,
                'shortfall_count': max(0, request.top_k - len(predicted)),
                'collision_threshold': request.collision_threshold,
                'scope': 'sampled gripper surface vs observed scene at final pose only'}}

    def _planner(self, record, control_frequency, seed=None):
        identity = record['kinematics_id']
        key = (identity, control_frequency, seed)
        if key not in self.planners:
            from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
            # Native IK, TrajOpt, metrics and graph rollouts retain their
            # self-collision checks, including our direct/Cartesian paths.
            config = MotionPlannerCfg.create(robot=self._planning_robot(record),
                random_seed=123 if seed is None else seed,
                self_collision_check=True,
                position_tolerance=PLANNING_POSITION_TOLERANCE, orientation_tolerance=PLANNING_ROTATION_TOLERANCE,
                scene_model={'cuboid': {'_empty': {'dims': [.001]*3, 'pose': [1000, 1000, 1000, 1, 0, 0, 0]}}},
                collision_cache={'obb': 128, 'mesh': 128}, use_cuda_graph=True,
                interpolation_dt=1./control_frequency, interpolation_buffer_size=1000)
            self.planners[key] = MotionPlanner(config)
            while len(self.planners) > self.runtime.solver_cache:
                _, evicted = self.planners.popitem(last=False)
                evicted.destroy()
        self.planners.move_to_end(key)
        if seed is not None:
            self.planners[key].reset_seed()
            seed_randomness(seed)
        return self.planners[key]

    def trajectory(self, request, record, scene, candidates=None, endpoint_failure=None, deadline=None,
                   allow_optimizer=True):
        import numpy as np
        import torch
        from curobo.types import Pose, GoalToolPose, JointState
        from .trajectory import action_chunk
        planner = self._planner(record, request.control_frequency, seed=request.seed)
        self._planning_deadline = (time.monotonic() + min(15., request.deadline_seconds * .8)
                                   if deadline is None else deadline)
        planner.update_world(self.world(scene, request.world_from_base))
        spec = record['spec']
        names = list(planner.kinematics.joint_names)
        values = request.current_joints | spec['locked_joints']
        current = JointState.from_position(torch.tensor([[values[name] for name in names]],
            device='cuda', dtype=torch.float32), joint_names=names)
        inverse = np.linalg.inv(matrix(request.world_from_base))
        if request.current_pose is not None:
            actual = planner.compute_kinematics(current).tool_poses.get_link_pose(spec['tool_link'])
            actual_pose = {'position': actual.position.reshape(-1, 3)[0].cpu().tolist(),
                'quaternion_wxyz': actual.quaternion.reshape(-1, 4)[0].cpu().tolist()}
            expected = inverse @ matrix(request.current_pose)
            observed = matrix(actual_pose)
            rotation_error = np.arccos(np.clip((np.trace(expected[:3, :3].T @ observed[:3, :3])-1)/2, -1, 1))
            if np.linalg.norm(expected[:3, 3]-observed[:3, 3]) > .005 or rotation_error > .05:
                raise ServiceError('malformed_input', 'current_pose disagrees with current_joints')
        local = pose_dict(inverse @ matrix(request.final_pose))
        goal = Pose(position=torch.tensor([local['position']], device='cuda', dtype=torch.float32),
            quaternion=torch.tensor([local['quaternion_wxyz']], device='cuda', dtype=torch.float32))
        response = {'success': False, 'action_chunk': [], 'total_steps': 0, 'truncated': False,
            'duration_seconds': 0., 'control_frequency': request.control_frequency,
            'max_joint_angle_target_change': request.max_joint_angle_target_change,
            'collision_status': 'no_valid_solution', 'self_collision_check': 'enabled',
            'failure_reason': ('Planning failed: no feasible path to the requested pose within the search budget. '
                               'Check reachability, self-collision, scene obstacles, or try an intermediate waypoint.'),
            'collision_geometry': self._collision_geometry(record),
            'scene_id': scene['scene_id'] if scene else None, 'scene_revision': scene['revision'] if scene else None}
        if endpoint_failure is not None:
            response['failure_reason'] = endpoint_failure
            return response
        if time.monotonic() >= self._planning_deadline:
            response['failure_reason'] = 'Planning search budget exhausted; choose another candidate or split the checks.'
            return response
        if candidates is not None and not len(candidates):
            response['failure_reason'] = (
                'No collision-free IK solution found for the requested endpoint. '
                'Trajectory optimization was skipped; choose another pose or grasp orientation.')
            return response
        if request.approach_pose is not None or request.continuation_poses:
            response['failure_reason'] = (
                'No feasible path with the requested Cartesian continuation; '
                'try different clearance poses or another grasp.')
        elif request.cartesian:
            response['failure_reason'] = (
                'No continuous feasible Cartesian path (IK, joint continuity, self-collision, or scene clearance); '
                'endpoint IK alone does not validate the path. Try an intermediate waypoint or another grasp. Keep Cartesian motion '
                'while carrying an object.')
        goal_tools = GoalToolPose.from_poses({spec['tool_link']: goal}, num_goalset=1)
        continuation = None
        subsequent = ([request.approach_pose] if request.approach_pose is not None else [])
        subsequent += request.continuation_poses or []
        if subsequent:
            continuation_goals = []
            for target_pose in subsequent:
                local_pose = pose_dict(inverse @ matrix(target_pose))
                continuation_goals.append(Pose(
                    position=torch.tensor([local_pose['position']], device='cuda', dtype=torch.float32),
                    quaternion=torch.tensor([local_pose['quaternion_wxyz']], device='cuda', dtype=torch.float32)))

            def continuation(target):
                state = JointState.from_position(target.reshape(1, -1).contiguous(), joint_names=names)
                for next_goal in continuation_goals:
                    path = self._cartesian_path(planner, next_goal, state, names, record)
                    if path is None:
                        return False
                    state = JointState.from_position(path[-1:].contiguous(), joint_names=names)
                return True

        positions = (self._cartesian_path(planner, goal, current, names, record)
                     if request.cartesian else self._direct_path(
                         planner, goal_tools, current, names, record, candidates=candidates,
                         continuation=continuation))
        check_continuation = request.cartesian or positions is None
        if positions is None:
            if time.monotonic() >= self._planning_deadline:
                response['failure_reason'] = 'Planning search budget exhausted; choose another candidate or split the checks.'
                return response
            if request.cartesian or not allow_optimizer:
                return response
            # The default PRM fallback can occupy the single GPU worker for
            # minutes after the HTTP deadline. Bound each request; the caller
            # can choose an intermediate waypoint or another grasp on failure.
            result = planner.plan_pose(goal_tools, current, max_attempts=1)
            if result is None or not bool(result.success.all().item()):
                status = getattr(result, 'status', None)
                if status is not None:
                    response['failure_reason'] += f' Planner status: {status}.'
                return response
            plan = result.get_interpolated_plan().reorder(names)
            positions = plan.position.reshape(-1, len(names))
        if not torch.isfinite(positions).all() or positions.shape[0] == 0:
            raise RuntimeError('invalid trajectory output')
        if continuation is not None and check_continuation and not continuation(positions[-1]):
            response['failure_reason'] = 'Endpoint is reachable, but its IK branch cannot follow the requested Cartesian continuation.'
            return response
        final_state = JointState.from_position(positions[-1:].contiguous(), joint_names=names)
        actual = planner.compute_kinematics(final_state).tool_poses.get_link_pose(spec['tool_link'])
        position_error = torch.linalg.vector_norm(actual.position-goal.position, dim=-1).max()
        quaternion_dot = (actual.quaternion*goal.quaternion).sum(dim=-1).abs().clamp(max=1.)
        rotation_error = (2*torch.acos(quaternion_dot)).max()
        if not torch.isfinite(position_error) or not torch.isfinite(rotation_error):
            raise RuntimeError('nonfinite trajectory goal error')
        if position_error.item() > PLANNING_POSITION_TOLERANCE or rotation_error.item() > PLANNING_ROTATION_TOLERANCE:
            response['failure_reason'] = (
                f"Planned endpoint misses pose tolerance: position error {position_error.item():.6f} m, "
                f"rotation error {rotation_error.item():.6f} rad.")
            return response
        active = spec['active_joints']
        path = positions[:, [names.index(name) for name in active]].detach().cpu().tolist()
        chunk = action_chunk(path, active, request.current_joints, request.control_frequency,
            request.chunks, request.max_joint_angle_target_change, smooth=True)
        checks = torch.tensor([[row.get(name, values[name]) for name in names]
            for row in [request.current_joints] + chunk['action_chunk']], device='cuda', dtype=torch.float32)
        if not bool(planner.graph_planner.check_samples_feasibility(positions).all().item()):
            response['failure_reason'] = 'Planned path violates self-collision, scene clearance, or joint limits.'
            return response
        if not bool(planner.graph_planner.check_samples_feasibility(checks).all().item()):
            response['failure_reason'] = 'Retimed action targets violate self-collision, scene clearance, or joint limits.'
            return response
        response.pop('failure_reason', None)
        return response | chunk | {'success': True, 'collision_status': 'clear' if scene else 'unchecked'}

    def _direct_path(self, planner, goal, current, names, record, max_joint_jump=None, candidates=None,
                     continuation=None):
        """Try short, collision-checked joint paths before expensive TrajOpt.

        Equivalent revolute solutions must be unwrapped near measured joints;
        otherwise multi-turn URDF limits create needless revolutions. Every
        sampled path is checked again after wrapping, including its endpoints.
        """
        import torch
        import xml.etree.ElementTree as ET
        if candidates is None:
            solution = planner.ik_solver.solve_pose(goal, current_state=current, return_seeds=16,
                seed_config=self._ik_seeds(current, names, record))
            positions = solution.js_solution.reorder(names).position.reshape(-1, len(names))
            candidates = positions[solution.success.reshape(-1)]
        else:
            candidates = candidates.clone()
        if not len(candidates):
            return None
        spec = record['spec']
        joints = ET.parse(relative(Path(spec['asset_root']), spec['urdf'])).findall('joint')
        revolute = {joint.get('name') for joint in joints if joint.get('type') in {'revolute', 'continuous'}}
        start = current.position.reshape(-1, len(names))[0]
        for index, name in enumerate(names):
            if name in revolute:
                wrapped = start[index] + torch.remainder(candidates[:, index] - start[index] + torch.pi, 2 * torch.pi) - torch.pi
                lower, upper = record['limits'][name]
                candidates[:, index] = torch.where((wrapped >= lower) & (wrapped <= upper), wrapped, candidates[:, index])
        order = torch.argsort(torch.linalg.vector_norm(candidates - start, dim=-1))
        # IK seeds frequently converge to the same branch. Do not repeat an
        # entire continuation search for sub-milliradian variants of it.
        distinct = []
        for index in order:
            if not distinct or not bool((torch.amax(torch.abs(
                    candidates[distinct] - candidates[index]), dim=1) < .001).any().item()):
                distinct.append(int(index.item()))
        order = torch.tensor(distinct, device=start.device, dtype=torch.long)
        continuation_results = {}

        def continues(index, target):
            if continuation is None:
                return True
            key = int(index.item())
            if key not in continuation_results:
                continuation_results[key] = continuation(target)
            return continuation_results[key]

        def segment(a, b):
            count = max(2, int(torch.ceil(torch.max(torch.abs(b - a)) / 0.025).item()) + 1)
            fraction = torch.linspace(0, 1, count, device=start.device, dtype=start.dtype)
            return a + fraction[:, None] * (b - a)

        for index in order:
            if time.monotonic() >= getattr(self, '_planning_deadline', float('inf')):
                return None
            target = candidates[index]
            if max_joint_jump is not None and torch.max(torch.abs(target - start)).item() > max_joint_jump:
                continue
            path = segment(start, target)
            if (bool(planner.graph_planner.check_samples_feasibility(path).all().item())
                    and continues(index, target)):
                return path
        # Two reachable poses can require different routes around the robot or
        # scene. Try nearby two-leg detours before returning through the nominal
        # posture, which can unnecessarily invert a carried object. Never use
        # joint-space detours for a Cartesian continuation.
        if max_joint_jump is None:
            directions = torch.eye(len(names), device=start.device, dtype=start.dtype)
            deviations = torch.cat([directions * scale for scale in (.35, -.35, .7, -.7, 1.2, -1.2)])
            lower = start.new_tensor([record['limits'][name][0] for name in names])
            upper = start.new_tensor([record['limits'][name][1] for name in names])
            for index in order[:4]:
                if continuation_results.get(int(index.item())) is False:
                    continue
                target = candidates[index]
                waypoints = (start + target) / 2 + deviations
                for waypoint in waypoints:
                    if time.monotonic() >= getattr(self, '_planning_deadline', float('inf')):
                        return None
                    if not bool(((waypoint >= lower) & (waypoint <= upper)).all().item()):
                        continue
                    first, second = segment(start, waypoint), segment(waypoint, target)
                    path = torch.cat((first, second[1:]))
                    if (bool(planner.graph_planner.check_samples_feasibility(path).all().item())
                            and continues(index, target)):
                        return path
        defaults = spec.get('default_joints', {}) | spec.get('locked_joints', {})
        if max_joint_jump is None and all(name in defaults for name in names):
            waypoint = start.new_tensor([defaults[name] for name in names])
            first = segment(start, waypoint)
            if bool(planner.graph_planner.check_samples_feasibility(first).all().item()):
                order = torch.argsort(torch.linalg.vector_norm(candidates - waypoint, dim=-1))
                for index in order:
                    if time.monotonic() >= getattr(self, '_planning_deadline', float('inf')):
                        return None
                    if continuation_results.get(int(index.item())) is False:
                        continue
                    target = candidates[index]
                    second = segment(waypoint, target)
                    if (bool(planner.graph_planner.check_samples_feasibility(second).all().item())
                            and continues(index, target)):
                        return torch.cat((first, second[1:]))
        return None

    def _cartesian_path(self, planner, goal, current, names, record):
        """Follow short Cartesian segments without switching IK branches.

        This is deliberately fail-closed: a failed segment never falls back to
        an unconstrained joint path that could rotate or drop a held object.
        """
        import numpy as np
        import torch
        from scipy.spatial.transform import Rotation, Slerp
        from curobo.types import Pose, GoalToolPose, JointState
        tool_link = record['spec']['tool_link']
        start_pose = planner.compute_kinematics(current).tool_poses.get_link_pose(tool_link)
        start_position = start_pose.position.reshape(-1, 3)[0].cpu().numpy()
        end_position = goal.position.reshape(-1, 3)[0].cpu().numpy()
        start_q = start_pose.quaternion.reshape(-1, 4)[0].cpu().numpy()
        end_q = goal.quaternion.reshape(-1, 4)[0].cpu().numpy()
        rotations = Rotation.from_quat(np.stack((start_q, end_q))[:, [1, 2, 3, 0]])
        angle = (rotations[0].inv() * rotations[1]).magnitude()
        count = max(1, int(np.ceil(np.linalg.norm(end_position - start_position) / 0.015)),
                    int(np.ceil(angle / 0.1)))
        if count > 100:
            return None
        interpolate = Slerp([0, 1], rotations)
        paths = [current.position.reshape(-1, len(names))[:1]]
        fractions = list(np.linspace(0, 1, count + 1)[1:])
        previous = 0.
        attempts = 0
        while fractions:
            if time.monotonic() >= getattr(self, '_planning_deadline', float('inf')):
                return None
            fraction = fractions.pop(0)
            attempts += 1
            if attempts > 400:
                return None
            quaternion = interpolate(fraction).as_quat()[[3, 0, 1, 2]].copy()
            target = Pose(position=torch.tensor((start_position + fraction * (end_position - start_position))[None],
                          device='cuda', dtype=torch.float32),
                          quaternion=torch.tensor(quaternion[None], device='cuda', dtype=torch.float32))
            segment = self._direct_path(planner, GoalToolPose.from_poses({tool_link: target}, num_goalset=1),
                                        current, names, record, max_joint_jump=0.4)
            if segment is None:
                # Near a singularity a short tool displacement can require a
                # large joint change. Refine the same straight path rather
                # than treating the sampling interval as proof of infeasibility.
                interval = fraction - previous
                if interval <= 1 / (count * 16):
                    return None
                fractions[:0] = [previous + interval / 2, fraction]
                continue
            paths.append(segment[1:])
            current = JointState.from_position(segment[-1:].contiguous(), joint_names=names)
            previous = fraction
        return torch.cat(paths)

    def world(self, scene, world_from_base):
        import numpy as np
        from curobo.scene import Scene, Cuboid, Sphere, Mesh
        inverse = np.linalg.inv(matrix(world_from_base))
        boxes, spheres, meshes = [], [], []
        for obstacle in (scene or {}).get('obstacles', []):
            pose = pose_dict(inverse @ matrix(obstacle['pose']))
            native = pose['position'] + pose['quaternion_wxyz']
            common = dict(name=obstacle['name'], pose=native)
            if obstacle['kind'] == 'box':
                boxes.append(Cuboid(**common, dims=obstacle['dimensions']))
            elif obstacle['kind'] == 'sphere':
                spheres.append(Sphere(**common, radius=obstacle['radius']))
            else:
                path = relative(Path(obstacle['asset_root']), obstacle['mesh'])
                meshes.append(Mesh(**common, file_path=str(path)))
        if not boxes and not spheres and not meshes:
            boxes.append(Cuboid(name='_empty', dims=[.001]*3, pose=[1000, 1000, 1000, 1, 0, 0, 0]))
        return Scene(cuboid=boxes, sphere=spheres, mesh=meshes)

    @staticmethod
    def _ik_seeds(current, names, record):
        """Keep local continuity without depending on one measured-pose IK basin."""
        import torch
        defaults = record['spec'].get('default_joints', {}) | record['spec'].get('locked_joints', {})
        if not all(name in defaults for name in names):
            return None
        measured = current.position.reshape(-1, len(names))
        nominal = measured.new_tensor([defaults[name] for name in names]).expand_as(measured)
        return torch.stack((measured, nominal), dim=1)

    def _batch_ik(self, request, record, scene, targets, return_seeds=1):
        import numpy as np
        import torch
        from curobo.types import Pose, GoalToolPose, JointState
        solver = self._solver(record, len(targets), seed=request.seed)
        solver.update_world(self.world(scene, request.world_from_base))
        spec = record['spec']
        inverse = np.linalg.inv(matrix(request.world_from_base))
        names = list(solver.kinematics.joint_names)
        values = request.current_joints | spec['locked_joints']
        current = JointState.from_position(torch.tensor([[values[n] for n in names]] * len(targets),
            device='cuda', dtype=torch.float32), joint_names=names)
        local = [pose_dict(inverse @ matrix(target)) for target in targets]
        goal = Pose(position=torch.tensor([p['position'] for p in local], device='cuda', dtype=torch.float32),
            quaternion=torch.tensor([p['quaternion_wxyz'] for p in local], device='cuda', dtype=torch.float32))
        result = solver.solve_pose(GoalToolPose.from_poses({spec['tool_link']: goal}, num_goalset=1),
            current_state=current, return_seeds=return_seeds,
            seed_config=self._ik_seeds(current, names, record))
        return solver, goal, result

    def ik(self, request, record, scene):
        import numpy as np
        import torch
        if request.return_best_effort:
            solver, goal, result = self._batch_ik(request, record, scene, request.targets, return_seeds=IK_NUM_SEEDS)
        else:
            solver, goal, result = self._batch_ik(request, record, scene, request.targets)
        spec = record['spec']
        names = list(solver.kinematics.joint_names)
        solution = result.js_solution.reorder(names)
        actual = solver.kinematics.compute_kinematics(solution).tool_poses.get_link_pose(spec['tool_link'])
        count = len(request.targets)
        positions = actual.position.reshape(count, -1, 3)
        quaternions = actual.quaternion.reshape(count, -1, 4)
        if request.return_best_effort:
            return self._best_effort_ik_rows(request, record, scene, result, solution, names,
                                            goal, positions, quaternions)
        errors = torch.linalg.vector_norm(positions - goal.position.reshape(count, 1, 3), dim=-1).amax(dim=1)
        dots = (quaternions * goal.quaternion.reshape(count, 1, 4)).sum(dim=-1).abs().clamp(max=1.)
        rotations = (2 * torch.acos(dots)).amax(dim=1)
        successful = result.success.reshape(count, -1).all(dim=1).cpu().tolist()
        joints = solution.position.reshape(count, -1, len(names))[:, 0].detach().cpu().tolist()
        rows = []
        for index, (q, pe, re, valid) in enumerate(zip(joints, errors.cpu().tolist(), rotations.cpu().tolist(), successful)):
            if not np.isfinite(q).all() or not np.isfinite([pe, re]).all():
                raise RuntimeError('nonfinite IK output')
            success = valid and pe <= .005 and re <= .05
            values = dict(zip(names, q))
            rows.append({'index': index, 'success': success,
                'joints': {n: values[n] for n in spec['active_joints']} if success else None,
                'position_error_m': pe, 'rotation_error_rad': re,
                'collision_status': ('clear' if success else 'no_valid_solution') if scene else 'unchecked',
                'self_collision_check': 'enabled', 'collision_geometry': self._collision_geometry(record) if scene else None})
        return {'solutions': rows, 'scene_id': scene['scene_id'] if scene else None,
                'scene_revision': scene['revision'] if scene else None}

    def _best_effort_ik_rows(self, request, record, scene, result, solution, names, goal, positions, quaternions):
        """Rank all optimized seeds, preferring feasible endpoints over closer collisions.

        Native convergence and constraint feasibility are independent. Preserve
        the normal success/joints contract, and expose failed candidates separately.
        This is the best sampled endpoint, not a global optimum certificate.
        """
        import numpy as np
        import torch
        count = len(request.targets)
        errors = torch.linalg.vector_norm(positions - goal.position.reshape(count, 1, 3), dim=-1)
        dots = (quaternions * goal.quaternion.reshape(count, 1, 4)).sum(dim=-1).abs().clamp(max=1.)
        rotations = 2 * torch.acos(dots)
        errors, rotations = errors.detach().cpu().numpy(), rotations.detach().cpu().numpy()
        joints = solution.position.reshape(count, -1, len(names)).detach().cpu().numpy()
        positions = positions.detach().cpu().numpy()
        quaternions = quaternions.detach().cpu().numpy()
        feasible = result.feasible.reshape(count, -1).detach().cpu().numpy().astype(bool)
        successful = result.success.reshape(count, -1).detach().cpu().numpy().astype(bool)
        world_from_base = matrix(request.world_from_base)
        rows = []
        for index in range(count):
            finite = (np.isfinite(joints[index]).all(axis=-1) & np.isfinite(errors[index])
                      & np.isfinite(rotations[index]) & np.isfinite(positions[index]).all(axis=-1)
                      & np.isfinite(quaternions[index]).all(axis=-1))
            choices = np.flatnonzero(finite & feasible[index])
            if not len(choices):
                choices = np.flatnonzero(finite)
            if not len(choices):
                raise RuntimeError('no finite IK candidate returned')
            # Minimax normalized error ensures both requested tolerance limits
            # pass if any returned feasible seed is within both limits.
            scores = np.maximum(errors[index] / max(request.position_tolerance_m, np.finfo(float).eps),
                                rotations[index] / max(request.rotation_tolerance_rad, np.finfo(float).eps))
            selected = int(choices[np.argmin(scores[choices])])
            pe, re = float(errors[index, selected]), float(rotations[index, selected])
            valid = bool(feasible[index, selected])
            success = bool(successful[index, selected]) and valid and pe <= .005 and re <= .05
            values = dict(zip(names, joints[index, selected].tolist()))
            values = {n: values[n] for n in record['spec']['active_joints']}
            local_pose = dict(position=positions[index, selected].tolist(),
                              quaternion_wxyz=quaternions[index, selected].tolist())
            candidate = dict(joints=values, pose_world=pose_dict(world_from_base @ matrix(local_pose)),
                position_error_m=pe, rotation_error_rad=re, feasible=valid,
                collision_status=('clear' if valid else 'no_valid_solution') if scene else 'unchecked')
            rows.append(dict(index=index, success=success, joints=values if success else None,
                position_error_m=pe, rotation_error_rad=re,
                collision_status=('clear' if success else 'no_valid_solution') if scene else 'unchecked',
                self_collision_check='enabled', collision_geometry=self._collision_geometry(record) if scene else None,
                best_effort=candidate))
        return dict(solutions=rows, scene_id=scene['scene_id'] if scene else None,
                    scene_revision=scene['revision'] if scene else None)

    def trajectory_batch(self, request, record, scene):
        """Plan independent alternatives from one measured start; never chain endpoints."""
        from manipulation_tools.contracts import Trajectory
        candidates = None
        contact_valid = None
        continuation_valid = None
        if not request.cartesian:
            if request.approach_poses is not None:
                _, _, contact = self._batch_ik(request, record, scene, request.approach_poses)
                contact_valid = contact.success.reshape(len(request.final_poses), -1).any(dim=1).tolist()
            if request.continuation_pose_sequences is not None:
                _, _, endpoints = self._batch_ik(request, record, scene,
                    [sequence[-1] for sequence in request.continuation_pose_sequences])
                continuation_valid = endpoints.success.reshape(len(request.final_poses), -1).any(dim=1).tolist()
            _, _, result = self._batch_ik(request, record, scene, request.final_poses, return_seeds=16)
            planner = self._planner(record, request.control_frequency, seed=request.seed)
            names = list(planner.kinematics.joint_names)
            positions = result.js_solution.reorder(names).position.reshape(len(request.final_poses), -1, len(names))
            valid = result.success.reshape(len(request.final_poses), -1)
            candidates = [row[mask] for row, mask in zip(positions, valid)]
        common = request.model_dump(exclude={'final_poses', 'final_pose', 'approach_poses', 'approach_pose',
                                            'continuation_poses', 'continuation_pose_sequences'})
        deadline = time.monotonic() + min(30., request.deadline_seconds * .8)
        queries = [Trajectory(**common, final_pose=target,
                approach_pose=None if request.approach_poses is None else request.approach_poses[index],
                continuation_poses=None if request.continuation_pose_sequences is None
                    else request.continuation_pose_sequences[index])
            for index, target in enumerate(request.final_poses)]
        failures = [(
                    'No collision-free IK solution found for the contact endpoint. '
                    'Shortening the pregrasp cannot fix this contact pose; sample another grasp.'
                    if contact_valid is not None and not contact_valid[index] else
                    'No collision-free IK solution found for the final continuation endpoint; choose another grasp.'
                    if continuation_valid is not None and not continuation_valid[index] else None)
            for index in range(len(queries))]
        # A difficult early candidate must not enter TrajOpt before later
        # candidates get their cheap direct-path checks. Keep model order in
        # the response while deferring optimizer fallback to a second pass.
        rows = [self.trajectory(query, record, scene,
                    candidates=None if candidates is None else candidates[index],
                    endpoint_failure=failures[index], deadline=deadline, allow_optimizer=False) | {'index': index}
                for index, query in enumerate(queries)]
        if not request.cartesian and not any(row['success'] for row in rows):
            for index, query in enumerate(queries):
                if time.monotonic() >= deadline:
                    break
                if rows[index]['success'] or failures[index] is not None or not len(candidates[index]):
                    continue
                rows[index] = self.trajectory(query, record, scene, candidates=candidates[index],
                    deadline=deadline) | {'index': index}
        return {'trajectories': rows}

    def filter_grasps(self, request, generated, scene):
        """Check the declared open-gripper mesh against all frozen scene obstacles."""
        import trimesh
        from graspgenx.x_grippers import resolve_gripper_asset_dir
        manager = trimesh.collision.CollisionManager()
        for obstacle in scene['obstacles']:
            if obstacle['kind'] == 'box':
                mesh = trimesh.creation.box(extents=obstacle['dimensions'])
            elif obstacle['kind'] == 'sphere':
                mesh = trimesh.creation.icosphere(subdivisions=3, radius=obstacle['radius'])
            else:
                path = relative(Path(obstacle['asset_root']), obstacle['mesh'])
                mesh = trimesh.load(path, force='mesh', process=False)
            manager.add_object(obstacle['name'], mesh, transform=matrix(obstacle['pose']))
        path = Path(resolve_gripper_asset_dir(request.gripper_id))/'coll_mesh.obj'
        if not path.is_file():
            raise ServiceError('unsupported_capability', 'gripper collision mesh unavailable')
        gripper = trimesh.load(path, force='mesh', process=False)
        object_transform = matrix(request.world_from_object)
        kept = []
        for grasp in generated:
            world_grasp = object_transform @ matrix(grasp['pose'])
            if not manager.in_collision_single(gripper, transform=world_grasp):
                kept.append(grasp)
        return kept

    def reachable(self, request, record, scene):
        import numpy as np
        from manipulation_tools.contracts import IK
        all_grasps = self.grasps(request)['grasps']
        generated = self.filter_grasps(request, all_grasps, scene)
        rejected_collision = len(all_grasps) - len(generated)
        transform = matrix(request.world_from_object)
        mount_inverse = np.linalg.inv(matrix(record['spec']['tool_from_grasp']))
        targets = [pose_dict(transform @ matrix(g['pose']) @ mount_inverse) for g in generated]
        if not targets:
            return {'pairs': [], 'rejections': {'gripper_scene_collision': rejected_collision, 'no_valid_ik': 0}, 'generated': len(all_grasps),
                'scene_id': scene['scene_id'], 'scene_revision': scene['revision']}
        spec = IK(kinematics_id=request.kinematics_id, gripper_id=request.gripper_id, targets=targets,
            current_joints=request.current_joints, world_from_base=request.world_from_base,
            scene_id=request.scene_id, session_id=request.session_id, seed=request.seed)
        solutions = self.ik(spec, record, scene)['solutions']
        pairs = []
        for grasp, solution, target in zip(generated, solutions, targets):
            if not solution['success']:
                continue
            joints = solution['joints']
            travel = sum(abs(joints[n] - request.current_joints[n]) for n in joints)/len(joints)
            margin = min(min(joints[n]-lo, hi-joints[n])/(hi-lo) for n, (lo, hi) in record['limits'].items() if n in joints)
            score = grasp['confidence'] - .1*travel + .1*margin
            pairs.append({'grasp': grasp, 'world_tool': target, 'ik': solution, 'score': score,
                'components': {'confidence': grasp['confidence'], 'mean_joint_travel': travel, 'minimum_normalized_limit_margin': margin},
                'collision_status': 'clear', 'approach_status': 'unchecked', 'object_contact_status': 'unchecked', 'gripper_scene_check': 'open collision mesh vs scene; sphere obstacles tessellated'})
        pairs.sort(key=lambda p: p['score'], reverse=True)
        return {'pairs': pairs, 'generated': len(all_grasps), 'rejections': {'gripper_scene_collision': rejected_collision, 'no_valid_ik': len(generated)-len(pairs)},
            'ranking_weights': {'confidence': 1., 'mean_joint_travel': -.1, 'minimum_normalized_limit_margin': .1},
            'scene_id': scene['scene_id'], 'scene_revision': scene['revision']}
