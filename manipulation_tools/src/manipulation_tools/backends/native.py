"""Persistent pinned GraspGenX/cuRobo adapters. Imported only by the GPU worker."""
from collections import OrderedDict
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

from manipulation_tools.server.storage import relative
from manipulation_tools.server.worker import ServiceError


# Leave tracking headroom beneath the simulator's 3mm / 0.03rad settling
# thresholds. Accepting a 5mm IK endpoint can never be corrected by holding
# that endpoint's joint targets, even with perfect joint tracking.
PLANNING_POSITION_TOLERANCE = 0.001
PLANNING_ROTATION_TOLERANCE = 0.01


def disable_rollout_self_collision(rollout):
    """The pinned cuRobo flag omits metrics and graph feasibility rollouts.

    Disable their self-collision weights before solver/CUDA graph creation;
    scene clearance and joint-limit constraints remain active.
    """
    for costs in rollout.get_cost_manager_configs():
        costs.disable_self_collision()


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


class NativeBackend:
    def __init__(self, paths, runtime, storage):
        self.paths, self.runtime, self.storage = paths, runtime, storage
        self.samplers, self.solvers, self.planners = OrderedDict(), OrderedDict(), OrderedDict()
        self.depth_calibrators = {}
        self.ready = False
        self.versions = {}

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
        os.environ.setdefault('XDG_CACHE_HOME', str(self.paths.data_dir/'cache'))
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
        self.grippers = []
        from graspgenx.x_grippers import resolve_gripper_asset_dir
        for name in ('franka_panda', 'gloria_m'):
            root = Path(resolve_gripper_asset_dir(name))
            hashes = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(root.rglob('*')) if p.is_file() and '__pycache__' not in str(p)}
            version = hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest()
            self.grippers.append({'gripper_id': name, 'version': version, 'frame_id': 'grasp', 'contact_policy': 'forbid_all', 'assets': hashes})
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

    def _solver(self, record, batch_size=1):
        identity = record['kinematics_id']
        capacity = 1 << (batch_size - 1).bit_length()
        key = (identity, capacity)
        if key in self.solvers:
            self.solvers.move_to_end(key)
            return self.solvers[key]
        from curobo.inverse_kinematics import InverseKinematics, InverseKinematicsCfg
        path = self.storage.root/'robots'/identity/'robot.yml'
        # A far-away placeholder allocates world collision storage even before a scene is supplied.
        config = InverseKinematicsCfg.create(robot=str(path), num_seeds=32, use_cuda_graph=True,
            self_collision_check=False,
            position_tolerance=PLANNING_POSITION_TOLERANCE, orientation_tolerance=PLANNING_ROTATION_TOLERANCE,
            scene_model={'cuboid': {'_empty': {'dims': [.001, .001, .001], 'pose': [1000, 1000, 1000, 1, 0, 0, 0]}}},
            collision_cache={'obb': 128, 'mesh': 128}, max_batch_size=capacity)
        disable_rollout_self_collision(config.core_cfg.metrics_rollout_config)
        solver = InverseKinematics(config)
        self.solvers[key] = solver
        while len(self.solvers) > self.runtime.solver_cache:
            _, evicted = self.solvers.popitem(last=False)
            evicted.destroy()
        return solver

    def grasps(self, request):
        import numpy as np
        import torch
        from graspgenx.grasp_server import GraspGenXSampler
        name = request.gripper_id
        if name not in self.samplers:
            self.samplers[name] = GraspGenXSampler(self.cfg, gripper_name=name, model=self.model)
            if name == 'gloria_m':
                from manipulation_tools.backends.grasp_depth import GraspDepthCalibrator
                from graspgenx.x_grippers import resolve_gripper_asset_dir
                self.depth_calibrators[name] = GraspDepthCalibrator.gloria(
                    self.samplers[name].gripper, Path(resolve_gripper_asset_dir(name)))
            while len(self.samplers) > self.runtime.sampler_cache:
                evicted, _ = self.samplers.popitem(last=False)
                self.depth_calibrators.pop(evicted, None)
        self.samplers.move_to_end(name)
        sampler = self.samplers[name]
        grasps, scores = sampler.run_inference(np.array(request.points, dtype=np.float32), sampler,
            num_grasps=request.num_grasps, topk_num_grasps=min(request.top_k, request.num_grasps),
            min_grasps=1, max_tries=1, remove_outliers=False)
        if not torch.isfinite(grasps).all() or not torch.isfinite(scores).all():
            raise RuntimeError('nonfinite grasp inference')
        predicted = grasps.detach().cpu().numpy()
        predicted_scores = scores.detach().cpu().numpy().reshape(-1)
        if name != 'gloria_m' or not len(predicted):
            return {'frame_id': request.frame_id, 'grasps': [
                dict(pose=pose_dict(g), confidence=float(s), collision_status='unchecked')
                for g, s in zip(predicted, predicted_scores)]}
        from manipulation_tools.backends.grasp_depth import score_poses
        refined = self.depth_calibrators[name].refine(request.points, predicted)
        corrected = np.array([g for g, _, _ in refined])
        corrected_scores = (score_poses(sampler, request.points, corrected)
                            if any(offset > 0 for _, offset, _ in refined) else predicted_scores)
        if not np.isfinite(corrected_scores).all():
            raise RuntimeError('nonfinite calibrated grasp scores')
        candidates = [dict(
            pose=pose_dict(g), confidence=float(s), collision_status='unchecked',
            predicted_pose=pose_dict(raw), predicted_confidence=float(raw_score),
            depth_offset_m=offset, depth_status=status,
        ) for (g, offset, status), s, raw, raw_score in zip(
            refined, corrected_scores, predicted, predicted_scores)]
        # A shallow proposal requiring insertion but blocked by target
        # clearance must not regain top rank merely through its raw score.
        rejected = [item for item in candidates
                    if item['depth_status'] == 'target_collision_limited' and item['depth_offset_m'] == 0.]
        candidates = [item for item in candidates if item not in rejected]
        candidates.sort(key=lambda item: item['confidence'], reverse=True)
        return {'frame_id': request.frame_id, 'grasps': candidates,
                'depth_rejections': [{'predicted_pose': item['predicted_pose'],
                                      'predicted_confidence': item['predicted_confidence'],
                                      'reason': 'Required insertion has insufficient target clearance'}
                                     for item in rejected]}

    def _planner(self, record, control_frequency):
        identity = record['kinematics_id']
        key = (identity, control_frequency)
        if key not in self.planners:
            from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
            config = MotionPlannerCfg.create(robot=str(self.storage.root/'robots'/identity/'robot.yml'),
                self_collision_check=False,
                position_tolerance=PLANNING_POSITION_TOLERANCE, orientation_tolerance=PLANNING_ROTATION_TOLERANCE,
                scene_model={'cuboid': {'_empty': {'dims': [.001]*3, 'pose': [1000, 1000, 1000, 1, 0, 0, 0]}}},
                collision_cache={'obb': 128, 'mesh': 128}, use_cuda_graph=True,
                interpolation_dt=1./control_frequency, interpolation_buffer_size=1000)
            for solver_config in (config.ik_solver_config, config.trajopt_solver_config):
                disable_rollout_self_collision(solver_config.core_cfg.metrics_rollout_config)
            disable_rollout_self_collision(config.graph_planner_config.rollout_config)
            self.planners[key] = MotionPlanner(config)
            while len(self.planners) > self.runtime.solver_cache:
                _, evicted = self.planners.popitem(last=False)
                evicted.destroy()
        self.planners.move_to_end(key)
        return self.planners[key]

    def trajectory(self, request, record, scene, candidates=None):
        import numpy as np
        import torch
        from curobo.types import Pose, GoalToolPose, JointState
        from .trajectory import action_chunk
        planner = self._planner(record, request.control_frequency)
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
            'collision_status': 'no_valid_solution', 'self_collision_check': 'disabled',
            'failure_reason': ('Planning failed: no feasible path to the requested pose within the search budget. '
                               'Check reachability, scene obstacles, or try an intermediate waypoint.'),
            'collision_geometry': record.get('collision_geometry'),
            'scene_id': scene['scene_id'] if scene else None, 'scene_revision': scene['revision'] if scene else None}
        if request.approach_pose is not None:
            response['failure_reason'] = (
                'No feasible path with a Cartesian continuation to the grasp; '
                'try a shorter pregrasp distance or another grasp.')
        elif request.cartesian:
            response['failure_reason'] = (
                'No continuous feasible Cartesian path (IK, joint continuity, or scene clearance); '
                'endpoint IK alone does not validate the path. Try an intermediate waypoint or another grasp. Keep Cartesian motion '
                'while carrying an object.')
        goal_tools = GoalToolPose.from_poses({spec['tool_link']: goal}, num_goalset=1)
        continuation = None
        if request.approach_pose is not None:
            approach = pose_dict(inverse @ matrix(request.approach_pose))
            approach_goal = Pose(
                position=torch.tensor([approach['position']], device='cuda', dtype=torch.float32),
                quaternion=torch.tensor([approach['quaternion_wxyz']], device='cuda', dtype=torch.float32))

            def continuation(target):
                state = JointState.from_position(target.reshape(1, -1).contiguous(), joint_names=names)
                return self._cartesian_path(planner, approach_goal, state, names, record) is not None

        positions = (self._cartesian_path(planner, goal, current, names, record)
                     if request.cartesian else self._direct_path(
                         planner, goal_tools, current, names, record, candidates=candidates,
                         continuation=continuation))
        check_continuation = request.cartesian or positions is None
        if positions is None:
            if request.cartesian:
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
            response['failure_reason'] = 'Pregrasp is reachable, but its IK branch cannot continue to the grasp.'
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
            response['failure_reason'] = 'Planned path violates scene clearance or joint limits.'
            return response
        if not bool(planner.graph_planner.check_samples_feasibility(checks).all().item()):
            response['failure_reason'] = 'Retimed action targets violate scene clearance or joint limits.'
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
            solution = planner.ik_solver.solve_pose(goal, current_state=current, return_seeds=16)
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
        for index in order:
            target = candidates[index]
            if max_joint_jump is not None and torch.max(torch.abs(target - start)).item() > max_joint_jump:
                continue
            count = max(2, int(torch.ceil(torch.max(torch.abs(target - start)) / 0.025).item()) + 1)
            fraction = torch.linspace(0, 1, count, device=start.device, dtype=start.dtype)
            path = start + fraction[:, None] * (target - start)
            if (bool(planner.graph_planner.check_samples_feasibility(path).all().item())
                    and (continuation is None or continuation(target))):
                return path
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
        for fraction in np.linspace(0, 1, count + 1)[1:]:
            quaternion = interpolate(fraction).as_quat()[[3, 0, 1, 2]].copy()
            target = Pose(position=torch.tensor([start_position + fraction * (end_position - start_position)],
                          device='cuda', dtype=torch.float32),
                          quaternion=torch.tensor(quaternion[None], device='cuda', dtype=torch.float32))
            segment = self._direct_path(planner, GoalToolPose.from_poses({tool_link: target}, num_goalset=1),
                                        current, names, record, max_joint_jump=0.4)
            if segment is None:
                return None
            paths.append(segment[1:])
            current = JointState.from_position(segment[-1:].contiguous(), joint_names=names)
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

    def _batch_ik(self, request, record, scene, targets, return_seeds=1):
        import numpy as np
        import torch
        from curobo.types import Pose, GoalToolPose, JointState
        solver = self._solver(record, len(targets))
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
            current_state=current, return_seeds=return_seeds)
        return solver, goal, result

    def ik(self, request, record, scene):
        import numpy as np
        import torch
        solver, goal, result = self._batch_ik(request, record, scene, request.targets)
        spec = record['spec']
        names = list(solver.kinematics.joint_names)
        solution = result.js_solution.reorder(names)
        actual = solver.kinematics.compute_kinematics(solution).tool_poses.get_link_pose(spec['tool_link'])
        count = len(request.targets)
        positions = actual.position.reshape(count, -1, 3)
        quaternions = actual.quaternion.reshape(count, -1, 4)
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
                'self_collision_check': 'disabled', 'collision_geometry': record.get('collision_geometry') if scene else None})
        return {'solutions': rows, 'scene_id': scene['scene_id'] if scene else None,
                'scene_revision': scene['revision'] if scene else None}

    def trajectory_batch(self, request, record, scene):
        """Plan independent alternatives from one measured start; never chain endpoints."""
        from manipulation_tools.contracts import Trajectory
        candidates = None
        if not request.cartesian:
            _, _, result = self._batch_ik(request, record, scene, request.final_poses, return_seeds=16)
            names = list(self._planner(record, request.control_frequency).kinematics.joint_names)
            positions = result.js_solution.reorder(names).position.reshape(len(request.final_poses), -1, len(names))
            valid = result.success.reshape(len(request.final_poses), -1)
            candidates = [row[mask] for row, mask in zip(positions, valid)]
        common = request.model_dump(exclude={'final_poses', 'final_pose', 'approach_poses', 'approach_pose'})
        return {'trajectories': [
            self.trajectory(Trajectory(**common, final_pose=target,
                approach_pose=None if request.approach_poses is None else request.approach_poses[index]), record, scene,
                candidates=None if candidates is None else candidates[index]) | {'index': index}
            for index, target in enumerate(request.final_poses)
        ]}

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
            scene_id=request.scene_id, session_id=request.session_id)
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
