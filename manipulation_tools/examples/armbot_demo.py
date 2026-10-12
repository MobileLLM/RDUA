"""Demo candidate 12's ArmBot/Gloria M in an empty scene, with optional Viser.

Export using the simulation Python, then run/replay using the manipulation-tools
environment with --robot-config. No workstation task, mount, or scene is loaded.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'manipulation_tools/src'))
from manipulation_tools.client import Client


def pose_matrix(pose):
    transform = np.eye(4)
    quaternion = pose.get('quaternion_wxyz', (1., 0., 0., 0.))
    transform[:3, :3] = Rotation.from_quat([*quaternion[1:], quaternion[0]]).as_matrix()
    transform[:3, 3] = pose.get('position', (0., 0., 0.))
    return transform


def matrix_pose(transform):
    quaternion = Rotation.from_matrix(transform[:3, :3]).as_quat()
    return {'position': transform[:3, 3].tolist(),
        'quaternion_wxyz': [float(quaternion[3]), *quaternion[:3].tolist()]}


def tool_pose(urdf, spec, joints, world_from_base):
    transforms = {spec['base_link']: pose_matrix(world_from_base)}
    pending = list(ET.parse(urdf).getroot().findall('joint'))
    values = joints | spec.get('locked_joints', {})
    while pending:
        progressed = False
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            if parent not in transforms:
                continue
            origin = joint.find('origin')
            transform = np.eye(4)
            if origin is not None:
                transform[:3, 3] = [float(value) for value in origin.get('xyz', '0 0 0').split()]
                transform[:3, :3] = Rotation.from_euler('xyz',
                    [float(value) for value in origin.get('rpy', '0 0 0').split()]).as_matrix()
            motion = np.eye(4)
            if joint.get('type') != 'fixed':
                axis_element = joint.find('axis')
                axis = np.array([float(value) for value in
                    (axis_element.get('xyz') if axis_element is not None else '1 0 0').split()])
                axis /= np.linalg.norm(axis)
                value = values[joint.get('name')]
                if joint.get('type') in ('revolute', 'continuous'):
                    motion[:3, :3] = Rotation.from_rotvec(axis*value).as_matrix()
                elif joint.get('type') == 'prismatic':
                    motion[:3, 3] = axis*value
                else:
                    raise ValueError(f'unsupported joint type: {joint.get("type")}')
            transforms[joint.find('child').get('link')] = transforms[parent] @ transform @ motion
            pending.remove(joint)
            progressed = True
        if not progressed:
            raise ValueError('URDF joints cannot be resolved from the registered base link')
    return matrix_pose(transforms[spec['tool_link']])


def export_bundle(robot_path, output):
    from byorobotsim.sim.core import CompositeRobot, JointPose, RobotSpec
    from workstation_demo import export_robot
    robot_spec = RobotSpec.from_yaml(robot_path)
    robot = CompositeRobot.from_spec(robot_spec)
    positions = dict(robot.joint_pose_zero().positions_rad)
    for control in robot.gripper_controls.values():
        positions.update(control.open_targets)
    positions.update(robot_spec.initial_pose_rad)
    robot.forward_kinematics(JointPose(positions))
    active = [joint.id for joint in robot.joints if joint.type != 'fixed' and joint.control.coordinate_type == 'angular']
    locked = {joint.id: positions[joint.id] for joint in robot.joints if joint.type == 'prismatic'}
    generated = ROOT/'manipulation_tools/data/grippers/generated/gloria_m/registration.json'
    registration_path = generated if generated.is_file() else ROOT/'manipulation_tools/assets/grippers/gloria_m/registration.reference.json'
    mount = np.array(json.loads(registration_path.read_text())['frames']['T_tool_grasp'])
    bundle = output/'bundle'
    bundle.mkdir(parents=True, exist_ok=True)
    export_robot(robot, bundle)
    spec = {'asset_root': '.', 'urdf': 'robot.urdf', 'base_link': robot.root_link,
        'tool_link': 'hand__tool0', 'gripper_id': 'gloria_m', 'active_joints': active,
        'default_joints': {name: positions[name] for name in active}, 'locked_joints': locked,
        'tool_from_grasp': matrix_pose(mount),
        'collision_exclusions': [sorted(pair) for pair in sorted(robot.excluded_collision_pairs, key=lambda pair: sorted(pair))]}
    config = bundle/'robot.yaml'
    config.write_text(yaml.safe_dump(spec, sort_keys=False, indent=4))
    return config


def load_robot(config):
    config = config.expanduser().resolve()
    spec = yaml.safe_load(config.read_text())
    spec['asset_root'] = str((config.parent/spec['asset_root']).resolve())
    if spec['gripper_id'] != 'gloria_m' or spec['tool_link'] != 'hand__tool0':
        raise ValueError('expected the ArmBot/Gloria M registration exported by this demo')
    return spec, Path(spec['asset_root'])/spec['urdf']


def demo_inputs(spec, urdf):
    base = {'position': [0., 0., .1], 'quaternion_wxyz': [1., 0., 0., 0.]}
    current = spec['default_joints']
    target_joints = dict(current)
    limits = {joint.get('name'): joint.find('limit') for joint in ET.parse(urdf).getroot().findall('joint')}
    for index, name in enumerate(spec['active_joints'][:3]):
        delta = .15 if index % 2 == 0 else -.15
        limit = limits[name]
        low, high = float(limit.get('lower')), float(limit.get('upper'))
        target_joints[name] = min(high, max(low, current[name]+delta))
    return {'world_from_base': base, 'current_pose': tool_pose(urdf, spec, current, base),
        'final_pose': tool_pose(urdf, spec, target_joints, base), 'target_joints': target_joints}


def run_demo(client, config, spec, urdf, control_frequency=10., chunks=16, max_rate=2., skip_grasps=False, viewer=None):
    if viewer:
        from armbot_viewer import Step
    inputs = demo_inputs(spec, urdf)
    started = time.monotonic()
    registration = client.register_file(config)
    prepared = client.wait_ready(registration['kinematics_id'])
    scene = client.scene(session_id='armbot-empty-demo', obstacles=[])
    common = {'kinematics_id': registration['kinematics_id'], 'gripper_id': 'gloria_m',
        'current_joints': spec['default_joints'], 'world_from_base': inputs['world_from_base']}
    scene_ids = {'scene_id': scene['scene_id'], 'session_id': 'armbot-empty-demo'}
    ik_input = common | {'targets': [inputs['final_pose']]}
    report = {'registration_file': str(config), 'registration_input': spec, 'demo_inputs': inputs,
        'prepared': asdict(prepared), 'scene': asdict(scene), 'ik_input': ik_input}
    if viewer:
        viewer.add_step(Step('Robot prepared', 'ArmBot collision model prepared; the scene has no obstacles.'))
    for key, label, ids in (('clear', 'Empty scene IK', scene_ids), ('warm', 'Warm repeat', scene_ids),
            ('reset', 'Scene omitted IK', {})):
        result = client.ik(**(ik_input | ids))
        report[key] = asdict(result)
        print(f'{label}: success={result["solutions"][0]["success"]}', flush=True)
        if viewer:
            viewer.add_ik(label, result, 'Reach the tool target in an empty scene with self-collision checking.')
    trajectory_input = common | scene_ids | {'current_pose': inputs['current_pose'], 'final_pose': inputs['final_pose'],
        'control_frequency': control_frequency, 'chunks': chunks, 'max_joint_angle_target_change': max_rate}
    trajectory = client.trajectory(**trajectory_input)
    report.update(trajectory_input=trajectory_input, trajectory=asdict(trajectory))
    print(f'Trajectory: success={trajectory["success"]}, actions={len(trajectory["action_chunk"])}, '
        f'total_steps={trajectory["total_steps"]}, truncated={trajectory["truncated"]}', flush=True)
    if viewer:
        viewer.add_trajectory('Empty scene trajectory', trajectory)
    if not skip_grasps:
        import trimesh
        points, _ = trimesh.sample.sample_surface(trimesh.creation.box(extents=[.04]*3), 2048, seed=42)
        object_pose = matrix_pose(pose_matrix(inputs['final_pose']) @ pose_matrix(spec['tool_from_grasp']))
        grasp_input = common | scene_ids | {'world_from_object': object_pose,
            'points': points.tolist(), 'num_grasps': 16, 'top_k': 8}
        grasps = client.grasps(gripper_id='gloria_m', points=points.tolist(), num_grasps=16, top_k=8)
        if viewer:
            viewer.add_step(Step('Grasp generation', f'{len(grasps["grasps"])} Gloria M grasp proposals '
                'from a free-floating 4 cm cube. The cube is a grasp input, not a scene obstacle.',
                points=points, object_pose=object_pose, show_target=False))
        reachable = client.reachable_grasps(**grasp_input)
        report.update(grasp_input=grasp_input, grasps=asdict(grasps), reachable=asdict(reachable))
        print(f'Grasps: {len(grasps["grasps"])}; reachable pairs: {len(reachable["pairs"])}', flush=True)
        if viewer:
            viewer.add_reachable(reachable, points, object_pose)
    report['wall_seconds'] = time.monotonic()-started
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:18765')
    parser.add_argument('--robot', type=Path,
        default=ROOT/'codesign/baseline/candidates/workstation_assistant/layout01__style01/0012/robot.yaml')
    parser.add_argument('--robot-config', type=Path, help='Use an already exported ArmBot registration; no simulation imports')
    parser.add_argument('--output', type=Path, default=ROOT/'manipulation_tools/data/validation/armbot_server')
    parser.add_argument('--export-only', action='store_true', help='Export only the robot; do not contact the server')
    parser.add_argument('--viser', action='store_true')
    parser.add_argument('--viser-port', type=int, default=8081)
    parser.add_argument('--replay', type=Path, help='Replay a report in Viser without contacting the server')
    parser.add_argument('--control-frequency', type=float, default=10.)
    parser.add_argument('--chunks', type=int, default=16)
    parser.add_argument('--max-joint-angle-target-change', type=float, default=2.)
    parser.add_argument('--skip-grasps', action='store_true', help='Run only IK and trajectory planning')
    args = parser.parse_args()
    if args.control_frequency <= 0 or args.chunks < 1 or args.max_joint_angle_target_change <= 0:
        parser.error('control frequency, chunks, and joint-target rate must be positive')
    report = json.loads(args.replay.read_text()) if args.replay else None
    output = args.output.expanduser().resolve()
    if report:
        config = args.robot_config or Path(report['registration_file'])
    else:
        output.mkdir(parents=True, exist_ok=True)
        config = args.robot_config or export_bundle(args.robot, output)
    config = config.expanduser().resolve()
    spec, urdf = load_robot(config)
    if args.export_only:
        print(config, flush=True)
        return
    inputs = report['demo_inputs'] if report else demo_inputs(spec, urdf)
    if report:
        spec = spec | report['registration_input']
    viewer = None
    try:
        if args.viser or report:
            from armbot_viewer import ArmBotViewer
            viewer = ArmBotViewer(urdf, spec, inputs['world_from_base'], inputs['final_pose'], port=args.viser_port)
            print(f'Viser: http://127.0.0.1:{viewer.server.get_port()}', flush=True)
        if report:
            viewer.replay(report)
        else:
            if viewer:
                viewer.status.content = 'Registering ArmBot and querying the empty scene…'
            report = run_demo(Client(args.url, read_timeout=305), config, spec, urdf,
                args.control_frequency, args.chunks, args.max_joint_angle_target_change, args.skip_grasps, viewer)
            target = output/'report.json'
            target.write_text(json.dumps(report, indent=4, allow_nan=False)+'\n')
            print(f'Report: {target}', flush=True)
            if viewer:
                viewer.status.content = 'Finished. Browse IK solutions, trajectory targets, and grasp candidates.'
            if not report['clear']['data']['solutions'][0]['success'] or not report['trajectory']['data']['success']:
                raise RuntimeError('ArmBot IK or trajectory planning failed; inspect the saved report')
        if viewer:
            viewer.hold()
    finally:
        if viewer:
            viewer.server.stop()


if __name__ == '__main__':
    main()
