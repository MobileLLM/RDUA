"""Run Franka IK, obstacle-aware trajectory chunks, and reachable grasp queries."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET
import yaml

from manipulation_tools.client import Client


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:18765')
    parser.add_argument('--viser', action='store_true', help='Show each stage in an interactive Viser viewer')
    parser.add_argument('--viser-port', type=int, default=8080)
    parser.add_argument('--replay', type=Path, help='View a saved JSON report in Viser without contacting the manipulation server')
    parser.add_argument('--control-frequency', type=float, default=10.)
    parser.add_argument('--chunks', type=int, default=16)
    parser.add_argument('--max-joint-angle-target-change', type=float, default=2., help='Maximum target change in rad/s')
    parser.add_argument('--planning-obstacles', type=Path,
        help='JSON array of scene obstacles; defaults to a small box near the arm path (use [] for none)')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    config = Path(__file__).with_name('franka.yaml')
    spec = yaml.safe_load(config.read_text())
    urdf = (config.parent/spec['asset_root']/spec['urdf']).resolve()

    # Target and base poses are expressed in world coordinates.
    base = {'position': [1., .2, .1], 'quaternion_wxyz': [2**-.5, 0., 0., 2**-.5]}
    goal = {'position': [1., .6, .5], 'quaternion_wxyz': base['quaternion_wxyz']}
    report = json.loads(args.replay.read_text()) if args.replay else None
    if report:
        base = report['ik_input']['world_from_base']
        goal = report['ik_input']['targets'][0]
        spec = spec | {key: report['registration_input'][key]
            for key in ('default_joints', 'locked_joints') if key in report['registration_input']}
    viewer = None
    if args.viser or args.replay:
        from franka_viewer import FrankaViewer, Step
        viewer = FrankaViewer(urdf, spec, base, goal, port=args.viser_port)
        print(f'Viser: http://127.0.0.1:{viewer.server.get_port()}', flush=True)
    try:
        if report:
            viewer.replay(report)
            viewer.hold()
            return

        defaults = spec['default_joints']
        client = Client(args.url, read_timeout=305)
        if viewer:
            viewer.status.content = 'Registering local YAML and waiting for robot preparation…'
        registration = client.register_file(config)
        prepared = client.wait_ready(registration['kinematics_id'])
        if viewer:
            viewer.add_step(Step('Robot prepared', 'The server prepared the kinematics and collision model. '
                'The tool target is shown by the colored axes.'))
            viewer.status.content = 'Running IK queries. Use the step selector to inspect completed stages.'
        common = dict(kinematics_id=registration['kinematics_id'], gripper_id='franka_panda',
            current_joints=defaults, world_from_base=base, targets=[goal])

        clear = client.scene(session_id='franka-demo', obstacles=[])
        blocked = client.scene(session_id='franka-blocked', obstacles=[{
            'name': 'block', 'kind': 'box', 'pose': goal, 'dimensions': [.5, .5, .5]}])
        start = time.monotonic()
        result = client.ik(**common, scene_id=clear['scene_id'], session_id='franka-demo')
        if viewer:
            viewer.add_ik('Clear scene IK', result, 'Reach the tool target in an empty scene.')
        warm = client.ik(**common, scene_id=clear['scene_id'], session_id='franka-demo')
        if viewer:
            viewer.add_ik('Warm repeat', warm, 'Repeat the same request with the cached solver.')
        rejection = client.ik(**common, scene_id=blocked['scene_id'], session_id='franka-blocked')
        if viewer:
            viewer.add_ik('Blocked scene IK', rejection, 'The red 50 cm cube obstructs the target.', blocked=True)
        reset = client.ik(**common)
        if viewer:
            viewer.add_ik('Scene reset', reset, 'Omit the scene; the previous obstacle is removed.')

        obstacles = json.loads(args.planning_obstacles.read_text()) if args.planning_obstacles else [{
            'name': 'planning-block', 'kind': 'box', 'pose': {'position': [1.12, .45, .4]},
            'dimensions': [.08, .12, .2]}]
        planning_scene = client.scene(session_id='franka-planning', obstacles=obstacles)
        trajectory_input = dict(kinematics_id=registration['kinematics_id'], gripper_id='franka_panda',
            current_joints=defaults, world_from_base=base, final_pose=goal,
            control_frequency=args.control_frequency, chunks=args.chunks,
            max_joint_angle_target_change=args.max_joint_angle_target_change)
        clear_trajectory = client.trajectory(**trajectory_input,
            scene_id=clear['scene_id'], session_id='franka-demo')
        obstacle_trajectory_input = trajectory_input | {'scene_id': planning_scene['scene_id'], 'session_id': 'franka-planning'}
        obstacle_trajectory = client.trajectory(**obstacle_trajectory_input)
        for label, planned in [('Clear trajectory', clear_trajectory), ('Obstacle-aware trajectory', obstacle_trajectory)]:
            print(f'{label}: success={planned["success"]}, actions={len(planned["action_chunk"])}, '
                f'total_steps={planned["total_steps"]}, truncated={planned["truncated"]}', flush=True)
            if viewer:
                viewer.add_trajectory(label, planned, planning_scene['obstacles'] if planned is obstacle_trajectory else None)

        import trimesh
        points, _ = trimesh.sample.sample_surface(trimesh.creation.box(extents=[.04]*3), 2048, seed=42)
        grasp_input = dict(kinematics_id=registration['kinematics_id'], gripper_id='franka_panda',
            current_joints=defaults, world_from_base=base, world_from_object={'position': goal['position']},
            points=points.tolist(), scene_id=clear['scene_id'], session_id='franka-demo', num_grasps=16, top_k=8)
        if viewer:
            viewer.add_step(Step('Object samples', '2,048 surface samples from a 4 cm cube, placed at the goal. '
                'These are the input to grasp generation.', points=points,
                object_pose=grasp_input['world_from_object'], show_target=False))
            viewer.status.content = 'Generating grasps and solving reachability…'
        combined = client.reachable_grasps(**grasp_input)
        if viewer:
            viewer.add_reachable(combined, points, grasp_input['world_from_object'])
            viewer.status.content = 'Finished. Browse the steps and select reachable grasp candidates.'

        output = root/'manipulation_tools/data/validation/franka_server.json'
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps({'registration_file': str(config), 'registration_input': spec,
            'prepared': asdict(prepared), 'ik_input': common, 'grasp_input': grasp_input,
            'clear': asdict(result), 'warm': asdict(warm), 'blocked': asdict(rejection), 'reset': asdict(reset),
            'trajectory_input': trajectory_input, 'planning_scene': asdict(planning_scene),
            'obstacle_trajectory_input': obstacle_trajectory_input,
            'clear_trajectory': asdict(clear_trajectory), 'obstacle_trajectory': asdict(obstacle_trajectory),
            'reachable': asdict(combined), 'wall_seconds': time.monotonic()-start}, indent=4)+'\n')

        assert result['solutions'][0]['success'], result
        assert not rejection['solutions'][0]['success'], rejection
        assert reset['solutions'][0]['success'], reset
        assert clear_trajectory['success'], clear_trajectory
        if viewer:
            viewer.hold()
    finally:
        if viewer:
            viewer.server.stop()


if __name__ == '__main__':
    main()
