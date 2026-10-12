"""Viser presentation of Franka demo snapshots; no robot preparation or inference."""
from dataclasses import dataclass
import threading
import time

import numpy as np
import viser
from viser.extras import ViserUrdf


@dataclass
class Step:
    label: str
    description: str
    joints: dict | None = None
    blocked: bool = False
    show_target: bool = True
    points: object = None
    object_pose: dict | None = None
    pairs: list | None = None
    obstacles: list | None = None


class FrankaViewer:
    def __init__(self, urdf, spec, base, goal, port=8080, name='Franka', loaded_description=None):
        self.defaults = spec['default_joints'] | spec.get('locked_joints', {})
        self.goal = goal
        self.steps = []
        self.lock = threading.RLock()
        self.server = viser.ViserServer(host='127.0.0.1', port=port, label=f'{name} demo')
        self.server.scene.set_up_direction('+z')
        self.server.initial_camera.position = (2.0, 1.4, 1.25)
        self.server.initial_camera.look_at = (1.0, .4, .45)
        self.server.scene.add_grid('/ground', width=3., height=3., cell_size=.1)
        self.server.scene.add_frame('/world', axes_length=.2, axes_radius=.004)
        self.server.scene.add_frame('/robot', position=base['position'], wxyz=base['quaternion_wxyz'],
            axes_length=.15, axes_radius=.003)
        self.robot = ViserUrdf(self.server, urdf, root_node_name='/robot',
            load_meshes=True, load_collision_meshes=False)
        self.target = self.server.scene.add_frame('/tool_target', axes_length=.12, axes_radius=.003)
        self.block = self.server.scene.add_box('/obstacle', dimensions=(.5, .5, .5), color=(220, 65, 55),
            opacity=.3, position=goal['position'], wxyz=goal['quaternion_wxyz'], visible=False)
        self.object = self.server.scene.add_frame('/object', show_axes=False, visible=False)
        self.server.scene.add_box('/object/cube', dimensions=(.04, .04, .04), color=(235, 180, 45),
            wireframe=True)
        self.grasp = self.server.scene.add_frame('/object/grasp', axes_length=.08, axes_radius=.002, visible=False)
        self.cloud = None
        self.obstacle_handles = []
        self.shown_obstacles = []
        self.server.gui.add_markdown(f'## {name} walkthrough\nBrowse the actual configurations returned by the server. '
            'Each solve starts from the YAML defaults. IK stages show individual solutions; '
            'trajectory stages show successive planned joint targets.')
        self.status = self.server.gui.add_markdown('Loading robot…')
        self.follow = self.server.gui.add_checkbox('Follow new results', initial_value=True)
        self.select = self.server.gui.add_dropdown('Step', options=('Loading',), disabled=True)
        self.previous = self.server.gui.add_button('Previous', disabled=True)
        self.next = self.server.gui.add_button('Next', disabled=True)
        self.candidate = self.server.gui.add_dropdown('Reachable grasp', options=('None',), visible=False)
        self.details = self.server.gui.add_markdown('')
        self.select.on_update(lambda _: self.show())
        self.candidate.on_update(lambda _: self.show())
        self.previous.on_click(lambda _: self.move(-1))
        self.next.on_click(lambda _: self.move(1))
        self.add_step(Step('Robot loaded', loaded_description or
            'Local YAML and URDF loaded. Fingers are locked open at 4 cm per joint.',
            show_target=False))

    def add_step(self, step):
        with self.lock:
            previous = self.select.value
            self.steps.append(step)
            options = tuple(f'{i + 1}. {item.label}' for i, item in enumerate(self.steps))
            self.select.options = options
            self.select.disabled = False
            self.select.value = options[-1] if self.follow.value or previous not in options else previous
            self.show()

    def move(self, offset):
        with self.lock:
            self.follow.value = False
            index = self.select.options.index(self.select.value)
            self.select.value = self.select.options[max(0, min(len(self.steps) - 1, index + offset))]
            self.show()

    def show(self):
        with self.lock, self.server.atomic():
            if not self.steps:
                return
            index = self.select.options.index(self.select.value)
            step = self.steps[index]
            self.previous.disabled = index == 0
            self.next.disabled = index == len(self.steps) - 1
            self.block.visible = step.blocked
            obstacles = step.obstacles or []
            if obstacles != self.shown_obstacles:
                for handle in self.obstacle_handles:
                    handle.remove()
                self.obstacle_handles = []
                for obstacle in obstacles:
                    pose = obstacle.get('pose', {})
                    common = dict(position=pose.get('position', (0., 0., 0.)),
                        wxyz=pose.get('quaternion_wxyz', (1., 0., 0., 0.)), color=(220, 65, 55), opacity=.3)
                    name = '/planning_obstacles/' + obstacle['name']
                    if obstacle['kind'] == 'box':
                        handle = self.server.scene.add_box(name, dimensions=obstacle['dimensions'], **common)
                    else:
                        import trimesh
                        from pathlib import Path
                        mesh = trimesh.creation.icosphere(radius=obstacle['radius']) if obstacle['kind'] == 'sphere' else \
                            trimesh.load(Path(obstacle['asset_root'])/obstacle['mesh'], force='mesh', process=False)
                        handle = self.server.scene.add_mesh_simple(name, mesh.vertices, mesh.faces, **common)
                    self.obstacle_handles.append(handle)
                self.shown_obstacles = obstacles
            self.object.visible = step.points is not None
            self.target.visible = step.show_target
            self.grasp.visible = False
            joints = self.defaults | (step.joints or {})
            target = self.goal
            description = step.description
            pairs = step.pairs or []
            self.candidate.visible = bool(pairs)
            if pairs:
                options = tuple(f'{i + 1}: score {pair["score"]:.3f}' for i, pair in enumerate(pairs))
                selected = self.candidate.value
                self.candidate.options = options
                self.candidate.value = selected if selected in options else options[0]
                pair = pairs[options.index(self.candidate.value)]
                joints = self.defaults | pair['ik']['joints']
                target = pair['world_tool']
                self.grasp.position = pair['grasp']['pose']['position']
                self.grasp.wxyz = pair['grasp']['pose']['quaternion_wxyz']
                self.grasp.visible = True
                description += (f'\n\nSelected confidence: {pair["grasp"]["confidence"]:.3f}. '
                    f'Ranking score: {pair["score"]:.3f}.\n\n'
                    'The small axes on the cube show the grasp frame; the larger axes show the tool target. '
                    'Approach motion and object contact are unchecked.')
            if step.points is not None:
                pose = step.object_pose or {'position': self.goal['position']}
                self.object.position = pose['position']
                self.object.wxyz = pose.get('quaternion_wxyz', (1., 0., 0., 0.))
                if self.cloud is not None:
                    self.cloud.remove()
                self.cloud = self.server.scene.add_point_cloud('/object/points',
                    points=np.asarray(step.points, dtype=np.float32), colors=(245, 190, 55), point_size=.002)
            self.target.position = target['position']
            self.target.wxyz = target['quaternion_wxyz']
            self.robot.update_cfg(np.array([joints[name] for name in self.robot.get_actuated_joint_names()]))
            self.details.content = f'### {step.label}\n{description}\n\n' + '\n'.join(
                f'- `{name}`: {value:.4f}' for name, value in joints.items())

    def add_ik(self, label, result, explanation, blocked=False):
        row = result['solutions'][0]
        status = ('Solution found.' if row['success'] else 'No valid solution; showing the starting pose.')
        status += f' World collision status: `{row["collision_status"]}`.'
        self.add_step(Step(label, explanation + '\n\n' + status, joints=row['joints'], blocked=blocked))

    def add_reachable(self, result, points, object_pose):
        pairs = result['pairs']
        description = (f'{result["generated"]} grasp proposals; {len(pairs)} reachable pairs. '
            f'Rejections: {result["rejections"]}.')
        if not pairs:
            description += ' No reachable grasp returned; showing the starting pose.'
        self.add_step(Step('Reachable grasps', description, points=points, object_pose=object_pose,
            pairs=pairs, show_target=bool(pairs)))

    def add_trajectory(self, label, result, obstacles=None):
        if not result['success']:
            self.add_step(Step(label, 'No collision-free trajectory found; no actions returned.', obstacles=obstacles))
        for index, joints in enumerate(result['action_chunk']):
            self.add_step(Step(f'{label}: target {index + 1}',
                f'Joint target at {(index + 1)/result["control_frequency"]:.2f}s. '
                f'Target changes are bounded by {result["max_joint_angle_target_change"]:g} rad/s. '
                f'Chunk truncated: {result["truncated"]}.', joints=joints, obstacles=obstacles))

    def replay(self, report):
        self.status.content = 'Replaying a saved report with the local Franka URDF. No inference is running.'
        self.add_step(Step('Robot prepared', 'Registration and preparation completed in the recorded run.'))
        for key, label, explanation in (
            ('clear', 'Clear scene IK', 'Reach the tool target in an empty scene.'),
            ('warm', 'Warm repeat', 'Repeat the same request with the cached solver.'),
            ('blocked', 'Blocked scene IK', 'The red 50 cm cube obstructs the target.'),
            ('reset', 'Scene reset', 'Omit the scene; the previous obstacle is removed.'),
        ):
            self.add_ik(label, report[key]['data'], explanation, blocked=key == 'blocked')
        if 'clear_trajectory' in report:
            self.add_trajectory('Clear trajectory', report['clear_trajectory']['data'])
        if 'obstacle_trajectory' in report:
            self.add_trajectory('Obstacle-aware trajectory', report['obstacle_trajectory']['data'],
                report['planning_scene']['data']['obstacles'])
        grasp_input = report.get('grasp_input')
        note = 'The yellow points are the object-frame surface samples supplied to grasp generation.'
        if grasp_input is None:
            import trimesh
            points, _ = trimesh.sample.sample_surface(trimesh.creation.box(extents=[.04]*3), 2048, seed=42)
            grasp_input = {'points': points, 'world_from_object': {'position': self.goal['position']}}
            note = 'Legacy report: cube samples reconstructed from the original demo seed; input points were not saved.'
        self.add_step(Step('Object samples', note, points=grasp_input['points'],
            object_pose=grasp_input['world_from_object'], show_target=False))
        self.add_reachable(report['reachable']['data'], grasp_input['points'], grasp_input['world_from_object'])
        self.follow.value = False
        self.select.value = self.select.options[0]
        self.show()

    def hold(self):
        print(f'Viser: http://127.0.0.1:{self.server.get_port()} (Ctrl+C to exit)', flush=True)
        try:
            while True:
                time.sleep(.5)
        except KeyboardInterrupt:
            pass
