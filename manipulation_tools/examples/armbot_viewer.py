"""Empty-scene ArmBot walkthrough and saved-report replay using Viser."""
from franka_viewer import FrankaViewer, Step


class ArmBotViewer(FrankaViewer):
    def __init__(self, urdf, spec, base, goal, port=8080):
        super().__init__(urdf, spec, base, goal, port=port, name='ArmBot',
            loaded_description='ArmBot and its Gloria M gripper loaded without the workstation. '
                'Gripper joints stay at their registered open positions. The grid is visual only.')
        position = base['position']
        self.server.initial_camera.position = tuple(value + offset for value, offset in zip(position, (.8, .8, .7)))
        self.server.initial_camera.look_at = tuple(value + offset for value, offset in zip(position, (0., 0., .25)))

    def replay(self, report):
        self.status.content = 'Replaying a saved empty-scene ArmBot report. No server or inference is needed.'
        self.add_step(Step('Robot prepared', 'The server prepared this ArmBot kinematics and collision model.'))
        for key, label in (('clear', 'Empty scene IK'), ('warm', 'Warm repeat'), ('reset', 'Scene omitted IK')):
            self.add_ik(label, report[key]['data'], 'Reach the tool target without any workspace obstacles.')
        self.add_trajectory('Empty scene trajectory', report['trajectory']['data'])
        grasp_input = report.get('grasp_input')
        if grasp_input:
            self.add_step(Step('Object samples', 'Surface samples of a free-floating 4 cm cube; '
                'the cube is a grasp input, not a collision obstacle.', points=grasp_input['points'],
                object_pose=grasp_input['world_from_object'], show_target=False))
            generated = report['grasps']['data']
            self.add_step(Step('Grasp generation', f'{len(generated["grasps"])} Gloria M grasp proposals. '
                'Standalone grasp proposals are not collision-checked.', points=grasp_input['points'],
                object_pose=grasp_input['world_from_object'], show_target=False))
            self.add_reachable(report['reachable']['data'], grasp_input['points'], grasp_input['world_from_object'])
        self.follow.value = False
        self.select.value = self.select.options[0]
        self.show()
