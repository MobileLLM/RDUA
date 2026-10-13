"""A deterministic integration check, with no movement or task-success claim."""


class ToolCheckAgents:
    def __init__(self, camera):
        self.camera = camera

    def plan(self, context):
        return {"subgoals": [{"id": "tools", "detail": "Check multiple-view stapler perception and grasp planning.",
                              "success_criteria": "Tools return usable results; no physical task success claim."}]}

    def decide(self, context):
        history = context.tool_history
        if history and history[-1]['status'] != 'success':
            raise RuntimeError(f"Tool check failed: {history[-1]['tool']}: {history[-1]['error']}")
        if not history:
            name, args = 'perceive', {'cameras': [self.camera, 'desk_side'], 'texts': ['stapler'],
                                      'confidence_threshold': 0.25}
        elif len(history) == 1:
            objects = history[0]['output']['results'][0]['objects']
            if len(objects) != 1 or 'points_ref' not in objects[0]:
                raise RuntimeError('Tool check requires one unambiguous stapler cloud')
            name, args = 'grasp', {'points_ref': objects[0]['points_ref'], 'top_k': 8}
        elif len(history) == 2:
            name, args = 'ik', {'grasp_ref': history[1]['output']['grasp_ref']}
        elif len(history) == 3:
            output = history[-1]['output']
            indices = [output['grasp_indices'][s['index']] for s in output['solutions'] if s['success']]
            name, args = 'trajectory', {'grasp_ref': output['grasp_ref'], 'indices': indices, 'execute': False}
        else:
            return {'action': 'finish', 'reason': 'Multiple-view perception and grasp planning checked; no motion executed.'}
        return {'action': 'tool', 'tool': name, 'args': args}
