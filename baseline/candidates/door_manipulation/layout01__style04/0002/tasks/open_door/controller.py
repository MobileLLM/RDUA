import numpy as np


class Controller:
    def __init__(self, context):
        self.context = context
        self.step = 0

    def control(self, obs):
        self.step += 1
        target = 0.5 if self.context['task_id'] != 'close_door' else -0.5
        return {key: np.full(len(spec['ids']), target * min(self.step / 100, 1), dtype=spec['dtype']) for key, spec in self.context['actions'].items()}
