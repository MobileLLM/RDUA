"""Convert a planned joint path into bounded, fixed-frequency target actions."""
import bisect
import math


def action_chunk(path, joint_names, current_joints, control_frequency, chunks, max_rate, *, smooth=False):
    step_limit = max_rate / control_frequency
    points = [[current_joints[name] for name in joint_names]]
    distances = [0.0]
    for target in path:
        if len(target) != len(joint_names) or not all(math.isfinite(value) for value in target):
            raise ValueError('invalid planned joint positions')
        distance = max(abs(value - start) for value, start in zip(target, points[-1]))
        if distance > 0:
            points.append(list(target))
            distances.append(distances[-1] + distance)
    length = distances[-1]
    total_steps = max(1, math.ceil((1.5 if smooth else 1.0) * length / step_limit))
    actions = []
    # Sampling by cumulative joint distance avoids imposing one control period
    # per collision-check sample. The infinity-norm arc length bounds every
    # commanded joint increment, including intervals spanning path corners.
    for index in range(1, min(total_steps, chunks) + 1):
        if not length:
            target = points[0]
        elif index == total_steps:
            target = points[-1]
        else:
            progress = index / total_steps
            if smooth:
                progress = progress * progress * (3 - 2 * progress)
            distance = length * progress
            segment = min(bisect.bisect_right(distances, distance), len(points) - 1)
            fraction = (distance - distances[segment - 1]) / (distances[segment] - distances[segment - 1])
            target = [start + fraction * (end - start)
                      for start, end in zip(points[segment - 1], points[segment])]
        actions.append(dict(zip(joint_names, target)))
    return {'action_chunk': actions, 'total_steps': total_steps,
        'truncated': total_steps > chunks, 'duration_seconds': total_steps / control_frequency}
