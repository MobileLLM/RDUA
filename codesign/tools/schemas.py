"""The complete public design-tool surface."""


def tool(name, description, properties, required):
    return dict(type='function', name=name, description=description, strict=False,
                parameters=dict(type='object', properties=properties, required=required,
                                additionalProperties=False))


TOOLS = [
    tool('submit', 'Validate complete robot YAML sources and mount YAML, then atomically spawn the valid design. initial_pose_rad is optional; colliding initial poses trigger a bounded joint search. Success returns revised robot and mount YAML; search exhaustion rejects the candidate. Returns images from the simulation scene cameras with matching camera_names, or validation errors with the attempted design YAML and candidate previews when available. Rejected previews show attempted_revision; the live scene remains unchanged. Keys in robot_yaml are hardware IDs referenced by mount_yaml; assignments must map every target to exactly one mounted instance ID. After spawning, checks collision-aware endpoint IK for every target in this same call and returns satisfied, per-target statuses and three-camera IK witness previews. Invalid assignments skip IK. valid reports design validity; satisfied reports all targets passing. Reachability does not certify task execution.', {
        'robot_yaml': {'type': 'object', 'additionalProperties': {'type': 'string'}},
        'mount_yaml': {'type': 'string'},
        'assignments': {'type': 'object', 'additionalProperties': {'type': 'string'}}},
        ['robot_yaml', 'mount_yaml', 'assignments']),
    tool('finish', 'Finalize the current design and end the run. Requires the current revision to have passed reachability for every target. If a later experiment is worse, resubmit the best passing design before calling finish.', {}, []),
]
