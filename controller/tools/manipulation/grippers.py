"""Resolve simulator tool links in the frames used by grasp generation."""


def gripper_tool_link(robot, gripper):
    """Resolve a tool link from module metadata, semantic frames, or topology.

    The fallback is the deepest common ancestor of the controlled joints'
    parents: a rigid palm, never a moving fingertip. Grasp-frame calibration
    remains separate from this physical-link selection.
    """
    tool = robot.module_links.get((gripper, "tool0"))
    if tool is not None:
        return tool
    tool = robot.module_links.get((gripper, "world"))
    if tool is not None:
        return tool
    frames = getattr(robot, "frames", {})
    frame = frames.get(gripper)
    if frame is None and len(robot.gripper_controls) == 1:
        frame = frames.get("tool")
    if frame is not None:
        return frame.parent_link_id
    control = robot.gripper_controls[gripper]
    parents = {joint.child_link: joint.parent_link for joint in robot.joints}
    paths = []
    for joint in robot.joints:
        if joint.id in control.open_targets:
            path = [joint.parent_link]
            while path[-1] in parents:
                path.append(parents[path[-1]])
            paths.append(path)
    if not paths:
        raise ValueError(f"Gripper {gripper!r} has no physical joints")
    return next(link for link in paths[0] if all(link in path for path in paths))
