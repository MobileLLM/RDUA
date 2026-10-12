"""Resolve simulator tool links in the frames used by grasp generation."""


def gripper_tool_link(robot, gripper):
    """Return the authored tool link, or Piper's canonical URDF world link."""
    tool = robot.module_links.get((gripper, "tool0"))
    if tool is not None:
        return tool
    module = robot.voxel.modules.get(gripper) if robot.voxel is not None else None
    if getattr(module, "profile", None) == "piper_hand":
        return robot.module_links[(gripper, "world")]
    return None
