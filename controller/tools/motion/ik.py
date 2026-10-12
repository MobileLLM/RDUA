"""IK tool arguments, definition, and implementation."""

import numpy as np

from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult
from ..schemas import POSE, POSITION, TEXT, arguments
from .trajectory import resolve_targets


IK = arguments({
    "targets": {"type": "array", "items": POSE, "minItems": 1, "maxItems": 64},
    "grasp_ref": TEXT,
    "indices": {"type": "array", "items": {"type": "integer", "minimum": 0},
                "minItems": 1, "maxItems": 64, "uniqueItems": True},
    "offset_world": POSITION,
    "pregrasp_distance": {"type": "number", "minimum": 0, "maximum": 0.3},
    "support_points_ref": TEXT,
}, oneOf=[
    {"required": ["targets"], "not": {"anyOf": [{"required": ["grasp_ref"]}, {"required": ["indices"]},
        {"required": ["pregrasp_distance"]}, {"required": ["support_points_ref"]}]}},
    {"required": ["grasp_ref"], "not": {"required": ["targets"]}},
])


def definition(tools):
    """Bind this tool to an episode manipulation service and artifact store."""
    return ToolDefinition(
        "ik", "Check world-frame tool targets or candidates from grasp_ref using measured joints. "
        "Batch all candidate grasps in one call instead of calling once per grasp. "
        "Optional indices select grasp candidates; solution indices follow this selected order. "
        "offset_world, pregrasp_distance, and support_points_ref resolve exactly as in trajectory; "
        "Use for uncertain candidate selection or diagnosis; trajectory already checks IK, "
        "so do not verify every motion separately. "
        "Returns feasible joint configurations and collision scope; does not execute motion.",
        IK, lambda args, context: PerceptionExecution(lambda obs: ik(tools, args, obs, context)),
    )


def ik(tools, args, obs, context):
    targets = resolve_targets(tools, args)
    result = tools.call("ik", **tools.robot_request(obs, context), targets=targets)
    solutions = result.data.get("solutions")
    if not isinstance(solutions, list) or len(solutions) != len(targets):
        raise ToolError("IK response must contain one solution per requested target")
    for index, solution in enumerate(solutions):
        if not isinstance(solution, dict) or solution.get("index") != index or type(solution.get("success")) is not bool:
            raise ToolError("Malformed IK solution")
        if solution["success"]:
            joints = solution.get("joints")
            if not isinstance(joints, dict) or set(joints) != set(tools.config.joint_map):
                raise ToolError("Successful IK solution must name every configured active joint")
            if any(type(value) not in (int, float) or not np.isfinite(value) for value in joints.values()):
                raise ToolError("IK joint values must be finite numbers")
    output = {**result.data, "targets": targets, "request_id": result.request_id, "versions": result.versions}
    if "grasp_ref" in args:
        output.update(grasp_ref=args["grasp_ref"], grasp_indices=args.get("indices", list(range(len(targets)))))
    if not any(solution["success"] for solution in solutions):
        return ToolResult("error", output, "No reachable IK solutions")
    return ToolResult("success", output)
