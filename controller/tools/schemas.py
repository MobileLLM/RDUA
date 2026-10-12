"""Actor-visible arguments; robot identity and measured state are injected."""


def arguments(properties, required=(), **constraints):
    return {
        "type": "object", "properties": properties, "required": list(required),
        "additionalProperties": False, **constraints,
    }


TEXT = {"type": "string", "minLength": 1, "pattern": r"\S"}
POSITION = {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3}
POSE = arguments({
    "position": POSITION,
    "quaternion_wxyz": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4},
}, ("position", "quaternion_wxyz"))
