"""Supported robosuite 1.4 single-arm tasks and robot aliases (no simulator imports)."""

ROBOTS = {"panda": "Panda", "ur5": "UR5e", "ur5e": "UR5e", "iiwa": "IIWA"}
SUITE_TASKS = ("Lift", "Stack", "NutAssembly", "PickPlace", "Door")
TASK_INSTRUCTIONS = {
    "Lift": "Grasp the cube and lift it off the table.",
    "Stack": "Stack the red cube on top of the green cube and release it.",
    "NutAssembly": "Place the square nut on the square peg and the round nut on the round peg.",
    "NutAssemblySingle": "Place the nut on its matching peg.",
    "NutAssemblySquare": "Place the square nut on the square peg.",
    "NutAssemblyRound": "Place the round nut on the round peg.",
    "PickPlace": "Place all four objects in their matching compartments in the target bin.",
    "PickPlaceSingle": "Place the object in its matching compartment in the target bin.",
    "PickPlaceMilk": "Place the milk carton in its matching compartment in the target bin.",
    "PickPlaceBread": "Place the bread in its matching compartment in the target bin.",
    "PickPlaceCereal": "Place the cereal box in its matching compartment in the target bin.",
    "PickPlaceCan": "Place the can in its matching compartment in the target bin.",
    "Door": "Turn the door handle to release the latch, then open the door.",
}


def robot_name(value):
    if not isinstance(value, str) or value.lower() not in ROBOTS:
        raise ValueError("Unknown robosuite robot {!r}; choose panda, ur5 (UR5e), or iiwa".format(value))
    return ROBOTS[value.lower()]


def task_name(value):
    if isinstance(value, str):
        for name in TASK_INSTRUCTIONS:
            if name.lower() == value.lower():
                return name
    raise ValueError("Unknown robosuite task {!r}; choose from {}".format(value, list(TASK_INSTRUCTIONS)))
