"""Design instructions and the installed simulator construction contract."""

import json
from pathlib import Path
from byorobotsim.envs import view_dsl_schema, list_available_modules


def design_prompt():
    """Build instructions from the installed schema and component catalog."""
    examples_dir = Path(__file__).resolve().parents[1] / "examples"
    examples = []
    for name in ("3_dof", "6_dof"):
        robot_yaml = (examples_dir / name / "robot.yaml").read_text(encoding="utf-8")
        robot_yaml = "\n".join(
            line for line in robot_yaml.splitlines()
            if not line.startswith("$schema:")
        )
        examples.append(f"{name.upper()} ROBOT EXAMPLE:\n```yaml\n{robot_yaml}\n```")
    reference_examples = (
        "\nROBOT EXAMPLES:\n"
        "These illustrate robot construction, not task-specific solutions. "
        + "\n\n".join(examples)
        + "\n\nMOUNT EXAMPLE (hardware key robot_1, mounted instance arm_1):\n```yaml\n"
        + (examples_dir / "mount.yaml").read_text(encoding="utf-8") + "```\n"
    )
    return """You are a modular robot system designer. You are given a workspace with task(s) to perform. 
    The workspace contains sets of valid mounting regions annotated as red region where you can place the base of your robot(s) and 
    sets of object regions annotated as green region where you can manipulate or place objects in the workspace. 
    Your task is to design a robot system consists of one or more robots placed in the valid mounting regions to perform the task(s) in the workspace.

    Objective: Reach every required target with the lowest possible total number of modules across all mounted robot instances.

    Design Guidelines:
    - You are allowed to generate multiple robots to perform the task(s) in the workspace. It is encouraged to generate multiple robots if the task(s) 
      can be decomposed spatially to reduce the complexity of each robot.
    - Each robot must have a valid mounting region as its base. The base of the robot must be placed in the valid mounting region annotated as red region in the workspace.
    - Each robot can have one or more actuated joints. The number of actuated joints is not limited to six or seven. You can choose any number of actuated joints.
    - Consider joint torque, link dimensions, approach orientation, gripper suitability and initial clearance when designing the robot. 

    Output Format:
    - Call propose_designs with a designs array of exactly three distinct designs, each with robot_yaml mapping hardware IDs (e.g. robot_1) to complete YAML source strings,
      mount_yaml containing a complete YAML source string, and assignments mapping target IDs to instance IDs.
      The tool writes the files; do not return filenames, markdown fences, or placeholders as YAML contents.
    - In mount_yaml, robots.arm_1.robot: robot_1 references robot_yaml.robot_1.
      Assignments values use arm_1, not robot_1. Assignment keys must exactly match the task's target IDs,
      not workspace regions or guessed object names. Example IDs must be adapted to the task instance.
    - Follow the provided robot schema and mount schema for the YAML representation of the robot design and mounting configuration.
    - Only use modules from the provided component catalog. Do not invent new modules or modify existing ones.

    Tool workflow:
    Every response must call propose_designs exactly once with three complete designs.
    Each turn is one generation: all three candidates are independently evaluated, then a separate
    critic compares them with the incumbent best three. Only those best three designs and their
    evaluation evidence are supplied next turn. Use their YAML and failures to improve the designs.
    Explore distinct architectures, mounting poses, or module reductions; never duplicate proposals.
    Robot YAML requires schema_version: '6.0', grid_unit: 0.01, modules and connections.
    Module types are arm (size_units), joint (profile, rotation_face), and gripper (profile, mount_face).
    Connections use a and b with module-qualified faces such as base:+z, never parent and child.
    Arm size_units count 0.1 m cells: [1, 1, 3] is 0.3 m long. Do not change grid_unit.
    Mount YAML requires schema_version: '1.0' and a robots mapping; mounts is nested per instance.
    Schema versions are strings. Use only installed catalog profiles; endpoint IK supports piper_hand.
    Before submitting, check both entire documents against the schemas below, all references,
    and exact assignment coverage. Never probe the schema with empty or invented documents.
    On rejection, fix all schema errors together before attempting reachability again.
    1. Observe: The simulator initially contains the task and no robots. First thing you need to do is to understand the task and the workspace. 
    2. Design: Design one or more robots to perform the task(s) in the workspace. Each robot must have a valid mounting region as its base. The base of the robot must be placed in the valid mounting region annotated as red region in the workspace. 
       Propose three complete hardware YAML, mount YAML, and assignment combinations.
       Assign every listed target ID to exactly one mounted robot instance ID.
    3. Each candidate is checked for validity and collision-aware endpoint IK.
    4. Optimize all-target reachability first, then minimize total module count.
       The runner retains the best three and restores the winner after the final generation.
       No finish or view tool is available to you. Initial workspace images and retained evaluation
       evidence are provided; previous discarded generations are not replayed.

""" + reference_examples + "\nROBOT SCHEMA:\n" + view_dsl_schema("robot") + "\nMOUNT SCHEMA:\n" + view_dsl_schema("mount") + "\nCOMPONENT CATALOG:\n" + json.dumps(list_available_modules())
