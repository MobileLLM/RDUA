"""Assemble the opt-in base-only SDK without altering the motion runtime."""

from pathlib import Path
import shutil

from .config import RunConfig


def copy_controller_sdk(package_root: Path, sdk: Path) -> None:
    """Expose only the existing base contract and physical-action conversion."""
    controller = sdk / "controller"
    controller.mkdir(parents=True)
    shutil.copy2(package_root / "controller/base.py", controller / "base.py")
    (controller / "__init__.py").write_text(
        '"""Base-only observation/action controller contract."""\n'
        'from .base import BaseController\n\n__all__ = ["BaseController"]\n',
        encoding="utf-8",
    )


def write_skill(destination: Path, config: RunConfig, repository: Path) -> None:
    """Reuse hardware rules while replacing all supplied motion-controller guidance."""
    skill_name = f"deploy-{config.robot_kind}"
    if config.input_type == "rgbd":
        source = (repository / "docs/coding/rgbd-skill.md").read_text(encoding="utf-8")
        hardware = source.split("## Hardware", 1)[1].split("## Sensor-based controllers", 1)[0]
        hardware = "## Hardware" + hardware
    else:
        source = (repository / "codesign/coding/.skills" / skill_name / "SKILL.md").read_text(encoding="utf-8")
        if config.robot_kind == "modular":
            hardware = source.split("# Modular robot deployment in the coding sandbox", 1)[1]
            hardware = hardware.split("Each task controller defines", 1)[0]
            hardware = hardware.replace("using the exported geometry and planner APIs", "using the exported geometry and your own algorithms")
            hardware = "## Hardware and deliverables\n" + hardware
        else:
            hardware = "## Hardware" + source.split("## Hardware", 1)[1]
            boundary = {"franka": "## Task controllers", "ur5": "## Task controllers and trials",
                        "adaptive-franka": "## Controllers and trials"}[config.robot_kind]
            hardware = hardware.split(boundary, 1)[0]
    template = (repository / "docs/coding/base-skill.md").read_text(encoding="utf-8")
    destination.write_text(template.replace("name: deploy-base", f"name: {skill_name}")
                           .replace("{{HARDWARE_RULES}}", hardware.strip()), encoding="utf-8")


def append_instructions(work: Path) -> None:
    """Make the interface explicit in both generated assignment files."""
    text = (
        "\n## Controller API: base\n\n"
        "Implement each task directly as a BaseController subclass with control(obs) and "
        "planning_backend = None. The SDK supplies only BaseController and its physical-target "
        "to action conversion. Implement all kinematics, planning, interpolation, feedback, "
        "gripper sequencing and task logic yourself. No MotionController, planner backend or "
        "motion-command helpers are exported. Ground-truth inputs, when selected, still include "
        "the same scene geometry and privileged observations; RGB-D retains its sensor-only contract. "
        "Use the generated deployment skill for hardware rules and the precise action contract.\n"
    )
    for name in ("AGENTS.md", "AGENTS-zh.md"):
        with (work / name).open("a", encoding="utf-8") as stream:
            stream.write(text)
