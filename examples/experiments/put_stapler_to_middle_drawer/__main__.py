"""Run with python -m examples.experiments.put_stapler_to_middle_drawer."""

from pathlib import Path

from examples.experiments.cube_stack_vlm import main as run
from .setup import configure_sensors, setup_manipulation
from .tool_check import ToolCheckAgents


PLAN = """
Open the middle drawer and verify movement first. Then pick up the stapler from the
upper desk, verify lift, transfer around the front desk edge into the OPEN middle
drawer, release inside its floor, retreat, and CLOSE the middle drawer. Keep
manipulation references across subgoals. Each stage needs visual verification.
"""

TOOLS = """
This workstation task has four camera views: rear_upper sees the desk and drawer
from above, rear_lower sees drawer handles from the front, desk_side sees the desk
objects at closer range, drawer_side sees the handle and fingertips from below the desk at an
oblique angle. All provide calibrated metric depth. Use perceive with cameras=["rear_upper", "desk_side"] and texts=["stapler"] to fuse the stapler
from rear_upper and desk_side before grasp generation. Use texts=["stapler"] and
confidence_threshold=0.25 if default confidence misses a view. Inspect both masks.
Use perceive with cameras=["rear_lower"] for the
middle drawer handle. Segment drawer handles, inspect numbered detections, and use
world geometry and visual vertical ordering to select the MIDDLE handle.
Use learned grasp proposals for the stapler, check
candidates with ik before trajectory motion. Tools use native grasp +Z approach, +X closing. Use measured
geometry for targets, never invent object coordinates. Tool poses target tool0,
not finger tips. inspect_joints reports the gripper id (hand), robot joints, and
current tool pose. Use command_joints joint_deltas={} grippers={"hand":1}, steps=10,
ramp_steps=6 to close; -1 opens. Trajectory is preferred for all arm motion.
For the horizontal drawer bar, generate learned grasps from the selected
middle-handle points_ref. Inspect the mask and candidate pads to find a tilted
grip that captures the front bar in the pull direction. Only learned and
axis_aligned_box strategies are allowed; use learned for handles and staplers.
Check grasp and pregrasp_distance=0.10 using ik. Reach a staging pose in front of
the desk, then lower in FRONT of the desk, before moving to pregrasp. Use the
observed grasp_ref with offset_world=[0,-0.22,0.33], cartesian=false for staging;
then the SAME grasp_ref with offset_world=[0,-0.22,0], cartesian=true to lower.
Use speed_scale=1 for both of these free-space moves.
Check those poses with IK. These modest relative clearances keep the arm on a
usable branch; excessively high staging can leave it unable to descend.
Before approaching the handle, partially close the jaws to hand=0.2 for 10 steps;
this fits the narrow bar-to-drawer gap without hitting the drawer face. Reach the
pregrasp then the calibrated contact pose, cartesian=true and speed_scale=0.1.
Close to hand=1 over 6 of 10 steps, then hold closed for another 10 steps before
pulling. Use speed_scale=0.05 when pulling: jaw actuators are limited to 5N each,
and faster pulls can slip. First pull 0.06m along -Y, verify actual drawer motion
with drawer_side and fresh segmentation, then continue outward while preserving
the original successful grip. Aim for about 0.38m total opening if the observed
motion is correct, stopping before the mechanism limit. If grip is lost, reopen,
refresh the handle geometry and regrasp; never assume a successful trajectory
opened the drawer. Release the handle before returning to the desk, retreat
forward away from the newly opened drawer before raising the wrist.
A drawer must expose enough floor for the stapler and fingers. Verify its opening
with images and fresh segmentation. Use speed_scale=1 for free-space travel.
Use cartesian=true for final approach, pulling, lifting and retreat. While carrying,
prefer Cartesian paths but use collision-checked joint-space planning if a straight
path fails; first execute=false to inspect feasibility.
For the stapler, use learned grasps from the FUSED stapler points_ref, top_k=8.
Check contact and overhead with IK. If unreachable, request more learned samples.
For the selected proposal,
approach using offset_world=[0,0,0.06] at speed_scale=0.5, then contact at 0.2.
This vertical clearance keeps the wrist away from the lamp. Close gradually and
hold for 10 more steps, then lift 8cm at speed_scale=0.3. Verify
the stapler follows the gripper. It may rotate to hang from the grip: after it
settles, refresh its cloud to inspect the hanging geometry. If the held object is
occluded in one view, use a fresh single-camera perceive cloud from the view that
clearly shows its bottom. Support-relative placement with the original grasp_ref
assumes the object has not rotated or slipped. If it shifts, regrasp or plan an
explicit final_pose using fresh geometry and the measured tool pose to account
for its hanging bottom.
During carrying use speed_scale=0.1: the 5N jaws lost the stapler during a faster
forward transfer. After EVERY carry motion inspect the current fingertips in all
views and segment the stapler where visible. If no view confirms the stapler is
still between the fingers, stop transport and replan to locate/recover it. Missing
detections are not evidence of retention. Never insert/release an apparently empty
gripper. Recheck held-object geometry after any rotation before placement.
Check overhead pickup, transport, and insertion with IK. Avoid the tabletop:
carry above it to the front edge, then lower in FRONT of it, and insert the stapler
into the exposed drawer interior. Use fresh floor segmentation for placement,
and verify clearance against the current held-object geometry. Do not blindly descend through
the tabletop or upper drawer. Open the gripper only once inside the middle drawer,
retreat outside before closing the drawer, then push its front face with a closed
hand along +Y. Reobserve after each short push; stop on closure.
The planner checks fixed fixtures including the lamp/monitor; robot self-collision checks are disabled. Moving
drawers and objects are NOT registered as obstacles. Use the camera views to maintain clearance.
If an approach stalls, inspect the measured tool pose, release and retreat before
retrying. A successful trajectory does not prove grasp or mechanism movement.
"""


def main(argv=None):
    directory = Path(__file__).resolve().parent
    return run(argv, task_id="put_stapler_to_middle_drawer",
               default_cameras=("rear_upper", "rear_lower", "desk_side", "drawer_side"),
               default_robot=directory / "robot.yaml", default_mount=directory / "mount.yaml",
               setup_function=setup_manipulation, environment_setup=configure_sensors,
               workspace_options={"workspace_layout": "layout01", "workspace_style": "style01"},
               plan_guidance=PLAN, tool_guidance=TOOLS, tool_check_factory=ToolCheckAgents,
               default_steps=2400, controller_options={"joint_feedback_limit": 0.16})


if __name__ == "__main__":
    main()
