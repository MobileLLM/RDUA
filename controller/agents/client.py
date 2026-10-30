"""Controller planner and actor roles using the shared Responses client."""

from utils.agents import client as agent_client
from .models import ActorContext, ActorDecision, Plan, PlannerContext, parse_decision
from .prompts import ACTOR_PROMPT, PLANNER_PROMPT, actor_payload, planner_payload


class PlannerAgent:
    def __init__(self, client: agent_client.OpenAIAgentClient, *, instructions: str = PLANNER_PROMPT) -> None:
        self.client = client
        self.instructions = instructions

    def plan(self, context: PlannerContext) -> Plan:
        return Plan.parse(self.client.complete(
            self.instructions, planner_payload(context), (("current", context.images),),
        ))


class ActorAgent:
    def __init__(
        self, client: agent_client.OpenAIAgentClient, *, instructions: str = ACTOR_PROMPT,
        send_subgoal_start_images: bool = False,
    ) -> None:
        self.client = client
        self.instructions = instructions
        self.send_subgoal_start_images = send_subgoal_start_images

    def decide(self, context: ActorContext) -> ActorDecision:
        groups = (("current", context.current_images),)
        if self.send_subgoal_start_images:
            groups = (("subgoal_start", context.start_images),) + groups
        if context.tool_images:
            groups += (("tool_history", context.tool_images),)
        return parse_decision(self.client.complete(
            self.instructions, actor_payload(context), groups,
        ))
