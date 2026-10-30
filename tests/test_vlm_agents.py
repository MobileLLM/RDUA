"""Exercise the real OpenAI SDK over a local fake HTTP transport."""

import base64
from io import BytesIO
import json
import unittest

import httpx
import numpy as np
from openai import APIConnectionError, AuthenticationError, OpenAI
from PIL import Image

from controller.agents import ActorAgent, PlannerAgent
from utils.agents.client import OpenAIAgentClient
from controller.agents.models import ActorContext, PlannerContext, Subgoal
from utils.agents.models import AgentResponseError, ImageObservation


class AgentClientTests(unittest.TestCase):
    def test_image_resizing_does_not_mutate_observations(self):
        client = self.client('{"subgoals":[{"id":"one","detail":"Move","success_criteria":"Done"}]}')
        client.image_max_side = 64
        pixels = np.full((100, 200, 3), 42, dtype=np.uint8)
        PlannerAgent(client).plan(PlannerContext("Move", (ImageObservation("front", 0, pixels),)))
        image = next(item for item in self.requests[-1]["input"][0]["content"] if item["type"] == "input_image")
        with Image.open(BytesIO(base64.b64decode(image["image_url"].split(",", 1)[1]))) as decoded:
            self.assertEqual(decoded.size, (64, 32))
        self.assertEqual(pixels.shape, (100, 200, 3))

    def test_reasoning_effort_is_optional_and_forwarded(self):
        client = self.client('{"subgoals":[{"id":"one","detail":"Move","success_criteria":"Done"}]}')
        context = PlannerContext("Move", self.images(0, 0))
        PlannerAgent(client).plan(context)
        self.assertNotIn("reasoning", self.requests[-1])
        client.reasoning_effort = "low"
        PlannerAgent(client).plan(context)
        self.assertEqual(self.requests[-1]["reasoning"], {"effort": "low"})

    def client(self, payload, *, status="completed", content=None, http_status=200,
               transport_failures=0, max_retries=0, output_prefix=()):
        self.requests = []

        def respond(request):
            self.requests.append(json.loads(request.content))
            if http_status != 200:
                return httpx.Response(http_status, json={"error": {"message": "Bad credentials"}})
            body = self.requests[-1]
            if body.get("text", {}).get("format", {}).get("type") == "json_object":
                input_text = " ".join(
                    part["text"] for message in body["input"] for part in message["content"]
                    if part["type"] == "input_text"
                )
                if "json" not in input_text.lower():
                    return httpx.Response(400, json={"error": {
                        "message": "Input messages must contain the word JSON for json_object mode",
                        "type": "invalid_request_error", "param": "input",
                    }})
            response = {
                "id": "resp_test", "created_at": 0, "model": "test-vision", "object": "response",
                "status": status,
                "output": [*output_prefix, {"id": "msg_test", "type": "message", "role": "assistant",
                            "status": "completed", "content": content if content is not None else [
                                {"type": "output_text", "text": payload, "annotations": []},
                            ]}],
            }
            if len(self.requests) <= transport_failures:
                raise httpx.RemoteProtocolError("incomplete response body")
            event = {'type': f'response.{status}', 'sequence_number': 0, 'response': response}
            return httpx.Response(200, headers={'content-type': 'text/event-stream'},
                                  text='data: '+json.dumps(event)+'\n\n')

        sdk = OpenAI(api_key="test-only", http_client=httpx.Client(transport=httpx.MockTransport(respond)))
        self.addCleanup(sdk.close)
        return OpenAIAgentClient("test-vision", client=sdk, timeout=5, max_retries=max_retries)

    def test_reasoning_items_with_optional_content_preserve_response_handling(self):
        payload = '{"action":"finish","reason":"Object held"}'
        for reasoning in (
            {"id": "rs_test", "type": "reasoning", "summary": []},
            {"id": "rs_test", "type": "reasoning", "summary": [], "content": None},
        ):
            for status, content, error in (
                ("completed", None, None),
                ("incomplete", None, "Model response was incomplete"),
                ("completed", [{"type": "refusal", "refusal": "Cannot comply"}],
                 "Model refused: Cannot comply"),
            ):
                with self.subTest(reasoning=reasoning, status=status, content=content):
                    client = self.client(payload, status=status, content=content,
                                         output_prefix=(reasoning,))
                    events = []
                    client.observer = events.append
                    context = ActorContext(
                        "Move", (), self.images(20, 4),
                        Subgoal("grasp", "Grasp object", "Object held"), (), (),
                    )
                    if error is None:
                        self.assertEqual(ActorAgent(client).decide(context).action, "finish")
                    else:
                        with self.assertRaisesRegex(AgentResponseError, error):
                            ActorAgent(client).decide(context)
                    self.assertEqual(events[-1]["event"], "model_response")
                    self.assertEqual(events[-1]["refusals"],
                                     ["Cannot comply"] if content else [])
                    self.assertEqual(events[-1]["response"]["output"][0]["type"], "reasoning")

    def test_transport_failure_retries_same_observation_before_returning_decision(self):
        client = self.client('{"action":"finish","reason":"Object held"}',
                             transport_failures=1, max_retries=1)
        events = []
        client.observer = events.append
        context = ActorContext("Move", (), self.images(20, 4),
                               Subgoal("grasp", "Grasp object", "Object held"), (), ())
        decision = ActorAgent(client).decide(context)
        self.assertEqual(decision.action, "finish")
        self.assertEqual(len(self.requests), 2)
        self.assertEqual(self.requests[0], self.requests[1])
        self.assertEqual([event["event"] for event in events],
                         ["model_request", "model_error", "model_retry", "model_request", "model_response"])

    def test_transport_retry_limit_propagates_without_decision(self):
        for retries in (0, 1):
            with self.subTest(retries=retries):
                client = self.client('{}', transport_failures=3, max_retries=retries)
                events = []
                client.observer = events.append
                with self.assertRaises(APIConnectionError):
                    PlannerAgent(client).plan(PlannerContext("Move", self.images(0, 0)))
                self.assertEqual(len(self.requests), retries + 1)
                self.assertEqual(events[-1]["event"], "model_error")
                self.assertNotIn("model_response", [event["event"] for event in events])

    def images(self, value, step):
        return (ImageObservation("front", step, np.full((2, 3, 3), value, dtype=np.uint8)),)

    def test_planner_sends_instruction_images_and_parses_plan(self):
        client = self.client(json.dumps({"subgoals": [
            {"id": "grasp", "detail": "Grasp object", "success_criteria": "Object is held"},
        ]}))
        result = PlannerAgent(client).plan(PlannerContext("Pick it up", self.images(17, 0)))
        self.assertEqual(result.subgoals[0].id, "grasp")
        request = self.requests[0]
        self.assertEqual(request["model"], "test-vision")
        self.assertEqual(request["text"]["format"]["type"], "json_object")
        self.assertFalse(request["store"])
        self.assertTrue(request["stream"])
        content = request["input"][0]["content"]
        self.assertEqual(json.loads(content[0]["text"])["instruction"], "Pick it up")
        self.assertEqual(json.loads(content[1]["text"])["observation_step"], 0)
        encoded = content[2]["image_url"].split(",", 1)[1]
        with Image.open(BytesIO(base64.b64decode(encoded))) as image:
            np.testing.assert_array_equal(np.asarray(image), self.images(17, 0)[0].pixels)

    def test_actor_sends_both_image_groups_subgoal_history_and_tools(self):
        client = self.client('{"action":"tool","tool":"inspect","args":{"label":"cup"}}')
        context = ActorContext(
            "Move the cup", self.images(10, 1), self.images(20, 4),
            Subgoal("find", "Locate the cup", "Cup located"),
            ({"tool": "inspect", "output": {"found": False}},),
            ({"name": "inspect", "parameters": {"type": "object"}},),
            remaining_steps=6, feedback="Try a different view",
        )
        result = ActorAgent(client, send_subgoal_start_images=True).decide(context)
        self.assertEqual(result.tool, "inspect")
        self.assertEqual(result.args, {"label": "cup"})
        content = self.requests[0]["input"][0]["content"]
        payload = json.loads(content[0]["text"])
        self.assertEqual(payload["remaining_environment_steps"], 6)
        self.assertEqual(payload["tool_history"][0]["output"], {"found": False})
        self.assertEqual(payload["subgoal"]["id"], "find")
        self.assertEqual(json.loads(content[1]["text"])["image_group"], "subgoal_start")
        self.assertEqual(json.loads(content[3]["text"])["observation_step"], 4)

    def test_actor_omits_subgoal_start_images_by_default(self):
        for start_images in (self.images(10, 1), ()):
            with self.subTest(has_start_images=bool(start_images)):
                client = self.client('{"action":"finish","reason":"Object held"}')
                events = []
                client.observer = events.append
                context = ActorContext(
                    "Move", start_images, self.images(20, 4),
                    Subgoal("grasp", "Grasp object", "Object held"), (), (),
                )
                ActorAgent(client).decide(context)
                content = self.requests[0]["input"][0]["content"]
                self.assertEqual(json.loads(content[1]["text"]), {
                    "image_group": "current", "camera_id": "front", "observation_step": 4,
                })
                self.assertEqual(sum(part["type"] == "input_image" for part in content), 1)
                self.assertEqual(events[0]["images"], [
                    {"group": "current", "camera_id": "front", "step": 4},
                ])

    def test_invalid_json_incomplete_refusal_and_bad_schema_are_recoverable(self):
        for payload, status, content in [
            ("not JSON", "completed", None),
            ("{}", "incomplete", None),
            ("{}", "completed", [{"type": "refusal", "refusal": "Cannot comply"}]),
            ('{"subgoals":[]}', "completed", None),
        ]:
            with self.subTest(payload=payload, status=status, content=content):
                client = self.client(payload, status=status, content=content)
                with self.assertRaises(AgentResponseError):
                    PlannerAgent(client).plan(PlannerContext("Move", self.images(0, 0)))

    def test_duplicate_complete_json_object_from_gateway_is_recovered(self):
        payload = '{"subgoals":[{"id":"one","detail":"Move","success_criteria":"Done"}]}'
        client = self.client(payload + payload)
        result = PlannerAgent(client).plan(PlannerContext("Move", self.images(0, 0)))
        self.assertEqual(result.subgoals[0].id, "one")

    def test_conflicting_or_trailing_json_is_rejected(self):
        payload = '{"subgoals":[{"id":"one","detail":"Move","success_criteria":"Done"}]}'
        for suffix in ('{"subgoals":[]}', ' trailing text'):
            with self.subTest(suffix=suffix):
                client = self.client(payload + suffix)
                with self.assertRaises(AgentResponseError):
                    PlannerAgent(client).plan(PlannerContext("Move", self.images(0, 0)))

    def test_actor_receives_derived_tool_images_separately_from_json_history(self):
        client = self.client('{"action":"finish","reason":"Checked preview"}')
        preview = ImageObservation("Call 2 / grasp / XY, XZ, YZ", 3, self.images(77, 3)[0].pixels)
        context = ActorContext(
            "Move", self.images(10, 0), self.images(20, 4),
            Subgoal("grasp", "Grasp object", "Object held"), (), (), tool_images=(preview,),
        )
        ActorAgent(client).decide(context)
        content = self.requests[0]["input"][0]["content"]
        self.assertEqual(json.loads(content[3]["text"]), {
            "image_group": "tool_history", "camera_id": preview.camera_id, "observation_step": 3,
        })
        with Image.open(BytesIO(base64.b64decode(content[4]["image_url"].split(",", 1)[1]))) as image:
            np.testing.assert_array_equal(np.asarray(image), preview.pixels)
        self.assertNotIn("pixels", json.loads(content[0]["text"]))

    def test_authentication_error_is_not_converted_to_a_model_decision(self):
        client = self.client("", http_status=401)
        with self.assertRaises(AuthenticationError):
            PlannerAgent(client).plan(PlannerContext("Move", self.images(0, 0)))

    def test_observer_records_raw_response_and_separate_request_previews(self):
        events = []
        client = self.client("not JSON")
        client.observer = events.append
        client.role = "planner"
        with self.assertRaises(AgentResponseError):
            PlannerAgent(client).plan(PlannerContext("Move", self.images(17, 0)))
        self.assertEqual([event["event"] for event in events], ["model_request", "model_response"])
        self.assertEqual(events[0]["role"], "planner")
        self.assertEqual(events[0]["payload"], self.requests[0]["input"][0]["content"][0]["text"])
        self.assertEqual(events[0]["images"], [{"group": "current", "camera_id": "front", "step": 0}])
        self.assertEqual(events[1]["text"], "not JSON")
        preview = events[0]["previews"][0]
        self.assertEqual(preview.camera_id, "current/front")
        np.testing.assert_array_equal(preview.pixels, self.images(17, 0)[0].pixels)
        self.assertEqual(events[0]["input"], self.requests[0]["input"])
        self.assertEqual(events[1]["response"]["output"][0]["content"][0]["text"], "not JSON")

    def test_observer_records_api_error_before_propagating(self):
        events = []
        client = self.client("", http_status=401)
        client.observer = events.append
        with self.assertRaises(AuthenticationError):
            PlannerAgent(client).plan(PlannerContext("Move", self.images(0, 0)))
        self.assertEqual(events[-1]["event"], "model_error")


if __name__ == "__main__":
    unittest.main()
