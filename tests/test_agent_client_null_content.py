"""Exercise gateway responses with null content using the real SDK parser."""
import json
import unittest
from unittest.mock import patch

import httpx
from openai import OpenAI

from utils.agents.client import OpenAIAgentClient


class NullContentTests(unittest.TestCase):
    def client(self, outputs, statuses=None):
        events = []
        requests = []

        def respond(request):
            requests.append(request)
            status = statuses.pop(0) if statuses else 'completed'
            response = dict(id='resp', object='response', created_at=0, model='test',
                            status=status, output=outputs.pop(0))
            event = dict(type=f'response.{status}', sequence_number=0, response=response)
            return httpx.Response(200, headers={'content-type': 'text/event-stream'},
                                  text='data: ' + json.dumps(event) + '\n\n')

        sdk = self.enterContext(OpenAI(api_key='test', http_client=httpx.Client(
            transport=httpx.MockTransport(respond))))
        return OpenAIAgentClient('test', client=sdk, observer=events.append), events, requests

    def test_null_message_does_not_discard_valid_tool_call(self):
        client, events, requests = self.client([[
            dict(id='msg', type='message', role='assistant', status='completed', content=None),
            dict(id='fc', type='function_call', call_id='call', name='select_best', arguments='{}'),
        ]])
        response = client.request('Select', [])
        self.assertEqual(response.output[1].name, 'select_best')
        logged = next(event for event in events if event['event'] == 'model_response')
        self.assertEqual(logged['text'], '')
        self.assertIsNone(logged['response']['output'][0]['content'])
        self.assertEqual(len(requests), 1)

    def test_json_generation_retries_empty_output(self):
        client, events, requests = self.client([None, [
            dict(id='msg', type='message', role='assistant', status='completed', content=[
                dict(type='output_text', text='{"ok": true}', annotations=[])]),
        ]])
        with patch('utils.agents.client.time.sleep'):
            self.assertEqual(client.complete('Return JSON', 'task', ()), {'ok': True})
        self.assertEqual(len(requests), 2)
        self.assertTrue(any(event['event'] == 'model_retry' for event in events))

    def test_failed_response_with_null_output_is_logged_and_retried(self):
        client, events, requests = self.client([None, [
            dict(id='fc', type='function_call', call_id='call', name='select_best', arguments='{}'),
        ]], statuses=['failed', 'completed'])
        with patch('utils.agents.client.time.sleep'):
            response = client.request('Select', [])
        self.assertEqual(response.output[0].name, 'select_best')
        self.assertEqual(len(requests), 2)
        responses = [event for event in events if event['event'] == 'model_response']
        self.assertEqual([event['status'] for event in responses], ['failed', 'completed'])
        self.assertIsNone(responses[0]['response']['output'])
