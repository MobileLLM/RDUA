"""Annotation request accounting survives failures, retries, and interruptions."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import httpx
from openai import OpenAI

from codesign.target_annotation.recording.models import ModelRecorder
from utils.agents.client import OpenAIAgentClient
from utils.agents.models import AgentResponseError


class ModelRecordingTests(unittest.TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.recorder = ModelRecorder(self.directory)

    def ledger(self):
        return json.loads((self.directory / 'token_usage.json').read_text())

    def event(self, kind, role='annotation_code', request_id=1, **details):
        self.recorder(dict(event=kind, role=role, model='test', request_id=request_id, **details))

    def test_pending_request_is_durable_with_unknown_usage(self):
        self.event('model_request')
        ledger = self.ledger()
        self.assertEqual(ledger['totals']['request_count'], 1)
        self.assertEqual(ledger['totals']['pending_requests'], 1)
        record = ledger['requests'][0]
        self.assertEqual(record['status'], 'pending')
        self.assertIsNone(record['input_tokens'])
        self.assertIsNone(record['output_tokens'])
        self.assertIsNone(record['finished_at'])
        self.assertTrue(record['started_at'])

    def test_code_critic_and_retry_requests_are_counted_separately(self):
        usage = dict(input_tokens=20, output_tokens=5, total_tokens=25,
                     input_tokens_details={'cached_tokens': 10},
                     output_tokens_details={'reasoning_tokens': 2})
        for role, request_id, status in (
            ('annotation_code', 1, 'completed'),
            ('annotation_critic', 1, 'incomplete'),
            ('annotation_critic', 2, 'completed'),
        ):
            self.event('model_request', role, request_id)
            self.event('model_response', role, request_id, status=status, usage=usage, duration_seconds=.5)
        ledger = self.ledger()
        self.assertEqual(len(ledger['requests']), 3)
        self.assertEqual(ledger['requests'][1]['status'], 'incomplete')
        self.assertEqual(ledger['requests'][0]['usage'], usage)
        self.assertEqual(ledger['totals']['input_tokens'], 60)
        self.assertEqual(ledger['totals']['output_tokens'], 15)
        self.assertEqual(ledger['totals']['total_tokens'], 75)
        self.assertEqual(ledger['totals']['requests_with_usage'], 3)
        self.assertEqual(ledger['totals']['pending_requests'], 0)
        self.assertEqual(ledger['by_role']['annotation_critic']['input_tokens'], 40)

    def test_errors_and_missing_provider_usage_remain_unknown(self):
        self.event('model_request')
        self.event('model_error', error='stream interrupted', duration_seconds=1.)
        self.event('model_request', request_id=2)
        self.event('model_response', request_id=2, status='completed', usage=None)
        ledger = self.ledger()
        self.assertEqual(ledger['totals']['request_count'], 2)
        self.assertEqual(ledger['totals']['requests_without_usage'], 2)
        self.assertEqual(ledger['requests'][0]['error'], 'stream interrupted')
        self.assertEqual(ledger['requests'][0]['status'], 'error')
        for record in ledger['requests']:
            self.assertIsNone(record['input_tokens'])
            self.assertIsNone(record['output_tokens'])
            self.assertTrue(record['finished_at'])

    def test_sdk_response_usage_is_recorded_even_when_json_is_invalid(self):
        response = dict(
            id='resp_test', object='response', created_at=0, model='test', status='completed',
            output=[dict(type='message', id='msg', role='assistant', status='completed',
                         content=[dict(type='output_text', text='invalid JSON', annotations=[])])],
            usage=dict(input_tokens=20, output_tokens=5, total_tokens=25),
        )
        event = dict(type='response.completed', sequence_number=0, response=response)

        def respond(request):
            return httpx.Response(200, headers={'content-type': 'text/event-stream'},
                                  text='data: ' + json.dumps(event) + '\n\n')

        with OpenAI(api_key='test', http_client=httpx.Client(transport=httpx.MockTransport(respond))) as sdk:
            client = OpenAIAgentClient('test', client=sdk, observer=self.recorder,
                                      role='annotation_code', max_retries=0)
            with self.assertRaisesRegex(AgentResponseError, 'valid JSON'):
                client.complete('Return JSON', 'task', ())
        self.assertEqual(self.ledger()['requests'][0]['input_tokens'], 20)
        self.assertEqual(self.ledger()['requests'][0]['output_tokens'], 5)

    def test_image_redaction_preserves_source_event(self):
        event = dict(event='model_request', role='annotation_code', model='test', request_id=1,
                     previews=['pixels'], input=[dict(role='user', content=[
                         dict(type='input_image', image_url='data:image/png;base64,secret-pixels')])])
        self.recorder(event)
        logged = (self.directory / 'model_events.jsonl').read_text()
        self.assertNotIn('secret-pixels', logged)
        self.assertNotIn('previews', logged)
        self.assertIn('omitted_from_log', logged)
        self.assertEqual(event['previews'], ['pixels'])
        self.assertIn('image_url', event['input'][0]['content'][0])


if __name__ == '__main__':
    unittest.main()
