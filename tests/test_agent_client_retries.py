"""Shared generation retries use one bounded budget and record each request."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import call, patch

import httpx
from openai import APIStatusError, OpenAI

from codesign.target_annotation.recording.models import ModelRecorder
from utils.agents.client import OpenAIAgentClient
from utils.agents.models import AgentResponseError


def streamed_response(text='{}', status='completed', content=None):
    """Build a terminal Responses SSE event with reported usage."""
    response = dict(
        id='resp_test', object='response', created_at=0, model='test', status=status,
        output=[dict(id='msg', type='message', role='assistant', status='completed',
                     content=content if content is not None else [
                         dict(type='output_text', text=text, annotations=[])])],
        usage=dict(input_tokens=20, output_tokens=5, total_tokens=25),
    )
    event = dict(type=f'response.{status}', sequence_number=0, response=response)
    return httpx.Response(200, headers={'content-type': 'text/event-stream'},
                          text='data: ' + json.dumps(event) + '\n\n')


class AgentClientRetryTests(unittest.TestCase):
    def setUp(self):
        self.sleep = self.enterContext(patch('utils.agents.client.time.sleep'))
        self.requests = []
        self.responses = []
        self.events = []

    def client(self, respond, **options):
        """Use the real SDK while retaining wire requests and response lifetimes."""
        def handler(request):
            self.requests.append(json.loads(request.content))
            response = respond(request)
            self.responses.append(response)
            return response

        sdk = self.enterContext(OpenAI(api_key='test', http_client=httpx.Client(
            transport=httpx.MockTransport(handler))))
        return OpenAIAgentClient('test', client=sdk, observer=self.events.append, **options)

    def test_three_retries_share_budget_across_stream_status_and_json_errors(self):
        directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        recorder = ModelRecorder(directory)

        def respond(request):
            if len(self.requests) == 1:
                return httpx.Response(200, headers={'content-type': 'text/event-stream'}, text='')
            if len(self.requests) == 2:
                return streamed_response(status='incomplete')
            if len(self.requests) == 3:
                return streamed_response('invalid JSON')
            return streamed_response('{"done": true}')

        client = self.client(respond)

        def observe(event):
            self.events.append(event)
            recorder(event)

        client.observer = observe
        self.assertEqual(client.complete('Return JSON', 'task', ()), {'done': True})
        self.assertEqual(len(self.requests), 4)
        self.assertTrue(all(request == self.requests[0] for request in self.requests))
        self.assertTrue(all(response.is_closed for response in self.responses))
        self.assertEqual(self.sleep.call_args_list, [call(1.), call(2.), call(4.)])
        ledger = json.loads((directory / 'token_usage.json').read_text())
        self.assertEqual(ledger['totals']['request_count'], 4)
        self.assertEqual(ledger['totals']['input_tokens'], 60)
        self.assertEqual(ledger['totals']['output_tokens'], 15)
        self.assertEqual([row['request_id'] for row in ledger['requests']], [1, 2, 3, 4])
        self.assertEqual([row['attempt'] for row in ledger['requests']], [1, 2, 3, 4])
        self.assertEqual([row['retry_of'] for row in ledger['requests']], [None, 1, 1, 1])

    def test_retry_exhaustion_raises_last_failure_after_four_requests(self):
        client = self.client(lambda request: streamed_response(status='failed'))
        with self.assertRaisesRegex(AgentResponseError, 'failed'):
            client.request('Generate', [])
        self.assertEqual(len(self.requests), 4)
        self.assertEqual(self.sleep.call_count, 3)

    def test_retries_can_be_disabled(self):
        client = self.client(lambda request: streamed_response('invalid JSON'), max_retries=0)
        with self.assertRaisesRegex(AgentResponseError, 'valid JSON'):
            client.complete('Return JSON', 'task', ())
        self.assertEqual(len(self.requests), 1)
        self.sleep.assert_not_called()

    def test_transient_http_errors_retry_and_permanent_errors_do_not(self):
        for status in (400, 401, 403, 404, 408, 409, 429, 500, 503):
            with self.subTest(status=status):
                self.requests.clear()
                self.sleep.reset_mock()

                def respond(request):
                    if len(self.requests) == 1:
                        return httpx.Response(status, json={'error': {'message': 'service failure'}})
                    return streamed_response()

                client = self.client(respond)
                if status in (408, 409, 429, 500, 503):
                    self.assertEqual(client.complete('Return JSON', 'task', ()), {})
                    self.assertEqual(len(self.requests), 2)
                else:
                    with self.assertRaises(APIStatusError):
                        client.complete('Return JSON', 'task', ())
                    self.assertEqual(len(self.requests), 1)
                    self.sleep.assert_not_called()

    def test_retry_after_header_and_gateway_body_delay_are_honored(self):
        for headers, body, delay in (
            ({'retry-after': '2'}, {}, 2.),
            ({'retry-after-ms': '250'}, {}, .25),
            ({}, {'retry_after': 3}, 3.),
            ({'retry-after': 'nan'}, {}, 1.),
        ):
            with self.subTest(headers=headers, body=body):
                self.requests.clear()
                self.sleep.reset_mock()

                def respond(request):
                    if len(self.requests) == 1:
                        return httpx.Response(503, headers=headers, json=body)
                    return streamed_response()

                self.client(respond).request('Generate', [])
                self.sleep.assert_called_once_with(delay)

    def test_long_server_delay_is_not_shortened(self):
        client = self.client(lambda request: httpx.Response(
            429, headers={'retry-after': '180'}, json={'error': {'message': 'wait'}}))
        with self.assertRaises(APIStatusError):
            client.request('Generate', [])
        self.assertEqual(len(self.requests), 1)
        self.sleep.assert_not_called()

    def test_stream_read_error_retries_after_closing_partial_response(self):
        class BrokenStream(httpx.SyncByteStream):
            """Drop a streaming connection after yielding partial output."""

            def __iter__(self):
                yield b'data: {"type":"response.output_text.delta","delta":"partial"}\n\n'
                raise httpx.ReadError('connection dropped')

        def respond(request):
            if len(self.requests) == 1:
                return httpx.Response(200, headers={'content-type': 'text/event-stream'}, stream=BrokenStream())
            return streamed_response()

        self.assertEqual(self.client(respond).complete('Return JSON', 'task', ()), {})
        self.assertEqual(len(self.requests), 2)
        self.assertTrue(all(response.is_closed for response in self.responses))

    def test_refusals_and_cancellation_do_not_retry(self):
        client = self.client(lambda request: streamed_response(
            content=[dict(type='refusal', refusal='Cannot comply')]))
        with self.assertRaisesRegex(AgentResponseError, 'refused'):
            client.request('Generate', [])
        self.assertEqual(len(self.requests), 1)
        self.sleep.assert_not_called()

        self.requests.clear()

        def cancelled(request):
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            self.client(cancelled).request('Generate', [])
        self.assertEqual(len(self.requests), 1)
        self.sleep.assert_not_called()


if __name__ == '__main__':
    unittest.main()
