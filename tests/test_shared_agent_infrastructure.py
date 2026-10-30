"""Shared Responses transport and codesign dashboard integration regressions."""

from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

import httpx
import numpy as np
from openai import OpenAI
from PIL import Image

from codesign.viewer import DesignViewer
from utils.agents.models import AgentResponseError
from utils.agents.client import OpenAIAgentClient


class SharedClientTests(unittest.TestCase):
    def test_partial_or_error_stream_is_never_accepted_and_is_closed(self):
        for event, message in (
            ({'type':'response.output_text.delta','sequence_number':0,'item_id':'msg',
              'output_index':0,'content_index':0,'delta':'{"program_source":'}, 'without a terminal'),
            ({'type':'error','sequence_number':0,'message':'upstream failed','code':'server_error'}, 'upstream failed'),
        ):
            with self.subTest(event=event['type']):
                events=[]
                response=httpx.Response(200,headers={'content-type':'text/event-stream'},
                                        text='data: '+json.dumps(event)+'\n\n')
                with OpenAI(api_key='test',http_client=httpx.Client(
                        transport=httpx.MockTransport(lambda request:response))) as sdk:
                    client=OpenAIAgentClient('test',client=sdk,observer=events.append,max_retries=0)
                    with self.assertRaisesRegex(AgentResponseError,message):
                        client.request('Return JSON',[])
                self.assertTrue(response.is_closed)
                self.assertEqual([event['event'] for event in events],['model_request','model_error'])


    def test_native_tools_share_transport_events_and_response_validation(self):
        requests, events = [], []
        status = 'completed'

        def respond(request):
            requests.append(json.loads(request.content))
            response = {
                'id': 'resp_test', 'object': 'response', 'created_at': 0,
                'model': 'test', 'status': status,
                'output': [{'type': 'function_call', 'id': 'fc_test', 'call_id': 'call_test',
                            'name': 'finish', 'arguments': '{"summary":"done"}'}],
                'usage': {'input_tokens': 20, 'output_tokens': 5, 'total_tokens': 25},
            }
            event = {'type': f'response.{status}', 'sequence_number': 0, 'response': response}
            return httpx.Response(200, headers={'content-type': 'text/event-stream'},
                                  text='data: '+json.dumps(event)+'\n\n')

        with OpenAI(api_key='test', http_client=httpx.Client(transport=httpx.MockTransport(respond))) as sdk:
            client = OpenAIAgentClient('test', client=sdk, observer=events.append,
                                      timeout=5, reasoning_effort='low', role='designer', max_retries=0)
            messages = [{'role': 'user', 'content': 'Design a robot'}]
            options = dict(tools=[{'type': 'function', 'name': 'finish',
                                  'parameters': {'type': 'object', 'properties': {}}}],
                           parallel_tool_calls=False)
            response = client.request('Use tools', messages, **options)
            self.assertEqual(response.output[0].call_id, 'call_test')
            self.assertEqual(requests[0], client.build_request('Use tools', messages, **options))
            self.assertNotIn('text', requests[0])
            self.assertEqual(events[-1]['usage']['input_tokens'], 20)
            self.assertEqual(events[-1]['role'], 'designer')
            status = 'incomplete'
            with self.assertRaisesRegex(AgentResponseError, 'incomplete'):
                client.request('Use tools', messages, **options)
            client.close()
            self.assertFalse(sdk.is_closed())


class DesignViewerTests(unittest.TestCase):
    def fetch(self, viewer, path):
        with urlopen(viewer.url + path, timeout=3) as response:
            return response.read()

    def test_submit_previews_use_returned_scene_camera_names(self):
        with TemporaryDirectory() as directory:
            output = Path(directory)
            pixels = np.full((8, 8, 3), 75, dtype=np.uint8)
            Image.fromarray(pixels).save(output / 'submitted.png')
            with DesignViewer(output, port=0) as viewer:
                viewer.event('tool_result', name='submit', valid=True,
                             images=['submitted.png'], camera_names=['scene/camera/camera_2'])
                state = json.loads(self.fetch(viewer, '/api/state'))
                previews = state['history'][0]['previews']
                self.assertEqual([preview['caption'] for preview in previews], ['scene/camera/camera_2'])

    def test_persistent_events_cameras_previews_and_bounded_history(self):
        with TemporaryDirectory() as directory:
            output = Path(directory)
            pixels = np.full((8, 8, 3), 75, dtype=np.uint8)
            Image.fromarray(pixels).save(output / 'context.png')
            Image.fromarray(pixels + 25).save(output / 'left.png')
            Image.fromarray(pixels + 50).save(output / 'right.png')
            task_images = ['context.png', 'left.png', 'right.png']
            camera_names = ['overview', 'left', 'right']
            with DesignViewer(output, port=0, history_limit=1) as viewer:
                for path in ('/', '/app.js', '/style.css', '/agent.js'):
                    self.assertTrue(self.fetch(viewer, path))
                self.assertIn(b'designer', self.fetch(viewer, '/agent.js'))
                viewer.camera('front / closeup', pixels)
                viewer.event('task_loaded', context={'description': 'Build a robot'},
                             images=task_images, camera_names=camera_names)
                state = json.loads(self.fetch(viewer, '/api/state'))
                self.assertEqual(state['state']['instruction'], 'Build a robot')
                previews = state['history'][0]['previews']
                self.assertEqual([preview['caption'] for preview in previews], camera_names)
                for preview, intensity in zip(previews, (75, 100, 125), strict=True):
                    image = Image.open(BytesIO(self.fetch(viewer, preview['url'])))
                    self.assertEqual(image.getpixel((0, 0)), (intensity,) * 3)
                preview_url = state['history'][0]['previews'][0]['url']
                self.assertEqual(Image.open(BytesIO(self.fetch(viewer, preview_url))).size, (8, 8))
                camera_url = state['images'][0]['url']
                self.assertEqual(Image.open(BytesIO(self.fetch(viewer, camera_url))).getpixel((0, 0)), (75, 75, 75))
                viewer.camera('front / closeup', pixels + 100)
                self.assertEqual(Image.open(BytesIO(self.fetch(viewer, preview_url))).getpixel((0, 0)), (75, 75, 75))
                viewer.event('model_response', role='designer', usage={'input_tokens': 12})
                viewer.event('completed', summary='Ready')
                state = json.loads(self.fetch(viewer, '/api/state'))
                self.assertEqual(len(state['history']), 1)
                self.assertEqual(state['state']['status'], 'completed')
                self.assertEqual(state['outcome']['summary'], 'Ready')
                self.assertEqual(state['statistics']['models']['designer']['input_tokens'], 12)
                with self.assertRaises(HTTPError):
                    self.fetch(viewer, preview_url)
            records = [json.loads(line) for line in (output / 'events.jsonl').read_text().splitlines()]
            self.assertEqual([row['sequence'] for row in records], [1, 2, 3])
            self.assertEqual(records[0]['images'], task_images)
            self.assertFalse(viewer._thread.is_alive())

    def test_task_heading_uses_canonical_language_and_readable_fallbacks(self):
        with TemporaryDirectory() as directory:
            with DesignViewer(Path(directory), port=0) as viewer:
                for context, expected in [
                    ({'instruction': {'canonical': 'Put the bottle in the bin.',
                                      'paraphrases': ['Discard the bottle.']},
                      'description': 'A desk task'}, 'Put the bottle in the bin.'),
                    ({'instruction': 'Open the drawer'}, 'Open the drawer'),
                    ({'instruction': {}, 'description': 'A desk task'}, 'A desk task'),
                    ({'instruction': {}, 'task': 'hold_pose'}, 'hold_pose'),
                    ({}, 'Codesign'),
                ]:
                    with self.subTest(context=context):
                        viewer.event('task_loaded', context=context)
                        state = json.loads(self.fetch(viewer, '/api/state'))
                        self.assertEqual(state['state']['instruction'], expected)


if __name__ == '__main__':
    unittest.main()
