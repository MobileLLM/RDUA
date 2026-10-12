import base64
from io import BytesIO
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient
from PIL import Image

from manipulation_tools.backends.sam3 import Sam3Backend, decode_image
from manipulation_tools.client import Client
from manipulation_tools.contracts import Sam3Request, Sam3BatchRequest
from manipulation_tools.server.app import create_app
from manipulation_tools.server.config import load_paths, load_runtime
from manipulation_tools.server.worker import ServiceError


def encoded_image(size=(7, 5)):
    stream = BytesIO()
    Image.new('RGB', size, 'red').save(stream, format='PNG')
    return base64.b64encode(stream.getvalue()).decode('ascii')


class CoreBackend:
    def __init__(self, *args):
        self.ready = False
        self.versions = {}

    def initialize(self):
        self.ready = True


class FakeSegmentation:
    def __init__(self, *args):
        self.ready = False
        self.versions = {}

    def segment(self, spec):
        image = decode_image(spec.image)
        self.ready = True
        self.versions = {'sam3': 'test'}
        return {'width': image.width, 'height': image.height, 'text': spec.text,
            'objects': [{'score': 0.9, 'box': [1, 1, 4, 3], 'mask': encoded_image(image.size)}]}

    def segment_batch(self, spec):
        common = spec.model_dump(exclude={'texts'})
        return {'results': [self.segment(Sam3Request(**common, text=text)) | {'index': index}
            for index, text in enumerate(spec.texts)]}


class Sam3Tests(unittest.TestCase):
    def setUp(self):
        temp = self.enterContext(tempfile.TemporaryDirectory())
        self.config = Path(temp) / 'config.yaml'
        self.config.write_text('paths:\n    data_dir: data\n    curobo: c\n    graspgenx: g\n    gloria_source: m\n')

    def client(self, factory=FakeSegmentation):
        app = create_app(self.config, CoreBackend, factory)
        client = self.enterContext(TestClient(app))
        app.state.startup.result(timeout=5)
        return client, app

    def test_endpoint_and_health(self):
        client, app = self.client()
        self.assertFalse(client.get('/health/ready').json()['backends']['sam3'])
        response = client.post('/v1/sam3', json={'image': encoded_image(), 'text': ' red object '})
        self.assertEqual(response.status_code, 200, response.text)
        body = response.json()
        self.assertEqual((body['width'], body['height']), (7, 5))
        self.assertEqual(body['text'], 'red object')
        self.assertEqual(body['box_format'], 'xyxy_pixels')
        self.assertEqual(body['mask_format'], 'png_base64')
        self.assertEqual(body['objects'][0]['box'], [1, 1, 4, 3])
        self.assertEqual(body['versions']['sam3'], 'test')
        self.assertEqual(body['request_id'], response.headers['X-Request-ID'])
        self.assertTrue(client.get('/health/ready').json()['backends']['sam3'])

    def test_invalid_inputs_do_not_poison_worker(self):
        client, app = self.client()
        valid = {'image': encoded_image(), 'text': 'object'}
        for change in ({'text': ' '}, {'image': '!'}, {'image': base64.b64encode(b'bad').decode()},
                {'confidence_threshold': 1.1}, {'confidence_threshold': -1}, {'max_objects': 101},
                {'max_objects': 0}, {'deadline_seconds': 0}, {'unknown': 1}):
            with self.subTest(change=change):
                self.assertEqual(client.post('/v1/sam3', json=valid | change).status_code, 422)
                self.assertIsNone(app.state.worker.failure)
        self.assertEqual(client.post('/v1/sam3', json=valid).status_code, 200)

    def test_batch_endpoint_preserves_prompts_and_envelope(self):
        client, app = self.client()
        response = client.post('/v1/sam3/batch', json={
            'image': encoded_image(), 'texts': [' red cube ', 'green cube']})
        self.assertEqual(response.status_code, 200, response.text)
        body = response.json()
        self.assertEqual([row['text'] for row in body['results']], ['red cube', 'green cube'])
        self.assertEqual([row['index'] for row in body['results']], [0, 1])
        self.assertEqual(body['request_id'], response.headers['X-Request-ID'])
        self.assertEqual(body['versions']['sam3'], 'test')
        self.assertTrue(all(row['mask_format'] == 'png_base64' for row in body['results']))
        self.assertIsNone(app.state.worker.failure)

    def test_invalid_batches_do_not_poison_worker(self):
        client, app = self.client()
        valid = {'image': encoded_image(), 'texts': ['object', 'table']}
        for change in ({'texts': []}, {'texts': ['object'] * 5}, {'texts': [' ']},
                       {'texts': ['x' * 513]}, {'texts': 'object'}, {'texts': ['object', None]},
                       {'text': 'object'}, {'image': '!'}, {'max_objects': 0}):
            with self.subTest(change=change):
                self.assertEqual(client.post('/v1/sam3/batch', json=valid | change).status_code, 422)
                self.assertIsNone(app.state.worker.failure)
        self.assertEqual(client.post('/v1/sam3/batch', json=valid).status_code, 200)

    def test_batch_client_sends_image_once(self):
        raw = base64.b64decode(encoded_image())
        client = Client()
        path = self.config.parent / 'image.png'
        path.write_bytes(raw)
        for image in (raw, path):
            with patch.object(client, 'request') as request:
                client.sam3_batch(image, ['red cube', 'green cube'], max_objects=3)
            request.assert_called_once()
            method, endpoint, body = request.call_args.args
            self.assertEqual((method, endpoint), ('POST', '/v1/sam3/batch'))
            self.assertEqual(base64.b64decode(body['image']), raw)
            self.assertEqual(body['texts'], ['red cube', 'green cube'])
            self.assertEqual(body['max_objects'], 3)

    def test_batch_encodes_once_and_isolates_prompt_state(self):
        try:
            import torch
        except ImportError:
            self.skipTest('optional torch not installed')
        from contextlib import nullcontext
        backend = Sam3Backend(load_paths(self.config), load_runtime(self.config))
        test = self

        class Processor:
            images = 0
            prompts = []

            def set_image(self, image):
                self.images += 1
                self.base = {'backbone_out': {'image_features': object()}}
                return self.base

            def set_text_prompt(self, prompt, state):
                self.prompts.append(prompt)
                test.assertNotIn('language_features', state['backbone_out'])
                test.assertNotIn('geometric_prompt', state)
                test.assertIs(state['backbone_out']['image_features'], self.base['backbone_out']['image_features'])
                state['backbone_out']['language_features'] = prompt
                state['geometric_prompt'] = prompt
                count = 0 if prompt == 'absent' else 2
                state.update(scores=torch.tensor([.6, .9])[:count],
                    boxes=torch.tensor([[0., 0., 1., 1.], [2., 1., 4., 3.]])[:count],
                    masks=torch.full((count, 1, 5, 7), prompt == 'red', dtype=torch.bool))
                return state

        backend.processor = Processor()
        spec = Sam3BatchRequest(image=encoded_image(), texts=['red', 'absent', 'green'], max_objects=1)
        with patch.object(torch, 'autocast', return_value=nullcontext()):
            rows = backend.segment_batch(spec)['results']
            self.assertEqual(backend.processor.images, 1)
            self.assertEqual(backend.processor.prompts, ['red', 'absent', 'green'])
            self.assertEqual([len(row['objects']) for row in rows], [1, 0, 1])
            for row, expected in ((rows[0], 255), (rows[2], 0)):
                self.assertEqual(row['objects'][0]['box'], [2., 1., 4., 3.])
                mask = Image.open(BytesIO(base64.b64decode(row['objects'][0]['mask'])))
                self.assertEqual(mask.getpixel((0, 0)), expected)
            backend.segment_batch(spec)
            self.assertEqual(backend.processor.images, 2)

    def test_missing_checkpoint_is_recoverable(self):
        with patch.dict('os.environ', {'SAM3_CHECKPOINT': str(self.config.parent / 'missing.pt')}):
            client, app = self.client(Sam3Backend)
            response = client.post('/v1/sam3', json={'image': encoded_image(), 'text': 'object'})
        self.assertEqual(response.status_code, 503)
        self.assertEqual(response.json()['error']['code'], 'sam3_unavailable')
        self.assertIsNone(app.state.worker.failure)
        self.assertEqual(client.get('/health/ready').status_code, 200)

    def test_pixel_limit(self):
        with self.assertRaises(ServiceError) as caught:
            decode_image(encoded_image((2049, 2048)))
        self.assertEqual(caught.exception.status, 422)

    def test_client_encodes_local_bytes(self):
        raw = base64.b64decode(encoded_image())
        client = Client()
        with patch.object(client, 'request') as request:
            client.sam3(raw, 'object', max_objects=3)
        args = request.call_args.args
        self.assertEqual(args[:2], ('POST', '/v1/sam3'))
        self.assertEqual(base64.b64decode(args[2]['image']), raw)
        self.assertEqual(args[2]['max_objects'], 3)

    def test_adapter_sorts_limits_and_encodes_binary_masks(self):
        try:
            import torch
        except ImportError:
            self.skipTest('optional torch not installed')
        backend = Sam3Backend(load_paths(self.config), load_runtime(self.config))

        class Processor:
            def set_image(self, image):
                return {'image': image}

            def set_text_prompt(self, prompt, state):
                assert prompt == 'object'
                assert state['image'].size == (7, 5)
                masks = torch.zeros((2, 1, 5, 7), dtype=torch.bool)
                masks[1, 0, 1:3, 2:4] = True
                return {'scores': torch.tensor([0.6, 0.9]),
                    'boxes': torch.tensor([[0., 0., 1., 1.], [2., 1., 4., 3.]]), 'masks': masks}

        backend.processor = Processor()
        spec = Sam3Request(image=encoded_image(), text='object', max_objects=1, confidence_threshold=0.4)
        from contextlib import nullcontext
        with patch.object(torch, 'autocast', return_value=nullcontext()):
            result = backend.segment(spec)
        self.assertEqual(backend.processor.confidence_threshold, 0.4)
        self.assertEqual(len(result['objects']), 1)
        obj = result['objects'][0]
        self.assertEqual(obj['box'], [2, 1, 4, 3])
        self.assertAlmostEqual(obj['score'], 0.9)
        mask = Image.open(BytesIO(base64.b64decode(obj['mask'])))
        self.assertEqual(mask.size, (7, 5))
        self.assertEqual(mask.getpixel((2, 1)), 255)
        self.assertEqual(mask.getpixel((0, 0)), 0)

    def test_empty_detections(self):
        class Empty(FakeSegmentation):
            def segment(self, spec):
                return super().segment(spec) | {'objects': []}
        client, _ = self.client(Empty)
        response = client.post('/v1/sam3', json={'image': encoded_image(), 'text': 'object'})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()['objects'], [])


if __name__ == '__main__':
    unittest.main()
