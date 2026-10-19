"""Synchronous standard-library HTTP client; no GPU or schema dependencies."""
from dataclasses import dataclass
import http.client
import json
from pathlib import Path
import time
from typing import Any
from urllib.parse import urlencode, urlsplit


class ManipulationError(Exception):
    def __init__(self, code, message, retryable=False, request_id=None, status=None):
        super().__init__(message)
        self.code, self.retryable, self.request_id, self.status = code, retryable, request_id, status


@dataclass(frozen=True)
class Result:
    request_id: str
    versions: dict[str, Any]
    data: dict[str, Any]

    def __getitem__(self, key):
        return self.data[key]


class Client:
    def __init__(self, base_url='http://127.0.0.1:8765', connect_timeout=5., read_timeout=125.):
        self.url = urlsplit(base_url)
        if self.url.scheme not in ('http', 'https') or not self.url.hostname or self.url.username:
            raise ValueError('expected an HTTP(S) base URL without credentials')
        self.connect_timeout, self.read_timeout = connect_timeout, read_timeout

    def request(self, method, path, body=None, content_type='application/json') -> Result:
        factory = http.client.HTTPSConnection if self.url.scheme == 'https' else http.client.HTTPConnection
        connection = factory(self.url.hostname, self.url.port, timeout=self.connect_timeout)
        encoded = body if isinstance(body, bytes) else json.dumps(body, allow_nan=False).encode() if body is not None else None
        try:
            connection.connect()
            connection.sock.settimeout(self.read_timeout)
            connection.request(method, self.url.path.rstrip('/')+path, body=encoded, headers={'Content-Type': content_type})
            response = connection.getresponse()
            try:
                payload = json.loads(response.read())
            except (ValueError, UnicodeError) as exc:
                raise ManipulationError('invalid_response', 'server returned a non-JSON response', False, status=response.status) from exc
            if not isinstance(payload, dict):
                raise ManipulationError('invalid_response', 'expected a JSON object', False, status=response.status)
            if response.status >= 400:
                error = payload.get('error', {})
                if not isinstance(error, dict):
                    error = {'message': str(error)}
                raise ManipulationError(error.get('code', 'http_error'), error.get('message', response.reason),
                    error.get('retryable', False), payload.get('request_id'), response.status)
            return Result(payload.pop('request_id', response.getheader('X-Request-ID', '')),
                payload.pop('versions', {}), payload)
        except (OSError, http.client.HTTPException) as exc:
            raise ManipulationError('transport_error', str(exc), False) from exc
        finally:
            connection.close()

    def live(self):
        return self.request('GET', '/health/live')

    def ready(self):
        return self.request('GET', '/health/ready')

    def check_trajectory_support(self):
        """Reject stale service schemas before starting an agent episode."""
        schema = self.request('GET', '/openapi.json').data
        for path, field in (('/v1/trajectory', 'continuation_poses'),
                            ('/v1/trajectory/batch', 'continuation_pose_sequences')):
            try:
                body = schema['paths'][path]['post']['requestBody']['content']['application/json']['schema']
                if '$ref' in body:
                    reference = body['$ref']
                    if not reference.startswith('#/components/schemas/'):
                        raise ValueError('unsupported schema reference')
                    body = schema['components']['schemas'][reference.rsplit('/', 1)[1]]
                supported = field in body['properties']
            except (KeyError, TypeError, ValueError, AttributeError):
                supported = False
            if not supported:
                raise ManipulationError('incompatible_server',
                    f'Manipulation service at {self.url.geturl()} does not advertise {field} '
                    f'for POST {path}. Restart manipulation-server from the current checkout '
                    'before starting the controller.', False)

    def grippers(self):
        return self.request('GET', '/v1/grippers')

    def kinematics(self, identity=None):
        return self.request('GET', '/v1/kinematics'+('/'+identity if identity else ''))

    def register_file(self, config_path: str | Path):
        """Register YAML readable by the server; relative paths use the client cwd."""
        return self.request('POST', '/v1/kinematics', {'config_path': str(Path(config_path).expanduser().resolve())})

    def register(self, **spec):
        return self.request('POST', '/v1/kinematics', spec)

    def wait_ready(self, identity, timeout=300., poll_interval=.5):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            result = self.kinematics(identity)
            if result['status'] == 'ready':
                return result
            if result['status'] == 'failed':
                raise ManipulationError('preparation_failed', result['diagnostics'])
            time.sleep(min(poll_interval, max(0, end-time.monotonic())))
        raise ManipulationError('deadline_exceeded', 'preparation poll timeout', True)

    def scene(self, **spec):
        return self.request('POST', '/v1/scenes', spec)

    def delete_scene(self, identity, session_id):
        return self.request('DELETE', '/v1/scenes/'+identity+'?'+urlencode({'session_id': session_id}))

    def retire(self, identity):
        return self.request('DELETE', '/v1/kinematics/'+identity)

    def grasps(self, **spec):
        return self.request('POST', '/v1/grasps', spec)

    def sam3(self, image: bytes | str | Path, text: str, **options):
        """Segment PNG/JPEG bytes or a client-local image path using a text prompt."""
        import base64
        raw = image if isinstance(image, bytes) else Path(image).expanduser().read_bytes()
        return self.request('POST', '/v1/sam3', {
            'image': base64.b64encode(raw).decode('ascii'), 'text': text, **options})

    def sam3_batch(self, image: bytes | str | Path | None = None, texts: list[str] | None = None,
                   *, images: list[bytes | str | Path] | None = None, **options):
        """One request for all image/text pairs; each image is sent once.

        The legacy image argument retains its single-image response format.
        images returns image-major rows with image_index and text_index.
        """
        import base64
        if (image is None) == (images is None):
            raise ValueError('provide exactly one of image or images')

        def encode(value):
            raw = value if isinstance(value, bytes) else Path(value).expanduser().read_bytes()
            return base64.b64encode(raw).decode('ascii')

        payload = {'image': encode(image)} if images is None else {'images': [encode(value) for value in images]}
        return self.request('POST', '/v1/sam3/batch', {
            **payload, 'texts': texts, **options})

    def ik(self, **spec):
        return self.request('POST', '/v1/ik', spec)

    def trajectory(self, **spec):
        return self.request('POST', '/v1/trajectory', spec)

    def trajectory_batch(self, **spec):
        return self.request('POST', '/v1/trajectory/batch', spec)

    def reachable_grasps(self, **spec):
        return self.request('POST', '/v1/reachable-grasps', spec)
