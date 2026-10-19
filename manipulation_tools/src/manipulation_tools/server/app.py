"""Local HTTP manipulation service. Run exactly one Uvicorn process."""
import asyncio
from contextlib import asynccontextmanager
import json
import time
import uuid

from fastapi import FastAPI, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse

from manipulation_tools.contracts import Register, RegisterFile, SceneRequest, Grasps, IK, Reachable, Response, GraspResponse, IKResponse
from manipulation_tools.contracts import Trajectory, TrajectoryResponse, TrajectoryBatch, TrajectoryBatchResponse
from manipulation_tools.contracts import Sam3Request, Sam3Response, Sam3BatchRequest, Sam3BatchResponse
from .config import load_paths, load_runtime
from .storage import Storage, digest, load_robot_file
from .worker import Worker, ServiceError
from .gpu_pool import GpuPool, Replica, RoutedBackend, available_devices


def create_app(config, backend_factory=None, sam3_factory=None):
    paths, runtime = load_paths(config), load_runtime(config)
    storage = Storage(paths.data_dir/'service', runtime)
    devices = available_devices()
    if backend_factory is None:
        from manipulation_tools.backends.native import NativeBackend
        backend_factory = NativeBackend
    if sam3_factory is None:
        from manipulation_tools.backends.sam3 import Sam3Backend
        sam3_factory = Sam3Backend
    if devices:
        worker = GpuPool([Replica(device, paths, runtime, storage.root, backend_factory, sam3_factory)
            for device in devices], runtime.queue_capacity)
        backend = RoutedBackend(worker)
        segmentation = RoutedBackend(worker, 'sam3')
    else:
        worker = Worker(runtime.queue_capacity)
        backend = backend_factory(paths, runtime, storage)
        segmentation = sam3_factory(paths, runtime)

    @asynccontextmanager
    async def lifespan(app):
        # Startup returns immediately: liveness remains available during model loading.
        startup = worker.start() if devices else worker.submit(backend.initialize, 300)
        app.state.startup = startup
        try:
            yield
        finally:
            await asyncio.to_thread(worker.close, runtime.shutdown_seconds)

    app = FastAPI(title='Manipulation service', version='1.0', lifespan=lifespan)
    app.state.storage, app.state.worker, app.state.backend = storage, worker, backend
    app.state.sam3 = segmentation

    def envelope(request, value):
        return {'request_id': request.state.request_id, 'versions': {
            **getattr(backend, 'versions', {}), **segmentation.versions}, **value}

    @app.middleware('http')
    async def request_context(request, call_next):
        request.state.request_id = uuid.uuid4().hex
        limit = runtime.input_bytes
        received = 0
        chunks = []
        async for chunk in request.stream():
            received += len(chunk)
            if received > limit:
                return JSONResponse(envelope(request, {'error': {'code': 'input_too_large', 'message': 'request body exceeds configured limit', 'retryable': False}}), status_code=413)
            chunks.append(chunk)
        request._body = b''.join(chunks)
        response = await call_next(request)
        response.headers['X-Request-ID'] = request.state.request_id
        return response

    @app.exception_handler(ServiceError)
    async def service_error(request, exc):
        return JSONResponse(envelope(request, {'error': {'code': exc.code, 'message': str(exc), 'retryable': exc.retryable}}), status_code=exc.status)

    @app.exception_handler(RequestValidationError)
    async def malformed(request, exc):
        return JSONResponse(envelope(request, {'error': {'code': 'malformed_input', 'message': str(exc), 'retryable': False}}), status_code=422)

    def ensure_ready():
        if not backend.ready or worker.failure or worker.closed:
            raise ServiceError('backend_not_ready', worker.failure or 'models are loading', 503, not bool(worker.failure))

    def identities(spec):
        ensure_ready()
        record = storage.robot(spec.kinematics_id, ready=True)
        if record['spec']['gripper_id'] != spec.gripper_id:
            raise ServiceError('incompatible_ids', 'gripper is incompatible with this body')
        if set(spec.current_joints) != set(record['spec']['active_joints']):
            raise ServiceError('malformed_input', 'current_joints must name exactly the active joints')
        for name, value in spec.current_joints.items():
            low, high = record['limits'][name]
            if not low <= value <= high:
                raise ServiceError('malformed_input', f'current joint outside limits: {name}')
        scene = storage.scene(spec.scene_id, spec.session_id)
        if scene and not record.get('collision_ready'):
            raise ServiceError('unsupported_capability', 'robot does not have complete collision-link coverage')
        return record, scene

    def solve(method, spec, record, scene):
        storage.verify_sources(record)
        if scene:
            storage.verify_sources(scene)
        result = method(spec, record, scene)
        storage.verify_sources(record)
        if scene:
            storage.verify_sources(scene)
        return result

    def result_versions(spec, record=None):
        gripper = next((g for g in backend.grippers if g['gripper_id'] == spec.gripper_id), None)
        if gripper is None and record is None:
            raise ServiceError('unsupported_capability',
                               f'No learned grasp assets installed for gripper {spec.gripper_id!r}', 422)
        value = {'gripper_id': spec.gripper_id,
                 'gripper_version': gripper['version'] if gripper else record['source_fingerprint']}
        if record:
            value.update(kinematics_id=record['kinematics_id'], kinematics_version=record['version'], source_fingerprint=record['source_fingerprint'])
        return value

    @app.get('/health/live')
    async def live(request: Request):
        return envelope(request, {'live': True})

    @app.get('/health/ready')
    async def ready(request: Request):
        ok = backend.ready and not worker.failure and not worker.closed
        return JSONResponse(envelope(request, {'ready': bool(ok), 'backends': {'graspgenx': bool(ok), 'curobo': bool(ok),
            'sam3': bool(ok and segmentation.ready)},
            'error': worker.failure, 'queue_depth': len(worker.jobs), 'model_load_seconds': getattr(backend, 'load_seconds', None),
            'devices': [{'device': replica.device,
                'ready': replica.metadata['ready'] and not worker.failure and not worker.closed,
                'cached_kinematics': replica.metadata['cached_kinematics'],
                'model_load_seconds': replica.metadata['load_seconds']}
                for replica in worker.replicas] if devices else []}), status_code=200 if ok else 503)

    @app.get('/v1/grippers')
    async def grippers(request: Request):
        ensure_ready()
        return envelope(request, {'grippers': backend.grippers})

    @app.get('/v1/kinematics')
    async def robots(request: Request):
        with storage.lock:
            records = json.loads(json.dumps(list(storage.robots.values())))
        return envelope(request, {'kinematics': records})

    @app.post('/v1/kinematics', status_code=202)
    async def register(spec: Register | RegisterFile, request: Request):
        ensure_ready()
        if isinstance(spec, RegisterFile):
            spec = load_robot_file(spec.config_path)
        with storage.lock:
            limits, sources = storage.validate_robot(spec)
            payload = spec.model_dump(mode='json')
            fingerprint = digest({'spec': payload, 'files': sources})
            version = digest({'source': fingerprint, 'backends': backend.versions, 'preparation_version': 4})
            identity = 'k_' + version
            if identity in storage.robots:
                record = storage.robot(identity)
                if record['status'] != 'failed':
                    return envelope(request, record)
            record = {'kinematics_id': identity, 'version': version, 'spec': payload, 'limits': limits,
                'source_files': sources, 'source_fingerprint': fingerprint,
                'status': 'queued', 'kinematics_ready': False, 'collision_ready': False, 'diagnostics': None}
            def prepare():
                record['status'] = 'preparing'
                storage.save_robot(record)
                try:
                    storage.verify_sources(record)
                    backend.prepare(record)
                    storage.verify_sources(record)
                    record.update(status='ready', kinematics_ready=True)
                except Exception as exc:
                    record.update(status='failed', diagnostics=f'{type(exc).__name__}: {exc}')
                    raise
                finally:
                    storage.save_robot(record)
                return record
            # Admission succeeds before publishing registration; lock prevents a preparation race.
            future = worker.submit(prepare, 300, affinity=identity)
            storage.robots[identity] = record
            storage.save_robot(record)
            def completed(future):
                error = future.exception() if not future.cancelled() else 'cancelled'
                if error and record['status'] in ('queued', 'preparing'):
                    record.update(status='failed', diagnostics=str(error))
                    storage.save_robot(record)
            future.add_done_callback(completed)
            return envelope(request, json.loads(json.dumps(record)))

    @app.get('/v1/kinematics/{identity}')
    async def robot_status(identity: str, request: Request):
        return envelope(request, storage.robot(identity))

    @app.delete('/v1/kinematics/{identity}')
    async def retire(identity: str, request: Request):
        with storage.lock:
            storage.robot(identity)
            storage.robots[identity]['retired'] = True
            storage.save_robot(storage.robots[identity])
        return envelope(request, {'retired': identity})

    @app.post('/v1/scenes', status_code=201)
    async def scene(spec: SceneRequest, request: Request):
        with storage.lock:
            storage.expire_scenes()
            value = storage.add_scene(spec)
        return envelope(request, value)

    @app.get('/v1/scenes/{identity}')
    async def scene_status(identity: str, session_id: str, request: Request):
        return envelope(request, storage.scene(identity, session_id))

    @app.delete('/v1/scenes/{identity}')
    async def delete_scene(identity: str, session_id: str, request: Request):
        with storage.lock:
            record = storage.scenes.get(identity)
            if not record or record['session_id'] != session_id:
                raise ServiceError('unknown_id', 'unknown or foreign scene', 404)
            del storage.scenes[identity]
            (storage.root/'scenes'/f'{identity}.json').unlink(missing_ok=True)
        return envelope(request, {'deleted': identity})

    @app.post('/v1/sam3', response_model=Sam3Response)
    async def sam3_segment(spec: Sam3Request, request: Request):
        ensure_ready()
        started = time.monotonic()
        result = await worker.call(lambda: segmentation.segment(spec),
            min(spec.deadline_seconds, runtime.deadline_seconds))
        return envelope(request, result | {'elapsed_seconds': time.monotonic() - started})

    @app.post('/v1/sam3/batch', response_model=Sam3BatchResponse, response_model_exclude_none=True)
    async def sam3_batch(spec: Sam3BatchRequest, request: Request):
        ensure_ready()
        started = time.monotonic()
        result = await worker.call(lambda: segmentation.segment_batch(spec),
            min(spec.deadline_seconds, runtime.deadline_seconds))
        return envelope(request, result | {'elapsed_seconds': time.monotonic() - started})

    @app.post('/v1/grasps', response_model=GraspResponse)
    async def grasps(spec: Grasps, request: Request):
        ensure_ready()
        versions = result_versions(spec)
        result = await worker.call(lambda: backend.grasps(spec), min(spec.deadline_seconds, runtime.deadline_seconds))
        return envelope(request, result | versions)

    @app.post('/v1/ik', response_model=IKResponse)
    async def ik(spec: IK, request: Request):
        with storage.lock:
            record, scene = identities(spec)
        started = time.monotonic()
        result = await worker.call(lambda: solve(backend.ik, spec, record, scene), min(spec.deadline_seconds, runtime.deadline_seconds),
            affinity=spec.kinematics_id)
        return envelope(request, result | result_versions(spec, record) | {'elapsed_seconds': time.monotonic()-started})

    @app.post('/v1/trajectory', response_model=TrajectoryResponse)
    async def trajectory(spec: Trajectory, request: Request):
        with storage.lock:
            record, scene = identities(spec)
        started = time.monotonic()
        result = await worker.call(lambda: solve(backend.trajectory, spec, record, scene),
            min(spec.deadline_seconds, runtime.deadline_seconds), affinity=spec.kinematics_id)
        return envelope(request, result | result_versions(spec, record) | {'elapsed_seconds': time.monotonic()-started})

    @app.post('/v1/trajectory/batch', response_model=TrajectoryBatchResponse)
    async def trajectory_batch(spec: TrajectoryBatch, request: Request):
        with storage.lock:
            record, scene = identities(spec)
        started = time.monotonic()
        result = await worker.call(lambda: solve(backend.trajectory_batch, spec, record, scene),
            min(spec.deadline_seconds, runtime.deadline_seconds), affinity=spec.kinematics_id)
        elapsed = time.monotonic() - started
        return envelope(request, {'trajectories': [
            envelope(request, row | result_versions(spec, record) | {'elapsed_seconds': elapsed})
            for row in result['trajectories']], 'elapsed_seconds': elapsed})

    @app.post('/v1/reachable-grasps')
    async def reachable(spec: Reachable, request: Request):
        with storage.lock:
            record, scene = identities(spec)
        result = await worker.call(lambda: solve(backend.reachable, spec, record, scene), min(spec.deadline_seconds, runtime.deadline_seconds),
            affinity=spec.kinematics_id)
        return envelope(request, result | result_versions(spec, record))

    return app


def main():
    import argparse
    from pathlib import Path
    import uvicorn
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, type=Path)
    args = parser.parse_args()
    runtime = load_runtime(args.config)
    uvicorn.run(create_app(args.config), host=runtime.host, port=runtime.port, workers=1)


if __name__ == '__main__':
    main()
