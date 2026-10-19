"""Isolated GPU replicas with a bounded, cache-aware shared request queue."""
from collections import deque
from concurrent.futures import Future
from dataclasses import replace
import logging
import multiprocessing
import os
import re
import threading
import time
from types import SimpleNamespace

from .worker import ServiceError, Worker


def available_devices(environ=None):
    """Explicit physical CUDA selectors; leave legacy configuration alone if unset."""
    environ = os.environ if environ is None else environ
    value = environ.get('CUDA_AVAILABLE_DEVICES')
    if value is None:
        return ()
    devices = tuple(part.strip() for part in value.split(','))
    if (not devices or len(set(devices)) != len(devices)
            or any(not re.fullmatch(r'(0|[1-9][0-9]*|GPU-[\w-]+|MIG-[\w/-]+)', d) for d in devices)):
        raise ValueError('CUDA_AVAILABLE_DEVICES must be a comma-separated list of distinct GPU indices or UUIDs')
    visible = environ.get('CUDA_VISIBLE_DEVICES')
    if visible is not None and not set(devices) <= {d.strip() for d in visible.split(',')}:
        raise ValueError('CUDA_AVAILABLE_DEVICES must be a subset of CUDA_VISIBLE_DEVICES when both are set')
    return devices


def _snapshot(backend, sam3):
    return {
        'ready': backend.ready and sam3.ready,
        'versions': dict(backend.versions),
        'sam3_versions': dict(sam3.versions),
        'grippers': getattr(backend, 'grippers', []),
        'load_seconds': getattr(backend, 'load_seconds', None),
        # Report actual residency, including evictions, rather than remembering
        # every robot ever submitted to this GPU.
        'cached_kinematics': sorted({key[0] for name in ('solvers', 'planners')
            for key in getattr(backend, name, {})}),
    }


def _serve(connection, device, paths, runtime, storage_root, backend_factory, sam3_factory):
    # Spawn (never fork) and set visibility before importing GPU libraries. Pinned
    # dependencies use cuda:0 internally, so each replica owns logical GPU zero.
    os.environ['CUDA_VISIBLE_DEVICES'] = device
    runtime = replace(runtime, device=0)
    try:
        started = time.monotonic()
        backend = backend_factory(paths, runtime, SimpleNamespace(root=storage_root))
        sam3 = sam3_factory(paths, runtime)
        backend.initialize()
        sam3.initialize()
        backend.load_seconds = time.monotonic() - started
        connection.send(('ok', None, _snapshot(backend, sam3)))
        while True:
            command = connection.recv()
            if command is None:
                return
            target, method, args = command
            try:
                result = getattr(backend if target == 'backend' else sam3, method)(*args)
                if method == 'prepare':
                    result = args[0]  # Preparation mutates the registration record.
                connection.send(('ok', result, _snapshot(backend, sam3)))
            except ServiceError as exc:
                connection.send(('service_error', (exc.code, str(exc), exc.status, exc.retryable),
                    _snapshot(backend, sam3)))
    except (EOFError, BrokenPipeError):
        return
    except BaseException as exc:
        logging.getLogger(__name__).exception('GPU replica failed on device %s', device)
        try:
            connection.send(('fatal', f'{type(exc).__name__}: {exc}', {}))
        except (EOFError, BrokenPipeError, OSError):
            pass
    finally:
        connection.close()


class Replica:
    def __init__(self, device, paths, runtime, storage_root, backend_factory, sam3_factory):
        self.device = device
        self.metadata = {'ready': False, 'versions': {}, 'sam3_versions': {},
            'grippers': [], 'load_seconds': None, 'cached_kinematics': []}
        self.process = None
        self.connection = None
        self.lifecycle = threading.Lock()
        self.closed = False
        self.arguments = (device, paths, runtime, storage_root, backend_factory, sam3_factory)

    def initialize(self):
        with self.lifecycle:
            if self.closed:
                raise RuntimeError('GPU replica is closed')
            context = multiprocessing.get_context('spawn')
            self.connection, child = context.Pipe()
            self.process = context.Process(target=_serve, args=(child, *self.arguments),
                name=f'manipulation-cuda-{self.device}', daemon=True)
            try:
                self.process.start()
            finally:
                child.close()
        if not self.connection.poll(300):
            raise RuntimeError(f'GPU {self.device} initialization exceeded 300 seconds')
        self._receive()

    def _receive(self):
        try:
            status, result, metadata = self.connection.recv()
        except (EOFError, OSError) as exc:
            raise RuntimeError(f'GPU {self.device} process disconnected') from exc
        if metadata:
            self.metadata = metadata
        if status == 'service_error':
            raise ServiceError(*result)
        if status != 'ok':
            raise RuntimeError(f'GPU {self.device}: {result}')
        return result

    def invoke(self, target, method, *args):
        self.connection.send((target, method, args))
        result = self._receive()
        if method == 'prepare':
            args[0].update(result)
        return result

    def close(self):
        with self.lifecycle:
            self.closed = True
            if self.process is not None and self.process.pid is not None:
                # The owner thread has finished or the shutdown grace period expired.
                # Termination also releases models and CUDA graphs deterministically.
                if self.process.is_alive():
                    self.process.terminate()
                self.process.join(timeout=1)
                if self.process.is_alive():
                    self.process.kill()
                    self.process.join(timeout=1)
            if self.connection is not None:
                self.connection.close()


class RoutedBackend:
    """Route native calls on an owner thread; expose aggregate HTTP metadata."""
    def __init__(self, pool, target='backend'):
        self.pool, self.target = pool, target

    @property
    def ready(self):
        return all(replica.metadata['ready'] for replica in self.pool.replicas)

    @property
    def versions(self):
        key = 'versions' if self.target == 'backend' else 'sam3_versions'
        return self.pool.replicas[0].metadata[key]

    @property
    def grippers(self):
        return self.pool.replicas[0].metadata['grippers']

    @property
    def load_seconds(self):
        return max((r.metadata['load_seconds'] or 0 for r in self.pool.replicas), default=0)

    def __getattr__(self, method):
        def invoke(*args):
            replica = self.pool.local.replica
            return replica.invoke(self.target, method, *args)
        return invoke


class GpuPool(Worker):
    """One owner thread/process per GPU; FIFO admission, affinity among idle GPUs."""
    def __init__(self, replicas, capacity=8):
        self.replicas = replicas
        self.capacity = capacity
        self.jobs = deque()
        self.condition = threading.Condition()
        self.closed = False
        self.failure = None
        self.local = threading.local()
        self.idle = set()
        self.completed = [0] * len(replicas)
        self.threads = []
        self.startup = Future()
        self.initialized = 0

    def start(self):
        for index in range(len(self.replicas)):
            thread = threading.Thread(target=self._run_replica, args=(index,),
                name=f'manipulation-gpu-{index}', daemon=True)
            self.threads.append(thread)
            thread.start()
        return self.startup

    def _fail(self, exc):
        self.failure = f'{type(exc).__name__}: {exc}'
        self._drain(self.failure)
        if not self.startup.done():
            self.startup.set_exception(ServiceError('backend_failure', self.failure, 503))
        self.condition.notify_all()

    def _drain(self, message):
        while self.jobs:
            job = self.jobs.popleft()
            if not job.future.done():
                job.future.set_exception(ServiceError('backend_not_ready', message, 503))

    def _selected(self):
        if not self.jobs or not self.idle or not self.startup.done() or self.failure:
            return None
        affinity = self.jobs[0].affinity
        return min(self.idle, key=lambda i: (
            not (affinity and affinity in self.replicas[i].metadata['cached_kinematics']),
            self.completed[i], i))

    def _run_replica(self, index):
        replica = self.replicas[index]
        self.local.replica = replica
        try:
            replica.initialize()
        except Exception as exc:
            with self.condition:
                self._fail(exc)
            return
        with self.condition:
            self.initialized += 1
            self.idle.add(index)
            if self.initialized == len(self.replicas) and not self.startup.done():
                self.startup.set_result(None)
            self.condition.notify_all()
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.failure or self._selected() == index)
                if self.closed or self.failure:
                    return
                job = self.jobs.popleft()
                self.idle.remove(index)
                self.condition.notify_all()
            try:
                if job.expires <= time.monotonic():
                    if not job.future.done():
                        job.future.set_exception(ServiceError('deadline_exceeded', 'expired in queue', 504, True))
                elif job.future.set_running_or_notify_cancel():
                    try:
                        result = job.function()
                        if time.monotonic() >= job.expires:
                            raise ServiceError('deadline_exceeded', 'native operation finished after deadline', 504, True)
                        job.future.set_result(result)
                    except ServiceError as exc:
                        job.future.set_exception(exc)
                    except Exception as exc:
                        logging.getLogger(__name__).exception('Native manipulation operation failed')
                        with self.condition:
                            self._fail(exc)
                        job.future.set_exception(ServiceError('backend_failure', self.failure, 503))
            finally:
                with self.condition:
                    self.completed[index] += 1
                    self.idle.add(index)
                    self.condition.notify_all()

    def close(self, timeout=5):
        with self.condition:
            self.closed = True
            self._drain('shutting down')
            if not self.startup.done():
                self.startup.set_exception(ServiceError('backend_not_ready', 'shutting down', 503))
            self.condition.notify_all()
        expires = time.monotonic() + timeout
        for thread in self.threads:
            thread.join(max(0, expires - time.monotonic()))
        for replica in self.replicas:
            replica.close()
        for thread in self.threads:
            thread.join(timeout=1)
